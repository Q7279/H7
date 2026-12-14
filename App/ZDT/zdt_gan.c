/**
 * @file zdt_gan.c
 * @brief 结构电机（28 伸缩 + 42 升降）：UART4 / PC10=TX PC11=RX / 115200
 *
 * 迁移自 F103 版 zdt_xs.c，逻辑保持已验证版本：
 *  - 接收走 RXNE 中断 + 环形缓冲（非阻塞），发送用阻塞 HAL_UART_Transmit；
 *  - 发新命令前丢残留字节并清 ORE，接收首字节等 30ms；
 *  - 位置模式 00=CW / 01=CCW；零点由驱动器硬件回零（单圈/碰撞/限位）
 *    提供，本文件只记录回零后的坐标参考；
 *  - 取放任务层在 App/Arm/jixiebi.c；本文件只保留协议、轴抽象和运动层。
 * 与底盘 ZDT（USART2，DMA+IDLE）完全独立，互不调用。
 */
#include "zdt_gan.h"
#include "dbg.h"

/* 机械方向：正数指令默认走 CCW（F103 实测方向）。
   换到 H723 扩展板后，如果上电自检时杆往缩回端顶死（不伸反缩），
   把这里改成 0，正数指令就改走 CW；只改这一处，不要动下面的逻辑。 */
#define ZDT_ZHENGXIANG_CCW 1

/* 28 伸缩轴实例：地址 1，UART4 */
ZDT_JS    zdt;
/* 42 升降轴实例：地址 2，UART4，参数未实测，只绑定不动作 */
ZDT_JS    zdt42;
ZDT_CESHI zdt_ceshi;
uint8_t   gan_shibai_guan = 0;   /* 上电自检失败关卡：1 无回包 3 使能 4 记零点 9 串口 */

/* UART4 句柄：本文件私有物理层，usart.c 不涉及 UART4 */
UART_HandleTypeDef zdt_gan_huart;

/* 28 伸缩轴参数：齿轮 20 齿、模数 2，实测一圈齿条走 119.03mm */
const ZDT_PEIZHI ZDT_PEIZHI_28 =
{
    119.03f,    /* mei_quan_mm      一圈 119.03mm（3200 脉冲实测，理论 125.6） */
    240.0f,     /* xingcheng_mm     有效行程 240mm */
    0.0f,       /* fuxingcheng_mm   缩回端就是 0，不允许负值 */
    150,        /* dingwei_zhunsu  长距离转速 150RPM（提速，约 297mm/s） */
    150,        /* dingwei_jiasudu 加速度档 150，与转速匹配防丢步 */
    38,         /* jinbi_zhunsu    贴目标 38RPM */
    2.0f,       /* danxiang_yuliang 单向逼近 2mm */
    0.05f,      /* daowei_wucha    到位误差 0.05mm */
    1           /* du_fan           28 实测 +50 时读回 -49.7，与 42 同为计数反向 */
};

/* 42 升降轴参数：丝杆传动，导程 40.5mm、总行程约 200mm 已实测
   原点 = 上电位置，做绝对定位时先降到最低再上电；速度参数可按负载再调 */
const ZDT_PEIZHI ZDT_PEIZHI_42 =
{
    38.4f,      /* mei_quan_mm      一圈 38.4mm（实测：顺时针 360° 下降 38.4mm，正数=上升方向） */
    0.0f,       /* xingcheng_mm     零点在最高点，向上不允许再走（碰撞回零已顶到上限） */
    200.0f,     /* fuxingcheng_mm   零点改为最高点后，向下可用满 200mm */
    130,        /* dingwei_zhunsu  升降轴提速（原 100，约 87.8mm/s） */
    120,        /* dingwei_jiasudu 比 28 略低，带负载起步仍柔和 */
    30,         /* jinbi_zhunsu */
    1.0f,       /* danxiang_yuliang */
    0.05f,      /* daowei_wucha */
    1           /* du_fan           42 实测上升时 0x36 计数减小，读数取反 */
};

/* ===================== 接收环形缓冲（中断驱动，非阻塞） ===================== */

#define ZDT_GAN_RX_HUAN 256U                /* 必须是 2 的幂 */
static uint8_t  s_rx_buf[ZDT_GAN_RX_HUAN];
static volatile uint16_t s_rx_w;            /* 中断里写 */
static volatile uint16_t s_rx_r;            /* 主循环里读 */

static void zdt_gan_rx_qing(void)
{
    s_rx_r = s_rx_w;
}

static uint8_t zdt_gan_rx_qu(uint8_t *b)
{
    if (s_rx_r == s_rx_w) return 0;
    *b = s_rx_buf[s_rx_r];
    s_rx_r = (uint16_t)((s_rx_r + 1U) & (ZDT_GAN_RX_HUAN - 1U));
    return 1;
}

/* UART4 中断：只收字节、清错误标志，不走 HAL 回调，
   避免和 usart.c 里已有的 HAL_UART_RxCpltCallback / ErrorCallback 冲突。
   优先级在初始化里设为 3，低于底盘四轮(1)和视觉/姿态(2)。 */
void UART4_IRQHandler(void)
{
    uint32_t isr = UART4->ISR;

    if (isr & USART_ISR_RXNE_RXFNE)
    {
        uint8_t b = (uint8_t)(UART4->RDR & 0xFFU);
        uint16_t next = (uint16_t)((s_rx_w + 1U) & (ZDT_GAN_RX_HUAN - 1U));
        if (next != s_rx_r)                 /* 满了丢新字节，不覆盖未读数据 */
        {
            s_rx_buf[s_rx_w] = b;
            s_rx_w = next;
        }
    }

    if (isr & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE | USART_ISR_PE))
    {
        UART4->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_PECF;
    }
}

/* ===================== UART4 物理层（H723 新增） ===================== */

/* 本工程 usart.c 的 HAL_UART_MspInit 只处理 USART1/2/3/6/UART7，没有 UART4 分支，
   也不会有 else 报错，所以这里自己配时钟和 GPIO，不会被 MspInit 覆盖。
   原理图 CN8/CN9：PC10=UART4_TX，PC11=UART4_RX，AF8；12V 由扩展板供给。
   接收用 RXNE 中断 + 环形缓冲（非阻塞），发送用阻塞 HAL_UART_Transmit（13 字节约 1.1ms）；
   中断优先级 3，低于底盘四轮(1)和视觉/姿态(2)，不会抢轮子的时间。 */
uint8_t zdt_gan_chushihua_chuankou(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_UART4_CLK_ENABLE();

    /* RX 加上拉，避免电机没上电时悬空收到乱码 */
    gpio.Pin       = GPIO_PIN_10 | GPIO_PIN_11;
    gpio.Mode      = GPIO_MODE_AF_PP;
    gpio.Pull      = GPIO_PULLUP;
    gpio.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio.Alternate = GPIO_AF8_UART4;
    HAL_GPIO_Init(GPIOC, &gpio);

    zdt_gan_huart.Instance = UART4;
    zdt_gan_huart.Init = (UART_InitTypeDef){
        .BaudRate       = 115200,
        .WordLength     = UART_WORDLENGTH_8B,
        .StopBits       = UART_STOPBITS_1,
        .Parity         = UART_PARITY_NONE,
        .Mode           = UART_MODE_TX_RX,
        .HwFlowCtl      = UART_HWCONTROL_NONE,
        .OverSampling   = UART_OVERSAMPLING_16,
        .OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE,
    };
    zdt_gan_huart.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;

    if (HAL_UART_Init(&zdt_gan_huart) != HAL_OK) return 0;

    /* 接收中断优先级 3：底盘四轮 USART2(DMA) 是 1，视觉/姿态/HC05 是 2，
       结构电机放最低，任何情况下都不抢轮子的中断响应。 */
    zdt_gan_rx_qing();
    __HAL_UART_CLEAR_OREFLAG(&zdt_gan_huart);
    __HAL_UART_ENABLE_IT(&zdt_gan_huart, UART_IT_RXNE);
    HAL_NVIC_SetPriority(UART4_IRQn, 3, 0);
    HAL_NVIC_EnableIRQ(UART4_IRQn);

    return 1;
}

/* 求绝对值：只为省掉 libm，不引入 math.h */
static float jue_dui(float x)
{
    return (x < 0.0f) ? -x : x;
}

/* 每轴换算：脉冲/mm、计数/mm，都从本轴 mei_quan_mm 现算 */
static float maichong_mei_mm(const ZDT_JS *z)
{
    return ZDT_MAICHONG_QUAN / z->peizhi.mei_quan_mm;
}

static float jishu_mei_mm(const ZDT_JS *z)
{
    return ZDT_JISHU_QUAN / z->peizhi.mei_quan_mm;
}

/* 机械参数是否已配置好，未配置的轴不允许运动 */
static uint8_t peizhi_youxiao(const ZDT_JS *z)
{
    /* 允许单向行程：42 零点在最高点，xingcheng_mm=0，只有负向 200mm 可用 */
    return (z->peizhi.mei_quan_mm > 0.0f &&
            (z->peizhi.xingcheng_mm > 0.0f || z->peizhi.fuxingcheng_mm > 0.0f)) ? 1 : 0;
}

/* 绑定串口、地址、参数，上电后每轴调用一次
   28 轴：zdt_chushihua(&zdt,   &zdt_gan_huart, 1, &ZDT_PEIZHI_28);
   42 轴：zdt_chushihua(&zdt42, &zdt_gan_huart, 2, &ZDT_PEIZHI_42); */
void zdt_chushihua(ZDT_JS *z, UART_HandleTypeDef *chuan, uint8_t dizhi,
                   const ZDT_PEIZHI *peizhi)
{
    z->chuan = chuan;
    z->dizhi = dizhi;
    if (peizhi) z->peizhi = *peizhi;
    z->hui_chang = 0;
    z->yuan_dian_jishu = 0;
    z->yuan_dian_youxiao = 0;
}

/* 发送，返回实际发出的字节数，0 表示失败 */
uint16_t zdt_fasong(ZDT_JS *z, uint8_t *shuju, uint16_t chang)
{
    if (z->chuan == NULL) return 0;
    /* 发新命令前丢掉上一帧残留字节并清溢出标志，保证回包从新帧第一个字节开始 */
    zdt_gan_rx_qing();
    __HAL_UART_CLEAR_OREFLAG(z->chuan);
    z->chuan->ErrorCode = HAL_UART_ERROR_NONE;
    if (HAL_UART_Transmit(z->chuan, shuju, chang, 50) != HAL_OK) return 0;
    return chang;
}

/* 接收：从环形缓冲取字节，超过等待时间没有新字节就认为一帧结束
   首字节单独给 30ms，等电机响应；其余字节按帧间间隔收
   硬件收数在中断里完成，这里只等缓冲；等待时用 WFI 让出 CPU */
uint16_t zdt_shou(ZDT_JS *z, uint16_t jiange_ms)
{
    uint32_t t0;
    uint16_t deng;
    uint8_t b;

    z->hui_chang = 0;
    if (z->chuan == NULL) return 0;

    t0 = HAL_GetTick();
    while (z->hui_chang < ZDT_HUI_ZUIDA)
    {
        deng = (z->hui_chang == 0) ? 30u : jiange_ms;
        if (!zdt_gan_rx_qu(&b))
        {
            if ((HAL_GetTick() - t0) >= deng) break;
            __WFI();                        /* 等接收中断或 SysTick，不空转 */
            continue;
        }
        z->hui[z->hui_chang++] = b;
        t0 = HAL_GetTick();                 /* 每收到一个字节重新计时 */
    }
    return z->hui_chang;
}

/* 控制命令的确认判定
   确认包：地址 02 02 6B
   功能包：地址 功能码 02 6B
   两者共同点是第 3 字节为 02、帧尾 6B、地址与本机一致 */
static uint8_t zdt_queren(ZDT_JS *z)
{
    if (z->hui_chang < 4) return 0;
    if (z->hui[0] != z->dizhi) return 0;
    if (z->hui[2] != 0x02) return 0;
    if (z->hui[z->hui_chang - 1] != ZDT_JIAOYAN) return 0;
    return 1;
}

/* 读版本：地址 1F 6B */
void zdt_du_banben(ZDT_JS *z)
{
    uint8_t f[3] = {z->dizhi, 0x1F, ZDT_JIAOYAN};
    uint8_t i, n;
    zdt_fasong(z, f, 3);
    n = (uint8_t)zdt_shou(z, 3);
    zdt_ceshi.banben_chang = n;
    for (i = 0; i < n && i < 8; i++) zdt_ceshi.banben[i] = z->hui[i];
}

/* 使能：地址 F3 AB 01 00 6B */
uint8_t zdt_shineng(ZDT_JS *z, uint8_t kai)
{
    uint8_t f[6] = {z->dizhi, 0xF3, 0xAB, kai, 0x00, ZDT_JIAOYAN};
    if (!zdt_fasong(z, f, 6)) return 0;
    zdt_shou(z, 3);
    return zdt_queren(z);
}

/* 严格使能探针：只认 F3 的应答，0x02=成功，0x12=已经使能；
   回包必须带 0xF3 功能码，避免把 9F 到达通知误判成使能成功 */
static uint8_t zdt_shineng_cha(ZDT_JS *z)
{
    uint8_t f[6] = {z->dizhi, 0xF3, 0xAB, 0x01, 0x00, ZDT_JIAOYAN};

    if (!zdt_fasong(z, f, 6)) return 0;
    zdt_shou(z, 3);
    return (z->hui_chang >= 4
            && z->hui[0] == z->dizhi
            && z->hui[1] == 0xF3
            && (z->hui[2] == 0x02 || z->hui[2] == 0x12));
}


/* 速度模式：地址 F6 方向 转速H 转速L 加速度 00 6B */
uint8_t zdt_sudu(ZDT_JS *z, uint8_t fangxiang, uint16_t zhuansu, uint8_t jiasudu)
{
    uint8_t f[8] = {z->dizhi, 0xF6, fangxiang,
                    (uint8_t)(zhuansu >> 8), (uint8_t)zhuansu,
                    jiasudu, 0x00, ZDT_JIAOYAN};
    if (!zdt_fasong(z, f, 8)) return 0;
    zdt_shou(z, 3);
    return zdt_queren(z);
}

/* 位置模式：地址 FD 方向 转速H 转速L 加速度 脉冲4字节 运动模式 同步 6B
   方向：00=CW，01=CCW；运动模式(手册 5.3.12 第57页)：
   00=相对上一次目标位置，01=相对坐标零点绝对位置，02=相对当前实时位置 */
uint8_t zdt_weizhi(ZDT_JS *z, uint8_t fangxiang, uint16_t zhuansu, uint8_t jiasudu,
                   uint32_t maichong, uint8_t moshi)
{
    uint8_t f[13];
    f[0]  = z->dizhi;
    f[1]  = 0xFD;
    f[2]  = fangxiang;
    f[3]  = (uint8_t)(zhuansu >> 8);
    f[4]  = (uint8_t)zhuansu;
    f[5]  = jiasudu;
    f[6]  = (uint8_t)(maichong >> 24);
    f[7]  = (uint8_t)(maichong >> 16);
    f[8]  = (uint8_t)(maichong >> 8);
    f[9]  = (uint8_t)maichong;
    f[10] = moshi;
    f[11] = 0x00;
    f[12] = ZDT_JIAOYAN;
    if (!zdt_fasong(z, f, 13)) return 0;
    zdt_shou(z, 3);
    return zdt_queren(z);
}

/* 立即停止：地址 FE 98 00 6B */
uint8_t zdt_tingzhi(ZDT_JS *z)
{
    uint8_t f[5] = {z->dizhi, 0xFE, 0x98, 0x00, ZDT_JIAOYAN};
    if (!zdt_fasong(z, f, 5)) return 0;
    zdt_shou(z, 3);
    return zdt_queren(z);
}

/* 解除堵转保护：地址 0E 52 6B */
uint8_t zdt_jiechu_duzhuan(ZDT_JS *z)
{
    uint8_t f[4] = {z->dizhi, 0x0E, 0x52, ZDT_JIAOYAN};
    if (!zdt_fasong(z, f, 4)) return 0;
    zdt_shou(z, 3);
    return zdt_queren(z);
}

/* 将当前位置角度清零：地址 0A 6D 6B，回包 地址 0A 02 6B
   手册 5.2.3；清零后当前位置就是绝对坐标 0 点 */
uint8_t zdt_qingling_weizhi(ZDT_JS *z)
{
    uint8_t f[4] = {z->dizhi, 0x0A, 0x6D, ZDT_JIAOYAN};
    if (!zdt_fasong(z, f, 4)) return 0;
    zdt_shou(z, 3);
    if (z->hui_chang >= 4 && z->hui[0] == z->dizhi
        && z->hui[1] == 0x0A && z->hui[2] == 0x02) return 1;
    return 0;
}

/* 读状态：地址 3A 6B，回包 地址 3A 状态 6B */
uint8_t zdt_du_zhuangtai(ZDT_JS *z, uint8_t *zhuangtai)
{
    uint8_t f[3] = {z->dizhi, 0x3A, ZDT_JIAOYAN};
    zdt_fasong(z, f, 3);
    zdt_shou(z, 3);
    if (z->hui_chang >= 4 && z->hui[0] == z->dizhi && z->hui[1] == 0x3A)
    {
        if (zhuangtai) *zhuangtai = z->hui[2];
        return 1;
    }
    return 0;
}

/* 读回零状态标志：地址 3B 6B，回包 地址 3B 标志 6B
   bit2=0x04 正在回零，bit3=0x08 回零失败，两者都为 0 即回零成功 */
uint8_t zdt_du_huiling_flag(ZDT_JS *z, uint8_t *biaozhi)
{
    uint8_t f[3] = {z->dizhi, 0x3B, ZDT_JIAOYAN};
    zdt_fasong(z, f, 3);
    zdt_shou(z, 3);
    if (z->hui_chang >= 4 && z->hui[0] == z->dizhi && z->hui[1] == 0x3B)
    {
        if (biaozhi) *biaozhi = z->hui[2];
        return 1;
    }
    return 0;
}

/* 读实时位置：地址 36 6B，回包 地址 36 符号 位置4字节 6B，单位 65536/圈 */
int32_t zdt_du_weizhi(ZDT_JS *z, uint8_t *chenggong)
{
    uint8_t f[3] = {z->dizhi, 0x36, ZDT_JIAOYAN};
    int32_t wz;
    zdt_fasong(z, f, 3);
    zdt_shou(z, 3);
    if (z->hui_chang >= 8 && z->hui[0] == z->dizhi && z->hui[1] == 0x36)
    {
        wz = ((int32_t)z->hui[3] << 24) | ((int32_t)z->hui[4] << 16)
           | ((int32_t)z->hui[5] << 8)  | (int32_t)z->hui[6];
        if (z->hui[2]) wz = -wz;
        if (chenggong) *chenggong = 1;
        return wz;
    }
    if (chenggong) *chenggong = 0;
    return 0;
}

/* 主动触发回零：地址 9A 模式 00 6B，模式 02 = 无限位碰撞回零
   返回 1 = 驱动器已接受并开始回零（0x02 执行 / 0x12 当前已在零点） */
uint8_t zdt_huiling_chufa(ZDT_JS *z)
{
    uint8_t f[5] = {z->dizhi, 0x9A, 0x02, 0x00, ZDT_JIAOYAN};
    if (!zdt_fasong(z, f, 5)) return 0;
    zdt_shou(z, 3);
    return (z->hui_chang >= 4 && z->hui[0] == z->dizhi
            && z->hui[1] == 0x9A
            && (z->hui[2] == 0x02 || z->hui[2] == 0x12)) ? 1 : 0;
}

/* 等到位：轮询状态字节 bit1，1=到位 */
uint8_t zdt_deng_daowei(ZDT_JS *z, uint32_t chaoshi_ms)
{
    uint32_t t0 = HAL_GetTick();
    uint8_t zt;
    while ((HAL_GetTick() - t0) < chaoshi_ms)
    {
        if (zdt_du_zhuangtai(z, &zt) && (zt & 0x02)) return 1;
        HAL_Delay(5);
    }
    return 0;
}

/* 回零结束后记录软件参考点：读一次驱动器坐标，之后 mm 换算都以它为 0
   硬件回零时它通常是 0；如果回零后有退让角（O_SL_RP），这里自动扣掉
   9F 插帧可能导致单次读失败，重试 3 次 */
uint8_t zdt_jilu_lingdian(ZDT_JS *z)
{
    uint8_t ok = 0, i;

    for (i = 0; i < 3; i++)
    {
        int32_t p = zdt_du_weizhi(z, &ok);
        if (ok)
        {
            z->yuan_dian_jishu = p;
            z->yuan_dian_youxiao = 1;
            zdt_ceshi.dangqian_mm = 0.0f;
            return 1;
        }
        HAL_Delay(50);
    }
    return 0;
}


/* 读当前相对原点的毫米位置 */
uint8_t zdt_du_mm(ZDT_JS *z, float *mm)
{
    uint8_t ok = 0;
    int32_t p;
    if (!z->yuan_dian_youxiao || !peizhi_youxiao(z)) return 0;
    p = zdt_du_weizhi(z, &ok);
    if (!ok) return 0;
    *mm = (float)(p - z->yuan_dian_jishu) / jishu_mei_mm(z);
    if (z->peizhi.du_fan) *mm = -*mm;          /* 42 实测：上升时计数减小，读数取反 */
    zdt_ceshi.dangqian_mm = *mm;
    return 1;
}

/* 相对走一段毫米，正数向伸出方向，负数向缩回方向 */
static uint8_t zou_xiangdui_mm(ZDT_JS *z, float mm, uint16_t zhuansu, uint8_t jiasudu)
{
    int32_t mai;
    uint8_t fx;
    uint32_t n;

    if (!peizhi_youxiao(z)) return 0;

    if (mm >= 0.0f) mai = (int32_t)(mm * maichong_mei_mm(z) + 0.5f);
    else            mai = (int32_t)(mm * maichong_mei_mm(z) - 0.5f);

    if (mai == 0) return 1;

    fx = (mai > 0) ? (ZDT_ZHENGXIANG_CCW ? 1 : 0) : (ZDT_ZHENGXIANG_CCW ? 0 : 1);
    n  = (uint32_t)((mai > 0) ? mai : -mai);

    if (!zdt_weizhi(z, fx, zhuansu, jiasudu, n, 2)) return 0;
    HAL_Delay(50);            /* 等电机真正启动，避免上一次的到位标志误判 */
    return zdt_deng_daowei(z, 30000);
}

/* 绝对定位：走到 mubiao_mm 这个坐标（0~本轴行程）
   做法：读实测位置算出增量，多走余量再反向贴回，消除背隙
   返回 1=到位 */
uint8_t zdt_zou_dao_mm(ZDT_JS *z, float mubiao_mm, uint16_t zhuansu, uint8_t jiasudu)
{
    float dangqian;
    uint8_t n;

    if (!peizhi_youxiao(z)) return 0;                       /* 参数没配，禁止运动 */
    if (mubiao_mm < -z->peizhi.fuxingcheng_mm
        || mubiao_mm > z->peizhi.xingcheng_mm) return 0;
    if (!z->yuan_dian_youxiao) return 0;

    for (n = 0; n < 3; n++)     /* 第一次定位 + 最多两次补位 */
    {
        if (!zdt_du_mm(z, &dangqian)) return 0;
        if (jue_dui(mubiao_mm - dangqian) < z->peizhi.daowei_wucha) return 1;

        /* 先越过目标一段余量 */
        if (!zou_xiangdui_mm(z, mubiao_mm + z->peizhi.danxiang_yuliang - dangqian,
                             zhuansu, jiasudu)) return 0;
        /* 再反向贴回目标，接触面方向一致 */
        if (!zou_xiangdui_mm(z, -z->peizhi.danxiang_yuliang,
                             z->peizhi.jinbi_zhunsu, jiasudu)) return 0;
    }

    if (!zdt_du_mm(z, &dangqian)) return 0;
    return (jue_dui(mubiao_mm - dangqian) < 0.1f) ? 1 : 0;
}

/* ===================== 单轴非阻塞运动层 ===================== */

GAN_YD   gan_yd[2];

/* 轴号 → 轴对象 */
static ZDT_JS *gan_zhou(uint8_t zhou)
{
    return (zhou == GAN_ZHOU_42) ? &zdt42 : &zdt;
}

/* 使能重试：15 次 × 200ms，1=被确认 */
static uint8_t gan_shineng_zhongshi(ZDT_JS *z)
{
    uint8_t i;
    for (i = 0; i < 15; i++)
    {
        if (zdt_shineng_cha(z)) return 1;
        HAL_Delay(200);
    }
    return 0;
}

/* 回零可信判据：碰撞回零会把碰撞位置设为坐标 0（手册 §3.2.3），
   正常回零后 0x36 应接近 0。0x3B 的 bit2/bit3 全 0 同时表示"回零成功"
   和"从未回零"，所以必须用绝对位置兜底。3000 计数约 16.5°：
   42 约 1.9mm、28 约 5.7mm，远大于回零后弹性回弹量。 */
#define GAN_HUILING_WUCHA   3000

/* 每轴主动补发回零的次数上限，防止电机堵死时无限触发；用尽后放弃并交主循环 */
static uint8_t s_bufa_huiling[2] = {0U, 0U};

/* 上电准备（驱动器自主碰撞回零：回零模式 Senless、O_POT_En 使能）：
   deng_dai=1：上电首次，最多阻塞 12s 等回零；
   deng_dai=0：主循环续试，本轮只查一次（<=100ms）立即返回，绝不卡主循环。
   判定分支：
     0x00 "完成" -> 读 0x36 校验 |p| < 3000；偏离判假回零并补发 0x9A；
     0x08 失败   -> 补发 0x9A 重新回零；
     0x04 回零中 -> 继续等。
   只有"标志完成 + 位置合格"才往下读版本/清堵转/补使能/记零点。 */
static uint8_t gan_shangdian_zhunbei(ZDT_JS *z, uint8_t deng_dai)
{
    uint8_t zt = 0;
    uint32_t t0 = HAL_GetTick();
    uint8_t tongxun = 0;
    uint8_t idx = (z->dizhi == 2U) ? 1U : 0U;

    for (;;)
    {
        uint8_t biaozhi = 0;

        if (zdt_du_huiling_flag(z, &biaozhi))
        {
            uint8_t zhuang = biaozhi & 0x0CU;
            uint8_t ok = 0;
            int32_t p = 0;

            tongxun = 1U;

            if (zhuang == 0x00U)           /* 标志"完成"：可能真成功，也可能从未回零 */
            {
                p = zdt_du_weizhi(z, &ok);
                if (ok && (p > -GAN_HUILING_WUCHA) && (p < GAN_HUILING_WUCHA))
                {
                    break;                 /* 位置合格，回零可信 */
                }
                if (ok && (s_bufa_huiling[idx] < 3U) && zdt_huiling_chufa(z))
                {
                    s_bufa_huiling[idx]++;
                    t0 = HAL_GetTick();
                    DBG_Printf("[gan] z%d fake-home p=%ld retry %d\r\n",
                               (int)z->dizhi, (long)p, (int)s_bufa_huiling[idx]);
                }
            }
            else if (zhuang == 0x08U)      /* 回零失败：重新触发 */
            {
                if ((s_bufa_huiling[idx] < 3U) && zdt_huiling_chufa(z))
                {
                    s_bufa_huiling[idx]++;
                    t0 = HAL_GetTick();
                    DBG_Printf("[gan] z%d home FAIL retry %d\r\n",
                               (int)z->dizhi, (int)s_bufa_huiling[idx]);
                }
            }
            /* 0x04 正在回零：什么都不做，落到下面等待 */
        }

        if (!deng_dai) return 0;           /* 续试：本轮只查一次，立即返回 */
        if ((HAL_GetTick() - t0) > 12000U)
        {
            gan_shibai_guan = tongxun ? 5U : 1U;
            DBG_Printf("[gan] z%d home %s\r\n", (int)z->dizhi, tongxun ? "TIMEOUT" : "NO-REPLY");
            return 0;
        }
        HAL_Delay(100);
    }

    zdt_du_banben(z);
    DBG_Printf("[gan] addr=%d ver_len=%d\r\n", (int)z->dizhi, (int)zdt_ceshi.banben_chang);

    zdt_jiechu_duzhuan(z);                 /* 清残留堵转保护，否则后面的命令会被拒 */
    if (!gan_shineng_zhongshi(z)) { gan_shibai_guan = 3; DBG_Print("[gan] enable FAIL\r\n"); return 0; }

    if (zdt_du_zhuangtai(z, &zt)) zdt_ceshi.zhuangtai = zt;
    if (!zdt_jilu_lingdian(z)) { gan_shibai_guan = 4; DBG_Print("[gan] lingdian FAIL\r\n"); return 0; }
    DBG_Print("[gan] ready\r\n");
    return 1;
}

/* 串口只配置一次：主循环续试时不重复注册 UART4 接收中断 */
static uint8_t s_chuankou_yi_peizhi = 0U;

/* 幂等初始化：已就绪的轴直接跳过，不重配参数、不重复回零。
   因此 28 失败不会连累 42 再撞一次；可在主循环里反复续试。 */
uint8_t gan_chushihua(uint8_t deng_dai)
{
    uint8_t hao = zdt.yuan_dian_youxiao;
    uint8_t ge  = zdt42.yuan_dian_youxiao;

    if (!s_chuankou_yi_peizhi)
    {
        if (!zdt_gan_chushihua_chuankou()) { gan_shibai_guan = 9; return 0; }
        s_chuankou_yi_peizhi = 1U;
    }

    if (!hao)
    {
        zdt_chushihua(&zdt, &zdt_gan_huart, 1, &ZDT_PEIZHI_28);
        hao = gan_shangdian_zhunbei(&zdt, deng_dai);
    }
    if (!ge)
    {
        zdt_chushihua(&zdt42, &zdt_gan_huart, 2, &ZDT_PEIZHI_42);
        ge = gan_shangdian_zhunbei(&zdt42, deng_dai);
    }
    return (hao && ge) ? 1u : 0u;
}

/* 运行期限速：0=用该轴默认转速；非 0 时覆盖，按轴号生效 */
static uint16_t s_su_fugai[2] = {0U, 0U};
static uint16_t s_js_fugai[2] = {0U, 0U};   /* 加速度档覆盖：0=用该轴默认 */

void gan_she_sudu(uint8_t zhou, uint16_t rpm)
{
    if (zhou < 2U) { s_su_fugai[zhou] = rpm; }
}

/* 按轴设置加速度档覆盖：0=恢复该轴默认（数值越小起停越柔） */
void gan_she_js(uint8_t zhou, uint16_t js)
{
    if (zhou < 2U) { s_js_fugai[zhou] = js; }
}

/* 相对增量下发：帧发出即算成功，不拿应答判成败；真没走由 15s 超时兜底 */
static uint8_t gan_fasong_xiangdui(ZDT_JS *z, float mm, uint8_t zhou)
{
    int32_t mai;
    uint8_t fx;

    mai = (int32_t)(mm * maichong_mei_mm(z) + ((mm > 0.0f) ? 0.5f : -0.5f));
    if (mai == 0) return 1;
    fx = (mai > 0) ? (ZDT_ZHENGXIANG_CCW ? 1U : 0U)
                   : (ZDT_ZHENGXIANG_CCW ? 0U : 1U);
    {
      uint16_t su = (s_su_fugai[zhou] != 0U) ? s_su_fugai[zhou]
                                             : z->peizhi.dingwei_zhunsu;
      uint16_t js = (s_js_fugai[zhou] != 0U) ? s_js_fugai[zhou]
                                             : z->peizhi.dingwei_jiasudu;
    if (!zdt_weizhi(z, fx, su, js,
                      (uint32_t)((mai > 0) ? mai : -mai), 2))   /* 运动模式 02：相对当前实时位置 */
    {
        DBG_Printf("[gan] z%d CMD-REJ\r\n", (int)z->dizhi);
        return 0;
    }
    }
    return 1;
}

uint8_t gan_mingling(uint8_t zhou, float mubiao_mm)
{
    ZDT_JS *z = gan_zhou(zhou);
    GAN_YD *yd = &gan_yd[zhou];
    float dangqian = 0.0f;
    float cha;

    yd->mang = 0;
    yd->buchang = 0;
    yd->guzhang = 1;                               /* 先按失败算，成功再清 */
    yd->mubiao_mm = mubiao_mm;

    if (!peizhi_youxiao(z)) { DBG_Printf("[gan] z%d REJ cfg\r\n", (int)z->dizhi); return 0; }
    if (!z->yuan_dian_youxiao) { DBG_Printf("[gan] z%d REJ no-home\r\n", (int)z->dizhi); return 0; }
    if (mubiao_mm >  z->peizhi.xingcheng_mm) { DBG_Printf("[gan] z%d REJ over+\r\n", (int)z->dizhi); return 0; }
    if (mubiao_mm < -z->peizhi.fuxingcheng_mm) { DBG_Printf("[gan] z%d REJ over-\r\n", (int)z->dizhi); return 0; }
    if (!zdt_du_mm(z, &dangqian)) dangqian = yd->shang_mb;   /* 读数失败不阻断动作 */

    yd->xian_mm = dangqian;
    yd->chufa_mm = dangqian;
    DBG_Printf("[gan] z%d tgt=%d now=%d (0.1mm)\r\n", (int)zhou, (int)(mubiao_mm * 10.0f), (int)(dangqian * 10.0f));
    cha = mubiao_mm - dangqian;                     /* 相对实际位置，配合运动模式 02 */
    yd->guzhang = 0;

    if (jue_dui(cha) <= z->peizhi.daowei_wucha)
    {
        DBG_Printf("[gan] z%d SKIP same=%d\r\n", (int)z->dizhi, (int)(dangqian * 10.0f));
        yd->shang_mb = mubiao_mm;
        return 1;                                    /* 已在目标上 */
    }

    if (!gan_fasong_xiangdui(z, cha, zhou)) { yd->guzhang = 1; return 0; }
    yd->shang_mb = mubiao_mm;

    yd->mang = 1;
    yd->qibu = 0;
    yd->t0 = HAL_GetTick();
    return 1;
}

void gan_lunxun(void)
{
    static uint32_t shang_ci[2] = {0u, 0u};
    uint8_t i, zt = 0;
    float xian;
    uint32_t now = HAL_GetTick();

    for (i = 0; i < 2; i++)
    {
        GAN_YD *yd = &gan_yd[i];
        ZDT_JS *z = gan_zhou(i);

        if (!yd->mang) continue;
        if ((now - shang_ci[i]) < GAN_CHA_XUN_MS) continue;
        shang_ci[i] = now;

        if (!zdt_du_zhuangtai(z, &zt))             /* 通讯失败容忍 3 秒 */
        {
            if ((now - yd->t0) > 3000u) { DBG_Printf("[gan] z%d NO-REPLY\r\n", (int)i); yd->mang = 0; yd->guzhang = 1; }
            continue;
        }

        if (!yd->qibu)
        {
            if ((zt & 0x02) == 0)
            {
                yd->qibu = 1;                      /* 确认真起步了 */
            }
            else if ((now - yd->t0) > 300u)
            {
                float ss = 0.0f;                   /* 起步沿漏采时的兜底 */
                if (zdt_du_mm(z, &ss))
                {
                    if (jue_dui(yd->mubiao_mm - ss) <= 0.5f)
                    {
                        yd->xian_mm = ss;
                        yd->mang = 0;              /* 已到位，直接算完成 */
                    }
                    else if (((yd->mubiao_mm - ss) * (yd->mubiao_mm - yd->chufa_mm)) < -6.0f)
                    {
                        zdt_tingzhi(z);            /* 越过目标 6mm 以上：失控保护 */
                        DBG_Printf("[gan] z%d GUO now=%d STOP\r\n", (int)i, (int)(ss * 10.0f));
                        yd->mang = 0;
                        yd->guzhang = 1;
                    }
                }
            }
        }
        else if (zt & 0x02)                        /* 到位标志回来 */
        {
            if (!zdt_du_mm(z, &xian)) xian = yd->mubiao_mm;
            yd->xian_mm = xian;
            DBG_Printf("[gan] z%d dao=%d (0.1mm)\r\n", (int)i, (int)(xian * 10.0f));

            yd->mang = 0;                          /* 位置模式自身闭环到位；位置读数不可信时补位会越补越远，先关掉 */
        }

        if (yd->mang && ((HAL_GetTick() - yd->t0) > GAN_DONGZUO_MS))
        {
            DBG_Printf("[gan] z%d TIMEOUT\r\n", (int)i);
            zdt_tingzhi(z);                        /* 超时：停该轴 */
            yd->mang = 0;
            yd->guzhang = 1;
        }
    }
}

/* 取放任务层见 App/Arm/jixiebi.c：本文件只保留协议、轴抽象和运动层 */
