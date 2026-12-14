#ifndef __ZDT_GAN_H
#define __ZDT_GAN_H

#include "main.h"

/* ===== 结构电机总线（CN8/CN9）：PC10=TX / PC11=RX，UART4，AF8，115200，12V =====
 * 28 伸缩轴：地址 1；42 升降轴：地址 2（两台挂在同一条 UART4 总线上）
 * 注意：本文件只管结构电机，底盘 USART2 的 ZDT 驱动仍在 zdt_protocol/zdt_cmd。 */

/* ===== 通信参数（28/42 完全一致，固件都是 Emm/XS 二代） ===== */
#define ZDT_JIAOYAN       0x6B     /* 帧尾校验，固定值 */
#define ZDT_HUI_ZUIDA     32       /* 回包缓冲长度 */
#define ZDT_MAICHONG_QUAN 3200.0f  /* 每圈脉冲数，1.8° 16 细分 */
#define ZDT_JISHU_QUAN    65536.0f /* 每圈编码器计数 */

/* ===== 每轴机械与运动参数 =====
 * 28/42 唯一需要分开的地方：传动比、行程、速度
 * 通信协议、地址、波特率、脉冲/计数当量完全相同 */
typedef struct
{
    float    mei_quan_mm;      /* 每圈走多少毫米：28=齿轮齿条实测，42=丝杆导程 */
    float    xingcheng_mm;     /* 有效行程，mm */
    float    fuxingcheng_mm;   /* 零点以下可用行程，mm；0=不允许负值 */
    uint16_t dingwei_zhunsu;   /* 长距离定位转速，RPM */
    uint8_t  dingwei_jiasudu;  /* 加速度档 0~255，越大起步越快 */
    uint16_t jinbi_zhunsu;     /* 贴目标时的低速，RPM */
    float    danxiang_yuliang; /* 单向逼近余量，mm，用来吃背隙 */
    float    daowei_wucha;     /* 认为已到位的误差，mm */
    uint8_t  du_fan;           /* 位置读数取反：1=运动正方向时 0x36 计数减小，读数乘 -1 */
} ZDT_PEIZHI;

/* 28 伸缩轴：齿轮 20 齿模数 2，实测一圈齿条走 124mm */
extern const ZDT_PEIZHI ZDT_PEIZHI_28;

/* 42 升降轴：丝杆传动，导程 40.5mm、行程 200mm 已实测，零点以下 50mm
 * 速度/行程要调只改 zdt_gan.c 里的 ZDT_PEIZHI_42 */
extern const ZDT_PEIZHI ZDT_PEIZHI_42;

/* 回包解析结果，两轴共用（调试观察用，最新一次读数） */
typedef struct
{
    uint8_t  banben[8];        /* 读版本原始回包 */
    uint8_t  banben_chang;     /* 版本回包字节数，0=没收到 */
    uint8_t  shineng_ok;       /* 使能是否被确认 */
    uint8_t  zhuangtai;        /* 状态字节 */
    uint8_t  sudu_ok;          /* 速度模式是否被确认 */
    uint8_t  weizhi_ok;        /* 自检去程（伸出 100mm）是否到位 */
    uint8_t  daowei_ok;        /* 自检回程（回到原点）是否到位 */
    uint8_t  yuandian_ok;      /* 绝对零点是否设置成功 */
    float    dangqian_mm;      /* 当前相对原点位置，毫米 */
    int32_t  weizhi_1;         /* 第一次读位置，65536/圈 */
    int32_t  weizhi_2;         /* 第二次读位置 */
    uint8_t  du_weizhi_ok;     /* 读位置是否成功 */
} ZDT_CESHI;

/* 单个轴对象：每台电机一个，地址、串口、参数、回包、原点各自独立
 * 28 轴：地址 1，UART4，ZDT_PEIZHI_28
 * 42 轴：地址 2，UART4，ZDT_PEIZHI_42 */
typedef struct
{
    UART_HandleTypeDef *chuan;        /* 绑定的串口 */
    uint8_t  dizhi;                   /* 本机地址，1~255 */
    ZDT_PEIZHI peizhi;                /* 本轴机械与运动参数 */
    uint8_t  hui[ZDT_HUI_ZUIDA];      /* 最近一次原始回包 */
    uint16_t hui_chang;               /* 回包字节数，0 表示没收到 */
    int32_t  yuan_dian_jishu;         /* 绝对零点对应的编码器计数 */
    uint8_t  yuan_dian_youxiao;       /* 原点是否已建立 */
} ZDT_JS;

extern UART_HandleTypeDef zdt_gan_huart; /* UART4 句柄，Watch 可看 */
extern ZDT_JS    zdt;                    /* 28 伸缩轴 */
extern ZDT_JS    zdt42;                  /* 42 升降轴：导程 40.5mm、行程 200mm */
extern ZDT_CESHI zdt_ceshi;
extern uint8_t   gan_shibai_guan;  /* 上电自检失败关卡 */

/* UART4 物理层初始化：PC10/PC11 复用 AF8，115200 8N1
 * 返回 1=成功，0=失败；上电只调一次，必须在 zdt_chushihua 之前 */
uint8_t  zdt_gan_chushihua_chuankou(void);

/* 初始化：绑定串口、地址、参数，每轴调用一次 */
void     zdt_chushihua(ZDT_JS *z, UART_HandleTypeDef *chuan, uint8_t dizhi,
                       const ZDT_PEIZHI *peizhi);

/* 底层收发 */
uint16_t zdt_fasong(ZDT_JS *z, uint8_t *shuju, uint16_t chang);
uint16_t zdt_shou(ZDT_JS *z, uint16_t jiange_ms);

/* 控制指令，返回 1 表示电机确认收到 */
uint8_t  zdt_shineng(ZDT_JS *z, uint8_t kai);
uint8_t  zdt_sudu(ZDT_JS *z, uint8_t fangxiang, uint16_t zhuansu, uint8_t jiasudu);
uint8_t  zdt_weizhi(ZDT_JS *z, uint8_t fangxiang, uint16_t zhuansu, uint8_t jiasudu,
                    uint32_t maichong, uint8_t moshi);
uint8_t  zdt_tingzhi(ZDT_JS *z);
uint8_t  zdt_jiechu_duzhuan(ZDT_JS *z);
uint8_t  zdt_qingling_weizhi(ZDT_JS *z);   /* 将当前位置角度清零 */

/* 查询 */
uint8_t  zdt_du_zhuangtai(ZDT_JS *z, uint8_t *zhuangtai);
uint8_t  zdt_du_huiling_flag(ZDT_JS *z, uint8_t *biaozhi);  /* 0x3B 回零状态：0x04 进行中/0x08 失败/0 成功 */
uint8_t  zdt_huiling_chufa(ZDT_JS *z);                     /* 0x9A 主动触发无限位碰撞回零 */
int32_t  zdt_du_weizhi(ZDT_JS *z, uint8_t *chenggong);
void     zdt_du_banben(ZDT_JS *z);
uint8_t  zdt_deng_daowei(ZDT_JS *z, uint32_t chaoshi_ms);

/* 原点与绝对定位 */
uint8_t  zdt_jilu_lingdian(ZDT_JS *z);    /* 回零后读坐标，记为 mm 换算的 0 点 */
uint8_t  zdt_du_mm(ZDT_JS *z, float *mm); /* 读当前毫米位置 */
uint8_t  zdt_zou_dao_mm(ZDT_JS *z, float mubiao_mm,
                        uint16_t zhuansu, uint8_t jiasudu);

/* ===================== 运动层参数区 =====================
 * 具体动作序列、高度、伸出量在 App/Jixiebi/quanliucheng.h 的参数区里 */
#define GAN_CHA_XUN_MS    20U      /* 状态轮询间隔，ms */
#define GAN_DONGZUO_MS 5000U       /* 单步运动超时，ms；按最慢轴 100mm 约 1.8s 留余量 */

/* 轴编号 */
#define GAN_ZHOU_28 0U
#define GAN_ZHOU_42 1U

/* 单轴非阻塞运动状态：Watch 看 gan_yd[0]/gan_yd[1] */
typedef struct
{
    uint8_t  mang;        /* 1=本次运动未结束 */
    uint8_t  qibu;        /* 1=已确认起步 */
    uint8_t  guzhang;     /* 1=通讯/超时/越界故障 */
    uint8_t  buchang;     /* 已补位次数 */
    float    mubiao_mm;   /* 目标位置 */
    float    xian_mm;     /* 最近实测位置 */
    float    shang_mb;    /* 上一次下发目标（运动模式 00 的基准） */
    float    chufa_mm;    /* 本次动作起点 */
    uint32_t t0;          /* 起步时刻 */
} GAN_YD;

extern GAN_YD   gan_yd[2];

/* 初始化：UART4 + 两轴绑定 + 等驱动器回零 + 使能 + 记零点
   1=两轴都就绪；0=至少一轴失败 */
uint8_t gan_chushihua(uint8_t deng_dai);   /* deng_dai=1 阻塞等回零（上电首次）；0=本轮只查一次不阻塞（续试） */

/* 单轴非阻塞定位：下发即返回，1=已下发或已在目标，0=参数/通讯错误 */
uint8_t gan_mingling(uint8_t zhou, float mubiao_mm);

/* 按轴设置定位转速覆盖：rpm=0 恢复该轴默认转速（高位慢、低位快用） */
void    gan_she_sudu(uint8_t zhou, uint16_t rpm);

/* 按轴设置加速度档覆盖：js=0 恢复该轴默认（数值越小起停越柔） */
void    gan_she_js(uint8_t zhou, uint16_t js);

/* 轴状态轮询：由主循环内部调用，也可单独调用 */
void    gan_lunxun(void);
#endif /* __ZDT_GAN_H */
