/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include <math.h>
#include "usart.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "board.h"
#include "app.h"
#include "zdt_gan.h"   /* 结构电机：28 伸缩 + 42 升降，UART4 */
#include "dipan.h"     /* 底盘舵机：PC6 / SERVO_1 */
#include "jiazhua.h"
#include "actuator.h"  /* 三接口：Actuator_Grab/Place/ArmIsDone */
#include "quanliucheng.h" /* 机械臂全流程状态机 + 公共常量 */
#include "zhuangpan.h"  /* 转盘舵机：PC7 / SERVO_3 */
#include "vision_link.h"  /* CN4 视觉帧解析 */
#include "shijue.h"       /* 视觉目标缓存 */
#include "servo.h"    /* Servo_InitUs / SERVO_NUM */
#include "dbg.h"      /* DBG_Print / DBG_Printf */
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
/* 临时测试观测量：0等目标 1等42俯视 2读偏差 3等纠偏 4等42抓取 5等42到位 6完成 */
volatile uint8_t ceshi_zhuangtai = 0U;
volatile uint8_t ceshi_lun       = 0U;   /* 已修正轮数 */
volatile float   ceshi_du        = 0.0f; /* 底盘累计角度 */
volatile float   ceshi_mm        = 0.0f; /* 28 累计目标行程 mm */
volatile float   ceshi_42        = 0.0f; /* 42 当前目标 mm */
volatile float   ceshi_ddu       = 0.0f; /* 本轮底盘修正量 ° */
volatile float   ceshi_dmm       = 0.0f; /* 本轮 28 修正量 mm */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MPU_Config(void);
static void MX_GPIO_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* 临时测试：先不做内参精调，用固定系数做“粗调 + 精调”两段跟随。
   1) 底盘转到 180（抓取侧）
   2) 等黄色 -> 42 下探 3cm 到 -30，28 跟 y、底盘跟 x
   3) 偏差进入 CS_42_XIA_PX（或超时 CS_42_DENG_MS）-> 42 再下 10cm 到 -130
   4) 在低高度继续跟随：误差大用粗调大步长，误差小用精调半步长

   为什么用帧时间戳：摄像头约 0.5s 才发一轮坐标，
   主控若按 400ms 去修，会把同一条数据用两遍而冲过头（表现为底盘乱转）。 */
#define CS_SIQU     12.0f    /* y 死区 px，28 用：12px≈4.1mm（串口 s 可改） */
#define CS_SIQU_X   12.0f      /* x 死区 px，底盘用（串口 x 可改） */
#define CS_DU_ZX    0.7f        /* 底盘最小修正步长 °：小于舵机死区就走不动 */
#define CS_QIDONG_MS     3000U  /* 复位后等 42/28 回位再转底盘（底盘本就在 0 点）*/
#define CS_QIDONG_MAX_MS 20000U /* 回位没完成也最多等这么久，不卡死 */
#define CS_DU_PX    0.08f    /* x 每像素 -> 底盘角度（串口 d 可改，单位 0.001） */
#define CS_MM_PX    0.34f   /* 低位 28 行程/像素，约 0.34；串口 m 可改 */
/* 分界阈值取 60：粗调步长 = x*0.08，精调步长 = x*0.04，两者在 x=50 处与精调限幅 2° 相等，取 60 让切换时步长连续、不跳变。 */
#define CS_CU_PX    150       /* 偏差超过它 -> 粗调（串口 c 可改） */
#define CS_DU_CU    12.0f    /* 粗调单轮底盘限幅 ° */
#define CS_MM_CU    30.0f    /* 粗调单轮 28 限幅 mm */
#define CS_DU_XI    4.0f        /* 精调单轮底盘限幅 ° */
#define CS_MM_XI    20.0f        /* 精调单轮 28 限幅 mm */
/* 高位（42 仍在最高点）一拍定位：按几何系数一次算到位，不再逐帧爬 */
#define CS_GAO_DU_PX  0.160f /* 高位 x 每像素 -> 底盘角度（真值约 0.17，留余量） */
#define CS_GAO_MM_PX  0.580f /* 高位 y 每像素 -> 28 毫米（真值 0.60，取偏小抑制过冲） */
#define CS_GAO_DU_MAX 8.0f   /* 高位单发底盘限幅 °：小步走，不许甩 */
#define CS_GAO_MM_MAX 40.0f  /* 高位单发 28 限幅 mm */
#define CS_GAO_FA     8U   /* 高位最多拍 8 次 */
#define CS_DU_FX    (-1.0f)  /* 底盘方向：反了改 -1.0f */
#define CS_DU_SU    140.0f   /* 底盘舵机默认角速度 °/s（斜坡） */
#define CS_DU_SU_GAO 48.0f   /* 高位跟踪速度 °/s：每步 0.96° > 舵机死区 0.7°，不憋步 */
#define CS_DU_SU_DI  48.0f   /* 低位跟踪速度 °/s：每步 0.96° > 舵机死区 0.7°，不憋步 */
#define CS_DU_JS     800.0f  /* 长距离转动加速度上限 °/s²：0->70°/s 用 88ms，避免跳速猛动 */
#define CS_MM_FX    (1.0f)   /* 28 方向：反了改 -1.0f */
#define CS_GAO_NA   (-127.0f) /* 抓取高度：比精定位 -110 低 17mm，防止 42 电机顶死 */
#define CS_GAO_ZHUA (-38.0f) /* 放盘高度：再加深 4mm（累计 3cm+8mm） */

/* 原料改在 8cm 平台上抓取：只折算取物段的三个高度与像素当量，放回/暂存不受影响 */
#define JD_PT_GAO    80.0f   /* 原料放 8cm 平台：高度上移 80，像素当量乘 (218.5-80)/218.5 */
#define JD_PT_MM_TOP 218.5f  /* 42=0 时镜头到被抓目标面的距离 */
#define JD_PT_BI     ((JD_PT_MM_TOP - JD_PT_GAO) / JD_PT_MM_TOP) /* 平台距离比 0.634 */
#define JD_PT_KAN    (CS_GAO_KAN + JD_PT_GAO)  /* -30 平台精定位，与 -110 同一物距 */
#define JD_PT_NA     (CS_GAO_NA  + JD_PT_GAO)  /* 平台抓取，比精定位低 17mm */
#define CS_ZHUAN_MS 1500U    /* 底盘转到 180 的最短等待时间 */
#define CS_DU_SU_QD  110.0f  /* 上电 0->180 的斜坡速度 °/s（180° 约 1.64s） */
#define CS_DENG_MS   1500U   /* 等 28/底盘停稳的上限，超时也回状态 4，避免卡死 */
#define CS_HOLD_MS  1000U    /* 已对准时的打印周期 */
#define CS_XIANG_PX 6        /* 连续 3 帧 x/y 变化都不超过它 -> 认为稳定，可以夹 */

/* ===== NUM1/2/3 图标专用收紧参数：只对 cat=6~8 生效，取原料/取转盘/叠放三条路径不受影响 ===== */
#define JD_NUM_CU_WIN     10.0f   /* 高位粗定位：横向进 +-10px 就停转（原 12px 还在补） */
#define JD_NUM_CU_DU_PX   0.130f  /* 高位底盘增益 °/px（原 0.160） */
#define JD_NUM_CU_DU_MAX  6.0f    /* 高位单发限幅 °：6° 在 0.45s 内铺开约 13°/s，够连续 */
#define JD_NUM_CU_SU      45.0f   /* 粗定位底盘跟踪速度上限 °/s */
#define JD_NUM_CU_MM_MAX  15.0f   /* 粗定位单帧 28 限幅 mm（原 40）：一次不伸这么长，防堵转 */
#define JD_NUM_CU_MM_SI   6.0f    /* 粗定位 28 小步死区 mm：低于它不发命令，减少起停次数 */
#define JD_NUM_CU_FA      12U     /* 图标粗定位最多拍数（通用 8）：NUM3 伸得远，8 拍 120mm 不够 */
#define JD_BIAO_KAN_BI    0.908f  /* 图标精定位降 1cm 后物距 108.5->98.5mm，像素当量乘 0.908 */
#define JD_NUM_XI_WIN     6.0f    /* 低位横向进窗 px（8→6）：要放进一环，误差收紧到 +-6px */
#define JD_NUM_XI_Y_WIN   4.0f    /* 低位纵向进窗 px（原 12） */
#define JD_NUM_XI_CHU     6.0f    /* 低位出窗回差 px（原 +2 即 14） */
#define JD_NUM_XI_ZHEN    3U      /* 连续合格帧数（原 2） */
#define JD_NUM_XI_FA_MAX  24U     /* 低位最多看 24 帧（约 12s），超了按当前值记录，不死等 */
#define JD_NUM_BU_DU      0.7f    /* 底盘单步最小角：小于它舵机走不动，先攒着 */
#define JD_NUM_BU_DU_MAX  1.0f    /* 累计单次下发上限 ° */
#define JD_WU_ZHEN_MS     3000U   /* 该类目不再来包多久判丢视觉：按当前姿态收尾，防整段卡死 */

/* ===== 在线可调参数（USART1 调试口，115200 8N1） =====
   ?            打印当前参数
   d<int>       x 每像素 -> 底盘角度，单位 0.001°/px（默认 80 = 0.08）
   m<int>       y 每像素 -> 28 行程，单位 0.001mm/px（默认 350 = 0.35）
   s<int>       死区 px（默认 20 = 6.8mm）
   c<int>       粗调/精调切换阈值 px（默认 60）
   k<int>       夹爪张开角，单位 0.1°（默认 450 = 45.0°）
   b<int>       夹爪闭合角，单位 0.1°（默认 0 = 0.0°，闭合位就是零点）
   x,y          注入一帧视觉坐标（覆盖自动）   a  恢复自动 */
volatile float   cfg_du_px = CS_DU_PX;
volatile float   cfg_mm_px = CS_MM_PX;
volatile float   cfg_siqu  = CS_SIQU;
volatile float   cfg_siqu_x = CS_SIQU_X;

/* 高位与叠放的像素换算/死区：串口 g h t w 可改，默认值等于原宏 */
volatile float   cfg_gao_mm_px = CS_GAO_MM_PX;
volatile float   cfg_gao_du_px = CS_GAO_DU_PX;
volatile float   cfg_gao_siqu  = CS_GAO_SIQU;
volatile float   cfg_die_siqu  = JD_DIE_SIQU;
volatile int16_t cfg_cu_px = CS_CU_PX;

/* 串口注入视觉数据：发 "x,y\n" 覆盖，发 "a\n" 恢复自动 */
volatile uint8_t cs_zr_you = 0U;
volatile int16_t cs_zr_x   = 0;
volatile int16_t cs_zr_y   = 0;
volatile uint8_t cs_zr_xin = 0U;   /* 注入帧序号：同一帧只算一次 */

/* ===== 标定模式（暂不做内参精调，保持 0） =====
   1 = 只跑标定：底盘 +10°、28 +40mm，记录前后画面偏差，算出两个系数
   0 = 正常跟随 */
#define BD_MOSHI    0

/* ===== 42 高度标定开关 =====
   1 = 上电回零 -> 底盘 180 -> 42 下降整一圈(3200 脉冲) -> 停，
       串口每 400ms 打印 [bdh] y=.. h=..
   0 = 正常流程 */
#define H_BIAODING  0
#if BD_MOSHI
/* ===== 相机几何（针孔模型，高度自适应） =====
   mm_per_px = H / F_PX
   H  = CAM_H0_MM + 42当前位置      （42 往下走，H 变小）
   R  = cam_r0_mm + 28当前位置
   偏差: dmm = y * mm_per_px
         ddu = atan(x * mm_per_px / R)
   CAM_H0_MM / CAM_R0_MM 只需和标定时的取值一致，不需要绝对精确 */
#define CAM_H0_MM   300.0f    /* 42 在零点时，镜头到物体平面的高度 mm（待实测） */
#define CAM_R0_MM   120.0f    /* 28 在零点时，转轴到镜头中心的水平距离 mm（待实测） */
#define CAM_F_PX    500.0f    /* 焦距（像素），标定后自动覆盖 */

volatile float cam_f_px  = 0.0f;   /* 标定得到的焦距，>1 时优先生效 */
volatile float cam_r0_mm = 0.0f;   /* 标定得到的 R0，>1 时优先生效 */
volatile float bd_f_px   = 0.0f;   /* 标定输出：焦距 */
volatile float bd_r_mm   = 0.0f;   /* 标定输出：标定时的 R */

#define BD_DU_BU    10.0f     /* 底盘标定转动量 ° */
#define BD_MM_BU    40.0f     /* 28 标定伸出量 mm */
#define BD_DENG_MS  1800U     /* 每次动完等画面稳定的时间 */

volatile uint8_t bd_zhuangtai = 0U;   /* 0初始化 1等帧 2转盘 3测x 4测y 5完成 */
volatile int16_t bd_x0 = 0;           /* 底盘转动前的 x */
volatile int16_t bd_x1 = 0;           /* 底盘转动后的 x */
volatile int16_t bd_y0 = 0;           /* 28 伸出前的 y */
volatile int16_t bd_y1 = 0;           /* 28 伸出后的 y */
volatile float   bd_du_px = 0.0f;     /* 标定结果：每像素多少度（带符号） */
volatile float   bd_mm_px = 0.0f;     /* 标定结果：每像素多少毫米（带符号） */
volatile float   bd_28_mingling = 0.0f; /* 28 标定时下发的绝对目标 mm */
volatile float   bd_28_du = 0.0f;       /* 28 标定时读回的位置 mm */

static uint8_t  bd_cishu = 0U;
static uint32_t bd_t0 = 0U;
static uint32_t bd_ms = 0U;
#endif

static uint32_t s_zhen_ms = 0U;   /* 已处理过的帧时间戳 */
static uint8_t  s_you_shu = 0U;   /* 是否读到过第一帧 */
static uint32_t s_jing_t0 = 0U;   /* 进入当前高度的时刻 */
static uint8_t  s_cu      = 0U;   /* 本轮粗调(1)/精调(0) */
static int16_t  s_x_shang = 30000; /* 上一帧的 x */
static int16_t  s_y_shang = 30000; /* 上一帧的 y */
static uint8_t  s_wu_gan  = 0U;    /* 连续无反馈次数 */
static uint32_t s_zhua_t0 = 0U;    /* 夹爪动作起始时刻 */
static int16_t  s_zx       = 30000; /* 上一帧 x，用于比较连续性 */
static int16_t  s_zy       = 30000; /* 上一帧 y */
static uint8_t  s_xiang_tong = 0U; /* 连续相似帧数 */
static uint8_t  s_siqu_ok = 0U;    /* 低位死区滞回：进 12px 锁定，漂出 17px 才解锁 */
static uint8_t  s_mm_ok   = 0U;    /* 28 独立滞回：进 12px 停止修正，漂出 14px 才恢复 */
static uint8_t  s_gao_fa     = 0U; /* 高位已拍发数 */
static float    s_du_su      = 140.0f; /* 底盘斜坡速度，高/低位切换 */
static uint16_t s_zhua_lun = 0U;   /* 已完成抓取轮数 */
/* 抓取顺序：黄 5、绿 2、黑 0（视觉协议：黑0 蓝1 绿2 红3 浅蓝4 黄5） */
#define CS_MUBIAO_SHU   3U
/* 取物颜色顺序（视觉类别）：第一轮 黄绿黑，第二轮 黑绿黄；当前写死，将来由任务码段1/段3给 */
static const uint8_t cs_yanse_xu[CS_MUBIAO_SHU]  = { 5U, 2U, 0U };
static const uint8_t cs_yanse_xu2[CS_MUBIAO_SHU] = { 0U, 2U, 5U };
static const uint8_t *cs_yanse_dq = cs_yanse_xu;   /* 本轮生效的颜色顺序 */
static uint8_t  cs_yanse_i  = 0U;  /* 当前抓第几个目标 */
/* ===== 视觉对准去重/滞回缓存（jd_gen_sui 专用；阶段调度已移到 quanliucheng.c） ===== */
static uint8_t  jd_fa    = 0U;       /* 高位已拍发数 */
static uint32_t jd_zhen  = 0U;       /* 帧时间戳去重 */
static uint8_t  jd_mm_ok = 0U;       /* 28 独立滞回 */
static uint8_t  jd_xiang = 0U;       /* 连续相似帧计数 */
static int16_t  jd_zx    = 30000;
static int16_t  jd_zy    = 30000;
static uint8_t  jd_xi_fa = 0U;      /* 图标精定位已看帧数（防死等） */
static float    jd_ji_du = 0.0f;    /* 底盘不足单步的累计角，攒够再下发 */
static uint8_t  jd_cu_mm_gu = 0U;   /* 图标粗定位 28 故障锁存：堵转后本图标内不再发 28 */
static uint32_t jd_cu_t     = 0U;   /* 图标粗定位上一拍时刻，用于帧间隔匀化 */
static uint32_t jd_wu_zhen_t = 0U;  /* 该类目最后一个新包时刻，用于丢视觉兜底 */
static uint8_t  jd_jin_mo    = 0U;  /* 1=非图标类别也走图标收紧参数（第二轮识别下层物体用） */
static uint8_t  s_du_su_kua = 0U;  /* 1=长距离转动用巡航速度，0=用跟随速度 */

/* 底盘舵机斜坡：目标角 + 当前输出角 */
static float    s_du_mubiao  = 0.0f;
static float    s_du_xianzai = 0.0f;
static float    s_du_su_xian = 0.0f;   /* 斜坡实际速度（带符号）：只给长距离转动做加减速用 */
static float    s_du_fasong  = 0.0f;   /* 已写到舵机的角度：死区安全写用 */
static uint32_t s_du_ms      = 0U;
static uint8_t  s_du_youxiao = 0U;

static uint8_t in_parse_xy(const char *p, int *a, int *b)
{
  int     sign;
  int     v;
  uint8_t duo = 0U;

  while (*p == ' ') { p++; }
  sign = 1;
  if (*p == '-') { sign = -1; p++; }
  else if (*p == '+') { p++; }
  if ((*p < '0') || (*p > '9')) { return 0U; }
  v = 0;
  while ((*p >= '0') && (*p <= '9')) { v = (v * 10) + (*p - '0'); p++; }
  *a = v * sign;

  if (*p != ',') { return 0U; }
  p++;

  sign = 1;
  if (*p == '-') { sign = -1; p++; }
  else if (*p == '+') { p++; }
  if ((*p < '0') || (*p > '9')) { return 0U; }
  v = 0;
  while ((*p >= '0') && (*p <= '9')) { v = (v * 10) + (*p - '0'); p++; }
  *b = v * sign;
  duo = 1U;
  return duo;
}

static uint8_t in_parse_int(const char *p, int *v)
{
  int sign = 1;
  int n = 0;

  while (*p == ' ') { p++; }
  if (*p == '-') { sign = -1; p++; }
  else if (*p == '+') { p++; }
  if ((*p < '0') || (*p > '9')) { return 0U; }
  while ((*p >= '0') && (*p <= '9'))
  {
    n = (n * 10) + (*p - '0');
    p++;
    if (n > 100000) { return 0U; }
  }
  *v = n * sign;
  return 1U;
}

static void inject_poll(void)
{
  int     a = 0;
  int     b = 0;
  int     v = 0;
  static char    buf[24];
  static uint8_t n = 0U;
  uint8_t ch;

  while (UART1_GetByte(&ch))
  {
    if (ch == (uint8_t)'\r') { continue; }
    if (ch == (uint8_t)'\n')
    {
      buf[n] = 0;
      if (n > 0U)
      {
        if ((buf[0] == 'a') || (buf[0] == 'A'))
        {
          cs_zr_you = 0U;
          DBG_Printf("[in] auto\r\n");
        }
        else if (buf[0] == '?')
        {
          DBG_Printf("[cfg] d=%d m=%d sx=%d sy=%d c=%d g=%d h=%d t=%d w=%d k=%d b=%d u=%d z=%d\r\n",
                     (int)(cfg_du_px * 1000.0f + 0.5f),
                     (int)(cfg_mm_px * 1000.0f + 0.5f),
                     (int)cfg_siqu_x, (int)cfg_siqu,
                     (int)cfg_cu_px,
                     (int)(cfg_gao_mm_px * 1000.0f + 0.5f),
                     (int)(cfg_gao_du_px * 1000.0f + 0.5f),
                     (int)cfg_gao_siqu, (int)cfg_die_siqu,
                     (int)(jiazhua_du_kai() * 10.0f + 0.5f),
                     (int)(jiazhua_du_bi() * 10.0f + 0.5f),
                     (int)jiazhua_us_jizhun(),
                     (int)jiazhua_du_fangxiang());
        }
        else if (((buf[0] == 'd') || (buf[0] == 'D')) && in_parse_int(&buf[1], &v))
        {
          if ((v > 0) && (v <= 500))
          {
            cfg_du_px = (float)v / 1000.0f;
            DBG_Printf("[cfg] d=%d\r\n", v);
          }
        }
        else if (((buf[0] == 'm') || (buf[0] == 'M')) && in_parse_int(&buf[1], &v))
        {
          if ((v > 0) && (v <= 2000))
          {
            cfg_mm_px = (float)v / 1000.0f;
            DBG_Printf("[cfg] m=%d\r\n", v);
          }
        }
        else if (((buf[0] == 'x') || (buf[0] == 'X')) && in_parse_int(&buf[1], &v))
        {
          if ((v >= 1) && (v <= 200))
          {
            cfg_siqu_x = (float)v;
            DBG_Printf("[cfg] sx=%d\r\n", v);
          }
        }
        else if (((buf[0] == 's') || (buf[0] == 'S')) && in_parse_int(&buf[1], &v))
        {
          if ((v >= 0) && (v <= 200))
          {
            cfg_siqu = (float)v;
            DBG_Printf("[cfg] s=%d\r\n", v);
          }
        }
        else if (((buf[0] == 'c') || (buf[0] == 'C')) && in_parse_int(&buf[1], &v))
        {
          if ((v >= 0) && (v <= 500))
          {
            cfg_cu_px = (int16_t)v;
            DBG_Printf("[cfg] c=%d\r\n", v);
          }
        }
        else if (((buf[0] == 'g') || (buf[0] == 'G')) && in_parse_int(&buf[1], &v))
        {   /* 高位 像素->mm，单位 0.001：g580 = 0.580 mm/px */
          if ((v > 0) && (v <= 2000))
          {
            cfg_gao_mm_px = (float)v / 1000.0f;
            DBG_Printf("[cfg] g=%d\r\n", v);
          }
        }
        else if (((buf[0] == 'h') || (buf[0] == 'H')) && in_parse_int(&buf[1], &v))
        {   /* 高位 像素->度，单位 0.001：h160 = 0.160 °/px */
          if ((v > 0) && (v <= 500))
          {
            cfg_gao_du_px = (float)v / 1000.0f;
            DBG_Printf("[cfg] h=%d\r\n", v);
          }
        }
        else if (((buf[0] == 't') || (buf[0] == 'T')) && in_parse_int(&buf[1], &v))
        {   /* 高位对准死区 px：t12 */
          if ((v >= 1) && (v <= 200))
          {
            cfg_gao_siqu = (float)v;
            DBG_Printf("[cfg] t=%d\r\n", v);
          }
        }
        else if (((buf[0] == 'w') || (buf[0] == 'W')) && in_parse_int(&buf[1], &v))
        {   /* 第二轮叠放对准死区 px：w10 */
          if ((v >= 1) && (v <= 200))
          {
            cfg_die_siqu = (float)v;
            DBG_Printf("[cfg] w=%d\r\n", v);
          }
        }
        else if (((buf[0] == 'k') || (buf[0] == 'K')) && in_parse_int(&buf[1], &v))
        {
          /* 夹爪张开角，单位 0.1°：k450 = 45.0° */
          if ((v >= 0) && (v <= 2700))
          {
            jiazhua_she_kai((float)v / 10.0f);
            DBG_Printf("[cfg] k=%d\r\n", v);
          }
        }
        else if (((buf[0] == 'b') || (buf[0] == 'B')) && in_parse_int(&buf[1], &v))
        {
          /* 夹爪闭合角，单位 0.1°：b2250 = 225.0° */
          if ((v >= 0) && (v <= 2700))
          {
            jiazhua_she_bi((float)v / 10.0f);
            DBG_Printf("[cfg] b=%d\r\n", v);
          }
        }
        else if (((buf[0] == 'u') || (buf[0] == 'U')) && in_parse_int(&buf[1], &v))
        {
          /* 夹爪基准脉宽（0° 对应的 us，闭合位置）：u1300 */
          if ((v >= 500) && (v <= 2500))
          {
            jiazhua_she_jizhun((uint16_t)v);
            DBG_Printf("[cfg] u=%d\r\n", v);
          }
        }
        else if (((buf[0] == 'z') || (buf[0] == 'Z')) && in_parse_int(&buf[1], &v))
        {
          /* 夹爪方向：z1 = 角度大脉宽大，z0 = 反向 */
          if ((v == 0) || (v == 1))
          {
            jiazhua_she_fangxiang((int8_t)v);
            DBG_Printf("[cfg] z=%d\r\n", v);
          }
        }
        else if (in_parse_xy(buf, &a, &b))
        {
          cs_zr_x   = (int16_t)a;
          cs_zr_y   = (int16_t)b;
          cs_zr_xin++;
          cs_zr_you = 1U;
          DBG_Printf("[in] x=%d y=%d\r\n", a, b);
        }
      }
      n = 0U;
    }
    else if (n < 23U)
    {
      buf[n] = (char)ch;
      n++;
    }
  }
}

#if BD_MOSHI
static void biaoding_poll(void)
{
  int16_t  x = 0;
  int16_t  y = 0;
  uint32_t fms = 0U;
  uint32_t now = HAL_GetTick();
  float    hh = 0.0f;

  switch (bd_zhuangtai)
  {
    case 0U:   /* 首次：底盘 180、42 俯视、28 归零 */
      if (bd_cishu == 0U)
      {
        bd_cishu = 1U;
        ceshi_du = 180.0f;
        Servo_SetPulse(SERVO_1, (uint16_t)(500.0f + ceshi_du * 7.407f));
        ceshi_mm = 0.0f;
        (void)gan_mingling(GAN_ZHOU_28, 0.0f);
        (void)gan_mingling(GAN_ZHOU_42, CS_GAO_KAN);
        bd_t0 = now;
        break;
      }
      if ((now - bd_t0) < 2000U) { break; }
      if (Shijue_Qu_Frame(5U, &x, &y, &fms))
      {
        bd_x0 = x;
        bd_y0 = y;
        bd_ms = fms;
        ceshi_mm += BD_MM_BU;
        bd_28_mingling = ceshi_mm;
        (void)gan_mingling(GAN_ZHOU_28, ceshi_mm);
        bd_t0 = now;
        bd_zhuangtai = 1U;
      }
      break;

    case 1U:   /* 28 到位，等新帧测 y1 -> 算焦距 */
      if (((now - bd_t0) >= BD_DENG_MS) &&
          (gan_yd[GAN_ZHOU_28].mang == 0U) &&
          Shijue_Qu_Frame(5U, &x, &y, &fms) && (fms != bd_ms))
      {
        bd_ms = fms;
        bd_y1 = y;
        bd_28_du = gan_yd[GAN_ZHOU_28].xian_mm;
        hh = CAM_H0_MM + gan_yd[GAN_ZHOU_42].xian_mm;
        if (hh < 30.0f) { hh = 30.0f; }
        if (bd_y1 != bd_y0)
        {
          float dy = (float)((bd_y1 > bd_y0) ? (bd_y1 - bd_y0) : (bd_y0 - bd_y1));
          bd_f_px = dy * hh / BD_MM_BU;
          cam_f_px = bd_f_px;
        }
        ceshi_mm -= BD_MM_BU;
        (void)gan_mingling(GAN_ZHOU_28, ceshi_mm);
        bd_t0 = now;
        bd_zhuangtai = 2U;
      }
      break;

    case 2U:   /* 28 回位，等新帧记 x0，底盘 +10° */
      if (((now - bd_t0) >= BD_DENG_MS) &&
          Shijue_Qu_Frame(5U, &x, &y, &fms) && (fms != bd_ms))
      {
        bd_ms = fms;
        bd_x0 = x;
        ceshi_du += BD_DU_BU;
        Servo_SetPulse(SERVO_1, (uint16_t)(500.0f + ceshi_du * 7.407f));
        bd_t0 = now;
        bd_zhuangtai = 3U;
      }
      break;

    case 3U:   /* 底盘转完，等新帧测 x1 -> 算 R */
      if (((now - bd_t0) >= BD_DENG_MS) &&
          Shijue_Qu_Frame(5U, &x, &y, &fms) && (fms != bd_ms))
      {
        bd_ms = fms;
        bd_x1 = x;
        {
          float ff = (cam_f_px > 1.0f) ? cam_f_px : CAM_F_PX;
          float dx = (float)((bd_x1 > bd_x0) ? (bd_x1 - bd_x0) : (bd_x0 - bd_x1));
          float mpp;
          hh = CAM_H0_MM + gan_yd[GAN_ZHOU_42].xian_mm;
          if (hh < 30.0f) { hh = 30.0f; }
          mpp = hh / ff;
          if (dx > 0.5f)
          {
            /* 切向物理位移 = R * tan(10°) */
            bd_r_mm = dx * mpp / 0.176327f;
            if ((bd_r_mm - gan_yd[GAN_ZHOU_28].xian_mm) > 1.0f)
            {
              cam_r0_mm = bd_r_mm - gan_yd[GAN_ZHOU_28].xian_mm;
            }
          }
        }
        ceshi_du -= BD_DU_BU;
        Servo_SetPulse(SERVO_1, (uint16_t)(500.0f + ceshi_du * 7.407f));
        bd_zhuangtai = 4U;
      }
      break;

    default:   /* 完成 */
      break;
  }
}
#endif

#if (H_BIAODING == 1)
/* 标定序列：底盘 180 -> 42 一圈 -> 等 10s -> 28 一圈 -> 停 */
static void biaod_h_poll(void)
{
  static uint8_t  s_st = 0U;
  static uint32_t s_t0 = 0U;

  if (!(zdt.yuan_dian_youxiao && zdt42.yuan_dian_youxiao))
  {
    return;
  }

  switch (s_st)
  {
    case 0U:   /* 底盘回零（0 度） */
      ceshi_du = 0.0f;
      Servo_SetPulse(SERVO_1, (uint16_t)(500.0f + 0.0f * 7.407f));
      s_du_xianzai = 0.0f;
      s_du_mubiao  = 0.0f;
      s_du_ms      = HAL_GetTick();
      s_du_youxiao = 1U;
      s_t0 = HAL_GetTick();
      s_st = 1U;
      break;

    case 1U:   /* 底盘回零后等 5s，再逆时针转到 180 */
      if ((uint32_t)(HAL_GetTick() - s_t0) >= 5000U)
      {
        s_du_mubiao = CS_JIAODU0;
        s_t0 = HAL_GetTick();
        s_st = 2U;
        DBG_Printf("[bd] zhuan 180\r\n");
      }
      break;

    case 2U:   /* 底盘转到 180 到位（带 5s 超时兜底） */
      if ((s_du_xianzai >= CS_JIAODU0 - 0.5f) ||
          ((uint32_t)(HAL_GetTick() - s_t0) >= 5000U))
      {
        s_t0 = HAL_GetTick();
        s_st = 7U;
        DBG_Printf("[bd] dao 180, deng 5s\r\n");
      }
      break;

    case 7U:   /* 转完 180 后延迟 5s，再让 42 下降一圈 */
      if ((uint32_t)(HAL_GetTick() - s_t0) >= 5000U)
      {
        (void)gan_mingling(GAN_ZHOU_42, -zdt42.peizhi.mei_quan_mm);   /* 42 零点在最高点，下降为负 */
        DBG_Printf("[bd] 42 yi quan %d (0.1mm)\r\n",
                   (int)(zdt42.peizhi.mei_quan_mm * 10.0f));
        s_st = 3U;
      }
      break;

    case 3U:   /* 42 到位后停住不动 */
      if (gan_yd[GAN_ZHOU_42].mang == 0U)
      {
        s_st = 6U;
        DBG_Printf("[bd] wancheng, qing celiang\r\n");
      }
      break;

    default:
      break;
  }
}
#endif

/* ===== 调试观测：每 2s 回传一次回零/夹爪/视觉/底盘状态 =====
   42/28：rdy=原点是否建立 mang=是否运动中 f=0x3B 回零标志(00成功/04进行中/08失败) p=位置 */
static void ceshi_dbg_poll(void)
{
  static uint32_t s_ms = 0U;
  uint32_t now = HAL_GetTick();
  uint8_t  f28 = 0xFFU;
  uint8_t  f42 = 0xFFU;
  float    p28 = 0.0f;
  float    p42 = 0.0f;
  uint32_t vok = 0U;
  uint32_t vbad = 0U;
  float    jiao;
  float    mubiao;
  const char *zhuang;

  if ((uint32_t)(now - s_ms) < 2000U) { return; }
  s_ms = now;

  (void)zdt_du_huiling_flag(&zdt, &f28);
  (void)zdt_du_huiling_flag(&zdt42, &f42);
  (void)zdt_du_mm(&zdt, &p28);
  (void)zdt_du_mm(&zdt42, &p42);
  VisionLink_GetStats(&vok, &vbad);

  jiao   = jiazhua_du_dangqian();
  mubiao = jiazhua_du_mubiao();
  if (fabsf(jiao - jiazhua_du_kai()) < 1.0f)      { zhuang = "KAI"; }
  else if (fabsf(jiao - jiazhua_du_bi()) < 1.0f)  { zhuang = "BI"; }
  else                                            { zhuang = "DONG"; }

  DBG_Printf("[dbg] st=%u d=%d/%d cs=%d dyx=%u\r\n",
             (unsigned)ceshi_zhuangtai,
             (int)(s_du_xianzai * 10.0f), (int)(s_du_mubiao * 10.0f),
             (int)(ceshi_du * 10.0f), (unsigned)s_du_youxiao);
  DBG_Printf("[dbg] z28 rdy=%u mang=%u f=%02X p=%d | z42 rdy=%u mang=%u f=%02X p=%d\r\n",
             (unsigned)zdt.yuan_dian_youxiao, (unsigned)gan_yd[GAN_ZHOU_28].mang,
             (unsigned)f28, (int)(p28 * 10.0f),
             (unsigned)zdt42.yuan_dian_youxiao, (unsigned)gan_yd[GAN_ZHOU_42].mang,
             (unsigned)f42, (int)(p42 * 10.0f));
  DBG_Printf("[dbg] zhua a=%d t=%d us=%u mang=%u %s\r\n",
             (int)(jiao * 10.0f), (int)(mubiao * 10.0f),
             (unsigned)jiazhua_us_dangqian(), (unsigned)jiazhua_mang(), zhuang);
  DBG_Printf("[dbg] vis ok=%lu bad=%lu rx=%lu c=%u x=%d y=%d\r\n",
             (unsigned long)vok, (unsigned long)vbad, (unsigned long)sj_rx_shu,
             (unsigned)sj_rx_cat, (int)sj_rx_x, (int)sj_rx_y);
}

/* 高位粗定位完成后的观察延时：2 秒内每秒打印一次坐标，时间到返回 1 允许下降 */
static uint8_t gao_deng_poll(int16_t x, int16_t y)
{
    static uint32_t t0 = 0U;
    static uint32_t tp = 0U;

    if (t0 == 0U)
    {
        t0 = HAL_GetTick();
        tp = t0;
        DBG_Printf("[sj] cu dao wei, deng 2s zai xiajiang\r\n");
        return 0U;
    }
    if ((HAL_GetTick() - t0) < 2000U)
    {
        if ((HAL_GetTick() - tp) >= 500U)
        {
            tp = HAL_GetTick();
            DBG_Printf("[sj] deng %lu ms x=%d y=%d\r\n",
                       (unsigned long)(HAL_GetTick() - t0), (int)x, (int)y);
        }
        return 0U;
    }
    t0 = 0U;
    tp = 0U;
    DBG_Printf("[sj] deng dao, xiajiang 11cm\r\n");
    return 1U;
}

/* ===== 通用视觉对准一步（识别/抓回/叠放复用） =====
   cat     视觉类别（0~5 颜色，6~8 图标 NUM）
   gao     1=高位（42=0，一拍定位），0=低位（42=-110，精调）
   siqu_px 对准死区 px（识别/抓回用 cfg_gao_siqu，叠放死区由调用方传入）
   返回 1=已对准（高位进死区/拍满；低位进死区+连续3帧稳定），0=还需继续 */
uint8_t jd_gen_sui(uint8_t cat, uint8_t gao, float siqu_px)
{
  int16_t  x = 0, y = 0;
  uint32_t fms = 0U;
  float ddu, dmm, du_max, mm_max;
  float xi_x, xi_y, xi_chu;
  uint8_t shi_num;
  uint8_t zhen_shu = 2U;

  shi_num = (uint8_t)(((cat >= 6U) || (jd_jin_mo != 0U)) ? 1U : 0U);  /* 6~8=图标；或调用方强制收紧 */

  if (!Shijue_Qu_Frame(cat, &x, &y, &fms))
  {
    /* 视觉丢包保护：该类目长时间没有新包时按当前姿态收尾，避免整个识别段无限等待 */
    if ((HAL_GetTick() - jd_wu_zhen_t) >= JD_WU_ZHEN_MS)
    {
      DBG_Printf("[jd] wu zhen cat=%u chao shi\r\n", (unsigned)cat);
      jd_wu_zhen_t = HAL_GetTick();
      return 1U;
    }
    return 0U;
  }
  jd_wu_zhen_t = HAL_GetTick();   /* 收到新包，重新计时 */
  sj_kan_cat = cat; sj_kan_x = x; sj_kan_y = y; sj_kan_you = 1U;

  if (fms == jd_zhen) { return 0U; }   /* 同一帧 */
  jd_zhen = fms;

  if (gao != 0U)
  {
    if ((fabsf((float)x) <= siqu_px) && (fabsf((float)y) <= siqu_px))
    {
      if (shi_num != 0U) { s_du_su_kua = 0U; }   /* 恢复随高度自动速度 */
      return 1U;
    }
    if (jd_fa >= ((shi_num != 0U) ? JD_NUM_CU_FA : CS_GAO_FA))   /* 拍满：图标 12 拍，其余 8 拍 */
    {
      if (shi_num != 0U) { s_du_su_kua = 0U; }
      return 1U;
    }
    if (shi_num != 0U)
    {
      uint32_t now = HAL_GetTick();
      float    dt;
      /* 图标粗定位：底盘独立收敛，不再被 28 忙阻塞（根因：28 慢时底盘被 mang 卡住） */
      if (jixiebi_dao_wei() == 0U) { return 0U; }   /* 底盘上一步没走完才跳过，不越叠越多 */
      if (gan_yd[GAN_ZHOU_28].guzhang != 0U) { jd_cu_mm_gu = 1U; }   /* 28 堵转/故障：本图标内锁存，不再重发 */
      jd_fa++;
      ddu = (float)x * JD_NUM_CU_DU_PX * CS_DU_FX;
      if (fabsf((float)x) <= JD_NUM_CU_WIN) { ddu = 0.0f; }   /* 横向进窗就停转 */
      /* 底盘速度按实测帧间隔匀化：一步在下一帧前匀速走完，不憋步、不甩 */
      dt = (jd_cu_t == 0U) ? 0.5f : (float)(now - jd_cu_t) / 1000.0f;
      jd_cu_t = now;
      if (dt < 0.05f) { dt = 0.05f; }
      if (dt > 1.0f)  { dt = 1.0f;  }
      /* 一步正好铺满帧间隔：位移时间≈0.85T，两帧之间不再静止 */
      s_du_su = fabsf(ddu) / (dt * 0.85f);
      if (s_du_su < 22.0f) { s_du_su = 22.0f; }   /* 低于 22°/s 舵机 0.7° 死区会一跳一跳 */
      if (s_du_su > JD_NUM_CU_SU) { s_du_su = JD_NUM_CU_SU; }
      s_du_su_kua = 2U;
      dmm = (float)y * cfg_gao_mm_px * CS_MM_FX * 0.85f;
      if (jd_cu_mm_gu != 0U) { dmm = 0.0f; }                  /* 28 已故障：本图标内不再伸缩 */
      else if (fabsf(dmm) < JD_NUM_CU_MM_SI) { dmm = 0.0f; }  /* 小步死区：不反复起步-停 */
      else
      {
        /* 28 速度按本次修正量摊到整个帧间隔：RPM = 0.504 × mm/s，RPM = 0.504×|dmm|/(0.85×dt) */
        float rpm;
        if (dmm >  JD_NUM_CU_MM_MAX) { dmm =  JD_NUM_CU_MM_MAX; }
        if (dmm < -JD_NUM_CU_MM_MAX) { dmm = -JD_NUM_CU_MM_MAX; }
        rpm = fabsf(dmm) * 0.504f / (0.85f * dt);
        if (rpm <  8.0f) { rpm =  8.0f; }
        if (rpm > 50.0f) { rpm = 50.0f; }
        gan_she_sudu(GAN_ZHOU_28, (uint16_t)(rpm + 0.5f));
      }
      du_max = JD_NUM_CU_DU_MAX; mm_max = JD_NUM_CU_MM_MAX;
      DBG_Printf("[jd] cu x=%d y=%d du=%d mm=%d gu=%u dt=%u\r\n",
                 (int)x, (int)y, (int)(ddu * 10.0f), (int)(dmm * 10.0f),
                 (unsigned)jd_cu_mm_gu, (unsigned)(uint32_t)(dt * 1000.0f));
    }
    else
    {
      jd_fa++;
      ddu = (float)x * cfg_gao_du_px * CS_DU_FX;
      dmm = (float)y * cfg_gao_mm_px * CS_MM_FX * 0.85f;
      du_max = CS_GAO_DU_MAX; mm_max = CS_GAO_MM_MAX;
    }
  }
  else
  {
    if (shi_num != 0U)
    {
      jd_xi_fa++;
      if (jd_xi_fa > JD_NUM_XI_FA_MAX)   /* 到上限按当前值记录，不死等 */
      {
        DBG_Printf("[jd] num jing chao shi x=%d y=%d\r\n", (int)x, (int)y);
        return 1U;
      }
    }
    xi_x   = (shi_num != 0U) ? JD_NUM_XI_WIN   : cfg_siqu_x;
    xi_y   = (shi_num != 0U) ? JD_NUM_XI_Y_WIN : cfg_siqu;
    xi_chu = (shi_num != 0U) ? JD_NUM_XI_CHU   : (cfg_siqu + 2.0f);
    zhen_shu = (shi_num != 0U) ? JD_NUM_XI_ZHEN : 2U;

    /* 28 独立滞回 */
    if (jd_mm_ok == 0U)
    {
      if (fabsf((float)y) <= xi_y) { jd_mm_ok = 1U; }
    }
    else if (fabsf((float)y) > xi_chu) { jd_mm_ok = 0U; }

    if ((fabsf((float)x) <= xi_x) && (jd_mm_ok != 0U))
    {
      if (shi_num != 0U)
      {
        /* 图标精定位：底盘斜坡走完、28 不忙，这一帧才算数 */
        if ((jixiebi_dao_wei() == 0U) || (gan_yd[GAN_ZHOU_28].mang != 0U)) { return 0U; }
      }
      if ((fabsf((float)(x - jd_zx)) <= (float)CS_XIANG_PX) &&
          (fabsf((float)(y - jd_zy)) <= (float)CS_XIANG_PX))
      {
        if (jd_xiang < zhen_shu) { jd_xiang++; }
      }
      else { jd_xiang = 1U; }
      jd_zx = x; jd_zy = y;
      if (jd_xiang >= zhen_shu) { return 1U; }
      return 0U;
    }
    jd_xiang = 0U;
    {
      /* 图标精定位高度已降到 -120，物距变近，当量同步折算；其它类别仍用原当量 */
      float kan_bi = (shi_num != 0U) ? JD_BIAO_KAN_BI : 1.0f;
      ddu = (float)x * cfg_du_px * kan_bi * CS_DU_FX * 0.6f;
      dmm = (float)y * cfg_mm_px * kan_bi * CS_MM_FX * 0.4f;
    }
    du_max = CS_DU_XI; mm_max = CS_MM_XI;
    if (fabsf((float)x) <= xi_x) { ddu = 0.0f; }
    if (jd_mm_ok != 0U) { dmm = 0.0f; }
  }

  if (ddu >  du_max) { ddu =  du_max; }
  if (ddu < -du_max) { ddu = -du_max; }
  if ((shi_num != 0U) && (gao == 0U))
  {
    /* 图标精定位：单步小于舵机分辨极限走不动，先攒着，攒够 0.7 度再下发一次 */
    if (ddu == 0.0f) { jd_ji_du = 0.0f; }
    else
    {
      if ((jd_ji_du * ddu) < 0.0f) { jd_ji_du = 0.0f; }   /* 换向重新起算 */
      jd_ji_du += ddu;
      if (fabsf(jd_ji_du) >= JD_NUM_BU_DU)
      {
        if (jd_ji_du >  JD_NUM_BU_DU_MAX) { jd_ji_du =  JD_NUM_BU_DU_MAX; }
        if (jd_ji_du < -JD_NUM_BU_DU_MAX) { jd_ji_du = -JD_NUM_BU_DU_MAX; }
        ddu = jd_ji_du;
        jd_ji_du = 0.0f;
      }
      else { ddu = 0.0f; }
    }
  }
  else if ((fabsf((float)x) > siqu_px) && (fabsf(ddu) < CS_DU_ZX))
  {
    ddu = (ddu >= 0.0f) ? CS_DU_ZX : -CS_DU_ZX;
  }
  if (dmm >  mm_max) { dmm =  mm_max; }
  if (dmm < -mm_max) { dmm = -mm_max; }

  ceshi_du += ddu;
  if (ceshi_du < 0.0f)   { ceshi_du = 0.0f; }
  if (ceshi_du > 270.0f) { ceshi_du = 270.0f; }
  s_du_mubiao = ceshi_du;

  if ((fabsf(dmm) > 0.0f) && (gan_yd[GAN_ZHOU_28].mang == 0U))
  {
    float mm_xin = ceshi_mm + dmm;
    if (mm_xin < 0.0f)   { mm_xin = 0.0f; }
    if (mm_xin > 240.0f) { mm_xin = 240.0f; }
    if (gan_mingling(GAN_ZHOU_28, mm_xin)) { ceshi_mm = mm_xin; }   /* 下发成功才提交，拒绝不脱节 */
  }
  return 0U;
}
/* ===== 底盘薄接口：quanliucheng.c 用，避免跨文件直接碰 s_du_* ===== */
void jixiebi_zhuan(float du, uint8_t kua)
{
  ceshi_du     = du;
  s_du_mubiao  = du;
  s_du_su_kua  = (kua != 0U) ? 1U : 0U;
  s_du_su      = CS_DU_SU_ZHUAN;
  s_du_youxiao = 1U;
  s_du_ms      = HAL_GetTick();
}

void jixiebi_su_kua(uint8_t kua)
{
  s_du_su_kua = (kua != 0U) ? 1U : 0U;
}


uint8_t jixiebi_dao_wei(void)
{
  return (uint8_t)((fabsf(s_du_xianzai - s_du_mubiao) < 0.2f) ? 1U : 0U);
}

/* 按轮切换取物颜色顺序：1=第一轮 黄绿黑，2=第二轮 黑绿黄 */
void jixiebi_she_yanse(uint8_t lun)
{
  cs_yanse_dq = (lun == 2U) ? cs_yanse_xu2 : cs_yanse_xu;
}

/* 强制收紧：第二轮识别下层物体颜色时，也用图标的慢速/小步参数 */
void jd_she_jin_mo(uint8_t on)
{
  jd_jin_mo = (on != 0U) ? 1U : 0U;
}

/* 每次重新对准前清缓存：帧去重、高位拍数、28 滞回、连续帧计数 */
void jd_gen_sui_chongzhi(void)
{
  jd_fa    = 0U;
  jd_zhen  = 0U;
  jd_mm_ok = 0U;
  jd_xiang = 0U;
  jd_xi_fa = 0U;
  jd_ji_du = 0.0f;
  jd_cu_mm_gu = 0U;
  jd_cu_t     = 0U;
  jd_wu_zhen_t = HAL_GetTick();
  jd_zx    = 30000;
  jd_zy    = 30000;
}
static void ceshi_shijue_poll(void)
{
#if (H_BIAODING == 1)
  return;   /* 42 高度标定模式：由 biaod_h_poll 接管 */
#endif
#if BD_MOSHI
  if (bd_zhuangtai < 4U)
  {
    biaoding_poll();
    return;
  }
#endif
  int16_t  x = 0;
  int16_t  y = 0;
  uint32_t fms = 0U;
  float ddu;
  float dmm;
  /* 高位只求进画面中心，死区放宽到 60px；低位保持 7px 求准 */
  float siqu_x = (fabsf(ceshi_42) < 1.0f) ? cfg_gao_siqu : cfg_siqu_x;
  float siqu_y = (fabsf(ceshi_42) < 1.0f) ? cfg_gao_siqu : cfg_siqu;
  /* 高位慢、低位稍快：高位的小误差下降到低处会被放大 */
  if (s_du_su_kua == 0U)
  {
    s_du_su = (fabsf(ceshi_42) < 1.0f) ? CS_DU_SU_GAO : CS_DU_SU_DI;
  }
  static uint32_t s_t0 = 0U;
  static uint32_t s_zhao_t0 = 0U;  /* 取物等颜色起始时刻，超时伸 28 找 */
  static uint8_t  s_zhao_n  = 0U;  /* 本件已补伸 28 次数 */

  /* ===== 全流程：先让 quanliucheng 处理它的状态（20+/90+）；不是就继续往下 ===== */
  if (quanliucheng_poll() != 0U) { return; }

  switch (ceshi_zhuangtai)
  {
    case 2U:   /* 等画面出现黄色 -> 42 到俯视高度 */
      {
        static uint32_t s_tw = 0U;
        uint32_t now = HAL_GetTick();
        if ((now - s_tw) >= 2000U)
        {
          s_tw = now;
          DBG_Printf("[sj] wait cat%u rx=%lu cat=%u x=%d y=%d\r\n",
                     (unsigned)cs_yanse_dq[cs_yanse_i],
                     (unsigned long)sj_rx_shu, (unsigned)sj_rx_cat,
                     (int)sj_rx_x, (int)sj_rx_y);
        }
      }
      {
        uint8_t got;
        if (cs_zr_you)
        {
          x = cs_zr_x;
          y = cs_zr_y;
          got = 1U;
        }
        else
        {
          got = Shijue_Qu(cs_yanse_dq[cs_yanse_i], &x, &y);
        }
      if (got)
      {
        sj_kan_cat = cs_yanse_dq[cs_yanse_i];
        sj_kan_x   = x;
        sj_kan_y   = y;
        sj_kan_you = 1U;
        /* 先不降 42：在最高点做第一次粗跟随，靠拢后再下降 11cm 精定位 */
        ceshi_42   = 0.0f;
        s_gao_fa  = 0U;
        s_mm_ok   = 0U;
        gan_she_sudu(GAN_ZHOU_28, CS_28_SU_GAO);   /* 高位 28 慢走 */
        s_du_su = CS_DU_SU_GAO;
        s_zhen_ms = 0U;
        s_you_shu = 0U;
        s_jing_t0 = HAL_GetTick();
        DBG_Printf("[sj] gao wei cu gen sui\r\n");
        ceshi_zhuangtai = 4U;
      }
      else if ((HAL_GetTick() - s_zhao_t0) >= 4000U)
      {
        /* 8cm 平台原料可能不在视野：超时让 28 主动伸 4cm 去找 */
        if (s_zhao_n < 1U)
        {
          float mm = ceshi_mm + 40.0f;
          if (mm > 240.0f) { mm = 240.0f; }
          (void)gan_mingling(GAN_ZHOU_28, mm);
          ceshi_mm = mm;
          s_zhao_n = 1U;
          DBG_Printf("[sj] zhao bu dao shen 4cm mm=%d\r\n", (int)ceshi_mm);
        }
        s_zhao_t0 = HAL_GetTick();
      }
      }
      break;

    case 3U:   /* 等 42 降到精定位高度 -130 */
      if ((gan_yd[GAN_ZHOU_42].mang == 0U) && ((HAL_GetTick() - s_t0) >= 300U))
      {
        s_zhen_ms = 0U;
        s_you_shu = 0U;
        s_jing_t0 = HAL_GetTick();
        ceshi_zhuangtai = 4U;
      }
      break;

    case 4U:   /* 有新帧才处理，旧帧一律不动 */
      {
        uint8_t got;
        if (cs_zr_you)
        {
          x = cs_zr_x;
          y = cs_zr_y;
          fms = cs_zr_xin;      /* 注入帧序号：同一条数据只算一次 */
          got = 1U;
        }
        else
        {
          got = Shijue_Qu_Frame(cs_yanse_dq[cs_yanse_i], &x, &y, &fms);
        }
      if (!got)
      {
        sj_kan_you = 0U;
        break;                 /* 视觉断流：保持不动，等下一帧 */
      }
      sj_kan_cat = cs_yanse_dq[cs_yanse_i];
      sj_kan_x   = x;
      sj_kan_y   = y;
      sj_kan_you = 1U;

      if (fms == s_zhen_ms)
      {
        break;                   /* 还是同一帧 */
      }
      }
      s_zhen_ms = fms;

      if (s_you_shu == 0U)
      {
        s_you_shu = 1U;
        s_jing_t0 = HAL_GetTick();
      }

      {
        static uint32_t s_tp = 0U;
        uint32_t now = HAL_GetTick();
        if ((now - s_tp) >= 400U)
        {
          s_tp = now;
          DBG_Printf("[sj] lun=%d x=%d y=%d du=%d mm=%d a42=%d cu=%d\r\n",
                     (int)ceshi_lun, (int)x, (int)y,
                     (int)ceshi_du, (int)ceshi_mm, (int)ceshi_42,
                     (int)s_cu);
        }
      }

      /* 高位拍满 CS_GAO_FA 次还没进死区：不再追，直接下降，误差交给低处精调 */
      if ((fabsf(ceshi_42) < 1.0f) && (s_gao_fa >= CS_GAO_FA))
      {
        if ((gan_yd[GAN_ZHOU_28].mang == 0U) &&
            (fabsf(s_du_xianzai - s_du_mubiao) < 0.2f))
        {
          if (!gao_deng_poll(x, y)) { break; }
          ceshi_42 = JD_PT_KAN;
          gan_she_sudu(GAN_ZHOU_28, CS_28_SU_DI);  /* 低位恢复 28 速度 */
          (void)gan_mingling(GAN_ZHOU_42, JD_PT_KAN);
          s_t0 = HAL_GetTick();
          DBG_Printf("[sj] gao wei fa wan, xiajiang 11cm\r\n");
          ceshi_zhuangtai = 3U;
        }
        break;
      }

      /* 死区滞回：低位进 12px 锁定、漂出 17px 才解锁，视觉噪声在边界反复触发；高位仍严格 12px */
      if (fabsf(ceshi_42) >= 1.0f)
      {
        if (s_siqu_ok == 0U)
        {
          if ((fabsf((float)x) <= siqu_x) && (fabsf((float)y) <= siqu_y)) { s_siqu_ok = 1U; }
        }
        else if ((fabsf((float)x) > (siqu_x + 5.0f)) || (fabsf((float)y) > (siqu_y + 5.0f)))
        {
          s_siqu_ok = 0U;
        }
      }
      if ((fabsf(ceshi_42) < 1.0f)
          ? ((fabsf((float)x) <= siqu_x) && (fabsf((float)y) <= siqu_y))
          : (s_siqu_ok != 0U))
      {
        /* 第一段：42 还在最高点，已进死区 -> 粗定位完成，下降 11cm 再精定位 */
        if (fabsf(ceshi_42) < 1.0f)
        {
          if ((gan_yd[GAN_ZHOU_28].mang == 0U) &&
              (fabsf(s_du_xianzai - s_du_mubiao) < 0.2f))
          {
            if (!gao_deng_poll(x, y)) { break; }
            ceshi_42 = JD_PT_KAN;
            s_siqu_ok = 0U;      /* 进入低位，滞回重新开始 */
            s_mm_ok   = 0U;
            gan_she_sudu(GAN_ZHOU_28, CS_28_SU_DI);  /* 低位恢复 28 速度 */
            (void)gan_mingling(GAN_ZHOU_42, JD_PT_KAN);
            s_t0 = HAL_GetTick();
            DBG_Printf("[sj] cu dao wei, xiajiang 11cm\r\n");
            ceshi_zhuangtai = 3U;
          }
          break;
        }

        /* 已经降到抓取高度、两轴都停稳、又对得够准 -> 开始抓 */
        if ((fabsf(ceshi_42 - JD_PT_KAN) < 1.0f) &&
            (gan_yd[GAN_ZHOU_28].mang == 0U) &&
            (gan_yd[GAN_ZHOU_42].mang == 0U) &&
            (fabsf(s_du_xianzai - s_du_mubiao) < 0.2f))
        {
          /* 连续 3 帧 x/y 几乎不变就认为物体稳定，直接闭合 */
          if ((fabsf((float)(x - s_zx)) <= (float)CS_XIANG_PX) &&
              (fabsf((float)(y - s_zy)) <= (float)CS_XIANG_PX))
          {
            if (s_xiang_tong < 2U) { s_xiang_tong++; }
          }
          else
          {
            s_xiang_tong = 1U;
          }
          s_zx = x;
          s_zy = y;

          if ((s_xiang_tong >= 2U) &&
              (fabsf((float)x) <= siqu_x) &&
              (fabsf((float)y) <= siqu_y))
          {
            /* 先再降 1cm 到抓取高度，降的过程中不再修正，到位后闭合 */
            (void)gan_mingling(GAN_ZHOU_42, JD_PT_NA);
            ceshi_42  = JD_PT_NA;
            s_zhua_t0 = HAL_GetTick();
            DBG_Printf("[zhua] lun=%d xiajiang 1.7cm\r\n", (int)s_zhua_lun);
            ceshi_zhuangtai = 24U;
            break;
          }
        }
        static uint32_t s_th = 0U;
        if ((HAL_GetTick() - s_th) >= CS_HOLD_MS)
        {
          s_th = HAL_GetTick();
          DBG_Printf("[sj] lock x=%d y=%d a42=%d\r\n",
                     (int)x, (int)y, (int)ceshi_42);
        }
        break;
      }
      else
      {
        s_xiang_tong = 0U;             /* 偏出死区，重新计数 */
      }

      /* 保护：已经下发角度，但画面 x/y 连续多轮几乎不动，
         说明底盘没响应或者视觉卡死。此时再按误差推就是开环，会一路跑到 0°。 */
      if (s_wu_gan >= 5U)
      {
        if ((fabsf((float)(x - s_x_shang)) > 6.0f) ||
            (fabsf((float)(y - s_y_shang)) > 6.0f))
        {
          s_wu_gan = 0U;              /* 目标动了，恢复跟随 */
        }
        else
        {
          static uint32_t s_tw = 0U;
          if ((HAL_GetTick() - s_tw) >= 1000U)
          {
            s_tw = HAL_GetTick();
            DBG_Printf("[sj] wu fan kui x=%d y=%d\r\n", (int)x, (int)y);
          }
          break;
        }
      }

      {
        float   du_max;
        float   mm_max;

        if (fabsf(ceshi_42) < 1.0f)
        {
          /* 高位一拍定位：直接按几何系数算到位，最多 CS_GAO_FA 发 */
          s_cu    = 1U;
          s_gao_fa++;
          du_max  = CS_GAO_DU_MAX;
          mm_max  = CS_GAO_MM_MAX;
          ddu = (float)x * cfg_gao_du_px * JD_PT_BI * CS_DU_FX;
          dmm = (float)y * cfg_gao_mm_px * JD_PT_BI * CS_MM_FX * 0.85f;  /* 留 15% 余量，吸收系数偏差，抑制走过头 */
        }
        else
        {
          /* 低位：x/y 并行修正。底盘阻尼 0.6，28 阻尼 0.4（28 单独降，抑制边界来回） */
          s_cu   = 0U;
          du_max = CS_DU_XI;
          mm_max = CS_MM_XI;
          ddu = (float)x * cfg_du_px * CS_DU_FX * 0.6f;
          dmm = (float)y * cfg_mm_px * CS_MM_FX * 0.4f;
          /* 28 独立滞回，与底盘 x 无关：进 12px 就停，漂出 14px 才恢复。
             否则 x 卡在窗口外时，y 在边界抖动会让 28 每帧都换向 */
          if (s_mm_ok == 0U)
          {
            if (fabsf((float)y) <= siqu_y) { s_mm_ok = 1U; }
          }
          else if (fabsf((float)y) > (siqu_y + 2.0f))
          {
            s_mm_ok = 0U;
          }
          /* 本轴已进死区就不再修正，避免达标轴陪着另一轴反复微动 */
          if (fabsf((float)x) <= siqu_x) { ddu = 0.0f; }
          if (s_mm_ok != 0U) { dmm = 0.0f; }
        }
        if (ddu >  du_max) { ddu =  du_max; }
        if (ddu < -du_max) { ddu = -du_max; }
        /* 舵机自身有死区（约 5us≈0.7°），算出来的角度太小时它根本不动，
           x 就会永远卡在几十像素。只要还超出死区，最少给 CS_DU_ZX。 */
        if ((fabsf((float)x) > siqu_x) && (fabsf(ddu) < CS_DU_ZX))
        {
          ddu = (ddu >= 0.0f) ? CS_DU_ZX : -CS_DU_ZX;
        }
        if (dmm >  mm_max) { dmm =  mm_max; }
        if (dmm < -mm_max) { dmm = -mm_max; }
      }
      ceshi_ddu = ddu;
      ceshi_dmm = dmm;

      /* 底盘：0°=500us，7.407us/°；限 0~270° 保护主板。
         这里只更新目标角，实际输出由 dipan_poll() 按 CS_DU_SU 斜坡跟上，
         避免一帧就“甩”到目标。 */
      ceshi_du += ddu;
      if (ceshi_du < 0.0f)   { ceshi_du = 0.0f; }
      if (ceshi_du > 270.0f) { ceshi_du = 270.0f; }
      s_du_mubiao = ceshi_du;

      /* 28：只能正向伸出，限 0~240mm。
         上一段行程没走完就下发新目标，步进会重规划加减速而冲过；
         所以必须等 mang==0 才累加并下发，否则累加却未执行会让目标翻倍。 */
      if ((fabsf(dmm) > 0.0f) && (gan_yd[GAN_ZHOU_28].mang == 0U))
      {
        ceshi_mm += dmm;
        if (ceshi_mm < 0.0f)   { ceshi_mm = 0.0f; }
        if (ceshi_mm > 240.0f) { ceshi_mm = 240.0f; }
        (void)gan_mingling(GAN_ZHOU_28, ceshi_mm);
      }
      else if ((fabsf(dmm) > 0.0f) && (s_gao_fa > 0U))
      {
        s_gao_fa--;   /* 28 还在动：这一帧没真正下发，不消耗粗识别帧数预算 */
      }

      /* 这一轮下达的修正，有没有让画面动起来 */
      if ((fabsf((float)(x - s_x_shang)) <= 3.0f) &&
          (fabsf((float)(y - s_y_shang)) <= 3.0f))
      {
        if (s_wu_gan < 200U) { s_wu_gan++; }
      }
      else
      {
        s_wu_gan = 0U;
      }
      s_x_shang = x;
      s_y_shang = y;

      ceshi_lun++;
      s_t0 = HAL_GetTick();
      ceshi_zhuangtai = 5U;
      break;

    case 5U:   /* 等底盘和 28 都停稳，再回 4 等下一帧 */
      if ((gan_yd[GAN_ZHOU_28].mang == 0U) &&
          (fabsf(s_du_xianzai - s_du_mubiao) < 0.2f) &&
          ((HAL_GetTick() - s_t0) >= 200U))
      {
        ceshi_zhuangtai = 4U;
      }
      else if ((HAL_GetTick() - s_t0) >= CS_DENG_MS)
      {
        /* 28 一直没到位：不能无限等，否则底盘也跟着停死 */
        DBG_Printf("[sj] deng 28 chao shi x=%d y=%d\r\n", (int)cs_zr_x, (int)cs_zr_y);
        ceshi_zhuangtai = 4U;
      }
      break;

    case 24U:  /* 42 降到抓取高度后闭合夹爪 */
      if ((gan_yd[GAN_ZHOU_42].mang == 0U) && ((HAL_GetTick() - s_zhua_t0) >= 80U))
      {
        jiazhua_hebi();
        s_zhua_t0 = HAL_GetTick();
        s_zhua_lun++;
        Zhuangpan_Goto((uint8_t)(s_zhua_lun - 1U));  /* 抓到就进位：槽0/1/2 = A/B/C */
        DBG_Printf("[zhua] lun=%d bi x=%d y=%d\r\n",
                   (int)s_zhua_lun, (int)sj_kan_x, (int)sj_kan_y);
        ceshi_zhuangtai = 7U;
      }
      break;

    case 7U:   /* 夹爪闭合中 -> 42 抬到 0、28 直接到 10mm(1cm 放盘位)，不回零 */
      if (((jiazhua_mang() == 0U) || ((HAL_GetTick() - s_zhua_t0) >= 1500U)) &&
          ((HAL_GetTick() - s_zhua_t0) >= 300U))
      {
        ceshi_42 = 0.0f;
        ceshi_mm = 10.0f;                        /* 28 直接到 1cm 放盘位 */
        (void)gan_mingling(GAN_ZHOU_42, 0.0f);
        (void)gan_mingling(GAN_ZHOU_28, 10.0f);
        s_t0 = HAL_GetTick();
        DBG_Printf("[zhua] tai + 28 dao 10mm\r\n");
        ceshi_zhuangtai = 8U;
      }
      break;

    case 8U:   /* 42 抬到 0、28 到 10mm -> 底盘转到放盘位 34 */
      if ((gan_yd[GAN_ZHOU_42].mang == 0U) &&
          (gan_yd[GAN_ZHOU_28].mang == 0U) &&
          ((HAL_GetTick() - s_t0) >= 300U))
      {
        ceshi_du    = JD_DP_CAO;
        s_du_mubiao = ceshi_du;
        s_du_su_kua = 1U;                 /* 长距离转动：巡航速度 */
        s_du_su     = CS_DU_SU_ZHUAN;
        s_t0 = HAL_GetTick();
        DBG_Printf("[zhua] zhuan 34 cao=%d\r\n", (int)(s_zhua_lun - 1U));
        ceshi_zhuangtai = 9U;
      }
      break;

    case 9U:   /* 底盘到 34 -> 只降 42（28 已在 10mm 不再动；5s 超时兜底） */
      if (((fabsf(s_du_xianzai - s_du_mubiao) < 0.2f) &&
           (gan_yd[GAN_ZHOU_28].mang == 0U) &&
           (Zhuangpan_Mang() == 0U)) ||
          ((HAL_GetTick() - s_t0) >= 5000U))
      {
        ceshi_42 = CS_GAO_ZHUA;
        (void)gan_mingling(GAN_ZHOU_42, CS_GAO_ZHUA);
        s_t0 = HAL_GetTick();
        DBG_Printf("[zhua] fang\r\n");
        ceshi_zhuangtai = 10U;
      }
      break;

    case 10U:  /* 42 到放置位置 -> 张开夹爪放下 */
      if ((gan_yd[GAN_ZHOU_42].mang == 0U) &&
          (gan_yd[GAN_ZHOU_28].mang == 0U) &&
          ((HAL_GetTick() - s_t0) >= 300U))
      {
        jiazhua_zhangkai();
        s_zhua_t0 = HAL_GetTick();
        DBG_Printf("[zhua] zhang kai\r\n");
        ceshi_zhuangtai = 11U;
      }
      break;

    case 11U:  /* 张开完成 -> 只抬 42 回零，28 先不动（避免把第三件往里带） */
      if (((jiazhua_mang() == 0U) || ((HAL_GetTick() - s_zhua_t0) >= 1500U)) &&
          ((HAL_GetTick() - s_zhua_t0) >= 300U))
      {
        ceshi_42 = 0.0f;
        (void)gan_mingling(GAN_ZHOU_42, 0.0f);
        s_t0 = HAL_GetTick();
        DBG_Printf("[zhua] tai 42\r\n");
        ceshi_zhuangtai = 15U;
      }
      break;

    case 15U:  /* 42 抬到位 -> 28 才回零，然后接下一件 / 收尾 */
      if ((gan_yd[GAN_ZHOU_42].mang == 0U) &&
          ((HAL_GetTick() - s_t0) >= 300U))
      {
        ceshi_mm = 0.0f;
        (void)gan_mingling(GAN_ZHOU_28, 0.0f);
        s_t0 = HAL_GetTick();
        DBG_Printf("[zhua] 28 hui ling\r\n");
        ceshi_zhuangtai = (s_zhua_lun >= CS_MUBIAO_SHU) ? 16U : 12U;
      }
      break;

    case 12U:  /* 42 回零 -> 底盘回到抓取侧 180 */
      if ((gan_yd[GAN_ZHOU_42].mang == 0U) &&
          (gan_yd[GAN_ZHOU_28].mang == 0U) &&
          ((HAL_GetTick() - s_t0) >= 300U))
      {
        ceshi_du    = CS_JIAODU0;
        s_du_mubiao = CS_JIAODU0;
        s_du_su_kua = 1U;                 /* 长距离转动：巡航速度 */
        s_du_su     = CS_DU_SU_ZHUAN;
        s_t0 = HAL_GetTick();
        DBG_Printf("[zhua] hui zhua qu ce\r\n");
        ceshi_zhuangtai = 13U;
      }
      break;

    case 13U:  /* 底盘回到 180 -> 转盘已在状态 8 转好，这里不再重复转（5s 超时兜底） */
      if ((fabsf(s_du_xianzai - s_du_mubiao) < 0.2f) ||
          ((HAL_GetTick() - s_t0) >= 5000U))
      {
        s_du_su_kua = 0U;                 /* 回到跟随速度 */
        s_t0 = HAL_GetTick();
        ceshi_zhuangtai = 14U;
      }
      break;

    case 14U:  /* 转盘到位 -> 开始下一轮识别抓取 */
      if ((Zhuangpan_Mang() == 0U) && ((HAL_GetTick() - s_t0) >= 300U))
      {
        s_wu_gan     = 0U;
        s_you_shu    = 0U;
        s_xiang_tong = 0U;
        s_gao_fa     = 0U;
        s_zx = 30000;
        s_zy = 30000;
        s_x_shang = 30000;
        s_y_shang = 30000;
        s_jing_t0 = HAL_GetTick();
        s_zhao_t0 = HAL_GetTick();
        s_zhao_n  = 0U;
        cs_yanse_i = (uint8_t)(s_zhua_lun % CS_MUBIAO_SHU);
        DBG_Printf("[zhua] xia lun %d/%d cat=%d\r\n",
                   (int)(s_zhua_lun + 1U), (int)CS_MUBIAO_SHU,
                   (int)cs_yanse_dq[cs_yanse_i]);
        ceshi_zhuangtai = 2U;
      }
      break;

    case 16U:  /* 三个物体抓完：底盘回 0、转盘回零（42/28 已在状态 15 回零） */
      if ((gan_yd[GAN_ZHOU_42].mang == 0U) &&
          (gan_yd[GAN_ZHOU_28].mang == 0U) &&
          ((HAL_GetTick() - s_t0) >= 300U))
      {
        ceshi_du    = 0.0f;
        s_du_mubiao = 0.0f;
        s_du_su_kua = 1U;
        s_du_su     = CS_DU_SU_ZHUAN;
        Zhuangpan_Home();
        s_t0 = HAL_GetTick();
        DBG_Printf("[zhua] 3 ge wan, hui ling\r\n");
        ceshi_zhuangtai = 17U;
      }
      break;

    case 17U:  /* 取物阶段结束：底盘/转盘回零 -> 置 99 交给全流程调度 */
      if ((fabsf(s_du_xianzai - s_du_mubiao) < 0.2f) &&
          (Zhuangpan_Mang() == 0U))
      {
        s_du_su_kua = 0U;
        DBG_Printf("[zhua] quan bu hui ling\r\n");
        ceshi_zhuangtai = JD_ZT_WAN;
      }
      break;

    case 19U:  /* 取物入口：重置计数，直接接状态2（准备已转180+张开） */
      s_zhua_lun = 0U;
      cs_yanse_i = 0U;
      ceshi_lun  = 0U;
      ceshi_du   = CS_JIAODU0;
      ceshi_mm   = 0.0f;
      ceshi_42   = 0.0f;
      s_du_mubiao = CS_JIAODU0;
      s_du_su_kua = 0U;
      s_wu_gan     = 0U;
      s_you_shu    = 0U;
      s_xiang_tong = 0U;
      s_gao_fa     = 0U;
      s_siqu_ok    = 0U;
      s_mm_ok      = 0U;
      s_zhen_ms    = 0U;
      s_zx = 30000;
      s_zy = 30000;
      s_x_shang = 30000;
      s_y_shang = 30000;
      s_jing_t0 = HAL_GetTick();
      s_zhao_t0 = HAL_GetTick();
      s_zhao_n  = 0U;
      DBG_Printf("[jd] qu wu ru kou\r\n");
      ceshi_zhuangtai = 2U;
      break;

    default:
      break;
  }
}
/* ===== 底盘舵机斜坡输出：限角速度，避免跟踪时猛甩 ===== */
static void dipan_poll(void)
{
  uint32_t now = HAL_GetTick();
  float    dt;
  float    bu;

  if (s_du_youxiao == 0U) { return; }
  if (s_du_ms == 0U)      { s_du_ms = now; return; }

  dt = (float)(now - s_du_ms) / 1000.0f;
  if (dt < 0.01f) { return; }          /* 100Hz 更新：步长减半，节拍误差减半 */
  s_du_ms = now;

  if (s_du_su_kua == 1U)
  {
    /* 长距离转动：速度按 CS_DU_JS 爬升，临近目标按 sqrt(2as) 减速，终点不再硬截断 */
    float ju   = CS_DU_JS * dt;                     /* 本次允许的速度变化量 °/s */
    float dist = fabsf(s_du_mubiao - s_du_xianzai);
    float v_mb = s_du_su;
    float v_jian = sqrtf(2.0f * CS_DU_JS * dist);   /* 能在 dist 内停住的最大速度 */

    if (s_du_mubiao < s_du_xianzai) { v_mb = -v_mb; }
    if (v_mb >  v_jian) { v_mb =  v_jian; }
    if (v_mb < -v_jian) { v_mb = -v_jian; }
    if (s_du_su_xian < (v_mb - ju))      { s_du_su_xian += ju; }
    else if (s_du_su_xian > (v_mb + ju)) { s_du_su_xian -= ju; }
    else                                 { s_du_su_xian  = v_mb; }
    /* 只取朝向目标的分量：反向时先刹车到 0 再反着加速，不会瞬间倒转 */
    if ((s_du_su_xian * ((s_du_mubiao > s_du_xianzai) ? 1.0f : -1.0f)) > 0.0f)
    {
      bu = fabsf(s_du_su_xian) * 0.01f;
    }
    else
    {
      bu = 0.0f;   /* 还在朝反方向溜：先停住，等速度过零再走 */
    }
  }
  else
  {
    /* 视觉跟随：保持原逻辑，速度不经过斜坡 */
    s_du_su_xian = (s_du_mubiao < s_du_xianzai) ? -s_du_su : s_du_su;
    bu = s_du_su * 0.01f;              /* 步长随周期一起减半，速度不变 */
  }
  if (s_du_xianzai < s_du_mubiao)
  {
    s_du_xianzai += bu;
    if (s_du_xianzai > s_du_mubiao) { s_du_xianzai = s_du_mubiao; }
  }
  else if (s_du_xianzai > s_du_mubiao)
  {
    s_du_xianzai -= bu;
    if (s_du_xianzai < s_du_mubiao) { s_du_xianzai = s_du_mubiao; }
  }

  /* 死区安全写：累计够 CS_DU_ZX 才更新一次 PWM。100Hz 下 70°/s 每拍正好 0.7°，
     逐拍下发会卡在死区边沿（有的拍不走、下一拍补），这里让它每次都跨过死区；
     到位时强制写一次，保证终点角度不丢 */
  if ((fabsf(s_du_xianzai - s_du_fasong) >= CS_DU_ZX) ||
      (s_du_xianzai == s_du_mubiao))
  {
    s_du_fasong = s_du_xianzai;
    Servo_SetPulse(SERVO_1, (uint16_t)(500.0f + s_du_fasong * 7.407f));
  }
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MPU Configuration--------------------------------------------------------*/
  MPU_Config();

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */
  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  /* USER CODE BEGIN 2 */
  Board_Init();
  HAL_Delay(500);         /* 等驱动器上电自动回零结束、8.4V 稳定 */

#if ZP_ZICE
  /* ===== 转盘自测：按比赛顺序转三次 =====
     槽1(0) -> 放第1件 +120 -> 放第2件反向240 -> 放第3件 +120 回槽1
     三次转完回到第 1 件的位置，期间不初始化步进、不启动机械臂。 */
  {
    uint16_t chushi[SERVO_NUM] = {
        (uint16_t)SERVO_PULSE_MIN_US,
        (uint16_t)SERVO_PULSE_MID_US,
        (uint16_t)SERVO_PULSE_MID_US,
    };
    uint8_t  ci = 0U;
    uint8_t  done = 0U;
    uint32_t t0 = HAL_GetTick();

    Servo_InitUs(chushi);
    Zhuangpan_Init();
    DBG_Print("[zp] test start, cao=1\r\n");

    while (1)
    {
      Zhuangpan_Poll();
      if (Zhuangpan_Mang() == 0U)
      {
        if ((ci < 3U) && ((uint32_t)(HAL_GetTick() - t0) >= 1000U))
        {
          Zhuangpan_Next();
          ci++;
          t0 = HAL_GetTick();
          DBG_Printf("[zp] %d/3 -> cao=%d\r\n", (int)ci, (int)Zhuangpan_GetCao());
        }
        else if ((ci >= 3U) && (done == 0U) && ((uint32_t)(HAL_GetTick() - t0) >= 2000U))
        {
          done = 1U;
          DBG_Print("[zp] done, back to cao=1\r\n");
        }
      }
    }
  }
#endif

  /* 上电先启动 TIM3：三路舵机立刻有 PWM，回零期间底盘/转盘不会被重力带转 */
  dipan_chushihua();
  jiazhua_chushihua();
  Zhuangpan_Init();   /* 转盘第一帧 1500us，不甩 */
  /* 上电回零：槽1 = 0 度（1500us），舵机保持在该位置，可直接装转盘 */
  DBG_Print("[zp] hui ling cao=1 0du\r\n");

  /* 步进上电准备：只尝试一次，最多阻塞 2x12s；失败交给主循环非阻塞续试 */
  (void)gan_chushihua(1U);

  /* 临时测试：机械臂完整流程停用 */

  App_Init();

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    inject_poll();
  Actuator_Poll();    /* 轮系总线，非阻塞 */
    Zhuangpan_Poll();   /* 转盘斜坡推进，非阻塞 */
    jiazhua_poll();     /* 夹爪位置角斜坡推进，非阻塞 */
    VisionLink_Poll();  /* CN4 视觉：有完整帧就分发 */
    gan_lunxun();       /* 临时测试：机械臂停用后，步进动作由这里推进 */
    ceshi_shijue_poll();/* 临时测试：识别到黄色 -> 42 降 4cm */
  ceshi_dbg_poll();   /* 调试观测：回零/夹爪/视觉，每 2s 一组 */
    dipan_poll();       /* 底盘舵机斜坡推进，非阻塞 */

#if (H_BIAODING == 1)
    biaod_h_poll();     /* 42 高度标定 */
#endif

    /* 两轴还没就绪：每 2 秒续试一次，成功即自动启动流程。
       gan_chushihua() 是幂等的：已就绪的轴不重配、不重复回零，
       两轴都就绪后这里永不进入，不影响机械臂运转。 */
    if (!(zdt.yuan_dian_youxiao && zdt42.yuan_dian_youxiao))
    {
      static uint32_t s_jiuxu_shang_ci = 0U;
      if ((uint32_t)(HAL_GetTick() - s_jiuxu_shang_ci) >= 2000U)
      {
        s_jiuxu_shang_ci = HAL_GetTick();
        (void)gan_chushihua(0U);   /* 续试不阻塞，避免电机异常时卡住主循环 */
        /* 临时测试：回零成功后不自动启动机械臂流程 */
      }
    }

    // App_Loop();
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Supply configuration update enable
  */
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 2;
  RCC_OscInitStruct.PLL.PLLN = 44;
  RCC_OscInitStruct.PLL.PLLP = 1;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_3;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOH_CLK_ENABLE();

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

 /* MPU Configuration */

void MPU_Config(void)
{
  MPU_Region_InitTypeDef MPU_InitStruct = {0};

  /* Disables the MPU */
  HAL_MPU_Disable();

  /** Initializes and configures the Region and the memory to be protected
  */
  MPU_InitStruct.Enable = MPU_REGION_ENABLE;
  MPU_InitStruct.Number = MPU_REGION_NUMBER0;
  MPU_InitStruct.BaseAddress = 0x0;
  MPU_InitStruct.Size = MPU_REGION_SIZE_4GB;
  MPU_InitStruct.SubRegionDisable = 0x87;
  MPU_InitStruct.TypeExtField = MPU_TEX_LEVEL0;
  MPU_InitStruct.AccessPermission = MPU_REGION_NO_ACCESS;
  MPU_InitStruct.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
  MPU_InitStruct.IsShareable = MPU_ACCESS_SHAREABLE;
  MPU_InitStruct.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;
  MPU_InitStruct.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;

  HAL_MPU_ConfigRegion(&MPU_InitStruct);
  /* Enables the MPU */
  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);

}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* 出错自动软复位：先延时 500ms 给调试窗口，再重走初始化。
     不关中断，保证 HAL_Delay 的 SysTick 可用（本函数均从主流程调用）。
     若错误持续存在会反复复位，但不会永久卡死。 */
  HAL_Delay(500);
  NVIC_SystemReset();
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
