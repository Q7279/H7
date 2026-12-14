/**
 * @file pose_link.h
 * @brief F3-Pose 位姿链路接收（AA55 二进制帧，460800/8N1）
 *
 * 帧格式（与 `D:\STM32CubeIDE\F3-Pose\Algo\pose_protocol.*` 一致）：
 *   [0] 0xAA  [1] 0x55  [2..3] DATA 长度 u16 LE  [4] CRC8(前 4 字节)
 *   [5.. ] DATA：0x01 | sample_ms u32 | flags u16 | x_milli_mm i32 |
 *                 y_milli_mm i32 | yaw_centi_deg u16        （基础 17 B）
 *   末尾：CRC16(DATA) u16 LE（CCITT-FALSE，poly 0x1021，init 0xFFFF）
 *   x/y 单位 0.001 mm；yaw 单位 0.01°、范围 0..35999。
 *   可选 ENC1/ENC2 TLV（TAG 0x01/0x02，LEN 8，i64），F3 默认不发；本模块忽略。
 *
 * 用法（暂未接入）：把 UART 收到的字节逐个喂 PoseLink_OnByte()，
 * 主循环用 PoseLink_GetWorld() 取场地系位姿。本模块不打开任何 UART。
 *
 * 说明：由 F3 直接发姿态后，原 GyroUART（UART7）协议不再需要；
 *       `BSP/Gyro` 占位代码已删除，姿态统一由本模块提供。
 */
#ifndef POSE_LINK_H
#define POSE_LINK_H

#include <stdint.h>

/** 1=App_Loop 每秒打印一次 [pose]（无硬件联调用）；生产 0 */
#ifndef POSE_LINK_DEBUG
#define POSE_LINK_DEBUG 0
#endif

#define POSELINK_SOF0 0xAAU
#define POSELINK_SOF1 0x55U
#define POSELINK_BASE_DATA_LEN 17U  /* 不带编码器扩展的 DATA 长度 */
#define POSELINK_MAX_DATA_LEN 240U  /* 协议允许的最大 DATA 长度 */
#define POSELINK_MAX_FRAME_LEN 247U /* 协议允许的最大整帧长度 */

/** 位姿有效（F3 端 flags bit0）；bit1..bit6 任一置位时 F3 会清掉此位 */
#define POSELINK_FLAG_VALID 0x0001U

/** 最近一帧解析结果（F3 固定局部系） */
typedef struct {
  uint32_t sample_time_ms; /* F3 采样时刻（F3 毫秒计数） */
  uint16_t flags;          /* ALGO_POSE_FLAG_* */
  int32_t x_milli_mm;      /* 0.001 mm */
  int32_t y_milli_mm;      /* 0.001 mm */
  uint16_t yaw_centi_deg;  /* 0.01°（0..35999） */
  uint8_t valid;           /* 1=flags 的 VALID 位为 1 */
  uint32_t rx_time_ms;     /* 本机收到完整帧的 HAL_GetTick() */
} pose_link_t;

/** 复位解析器与统计；不打开 UART */
void PoseLink_Init(void);

/** 喂一个接收字节（中断/DMA 回调或主循环里调用） */
void PoseLink_OnByte(uint8_t byte);

/**
 * @brief 取最近一帧原始位姿
 * @return 1=自上次调用以来收到过新帧（*out 总是最新数据）；0=没有新帧
 */
uint8_t PoseLink_Get(pose_link_t *out);

/**
 * @brief 取 F3 局部系位姿（不做原点变换，单位 m/rad）
 * @return 1=已有 VALID 帧；0=还没有有效位姿
 */
uint8_t PoseLink_GetLocal(float *x_m, float *y_m, float *yaw_rad);

/**
 * @brief 设置 F3 局部系 → 场地系的平移/旋转
 * @param x_m/y_m    F3 上电原点在场地系的位置 (m)
 * @param yaw_rad    F3 上电时车头朝向在场地系的航向 (rad)
 * @note world = R(yaw) * local + origin；未设置时等价于 (0,0,0)
 */
void PoseLink_SetOrigin(float x_m, float y_m, float yaw_rad);

/**
 * @brief 取场地系位姿（含平移+旋转）
 * @return 1=已有 VALID 帧；0=还没有有效位姿
 */
uint8_t PoseLink_GetWorld(float *x_m, float *y_m, float *yaw_rad);

/** 1=最近有效帧在 max_age_ms 以内（now_ms 用 HAL_GetTick()） */
uint8_t PoseLink_IsFresh(uint32_t now_ms, uint32_t max_age_ms);

/** 统计：ok=完整帧 CRC 通过数；bad=CRC/长度/类型错误数 */
void PoseLink_GetStats(uint32_t *ok, uint32_t *bad);

#endif /* POSE_LINK_H */
