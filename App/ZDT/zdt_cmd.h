/**
 * @file zdt_cmd.h
 * @brief 张大头 ZDT 闭环步进 — 自由协议命令（用户手册第 5 章）
 *
 * 帧格式：Addr | 功能码/数据... | 校验(默认 0x6B)
 * 发送走 USART3 DMA（API 名仍为 UART1_*）；多数接口会等待电机应答后再返回。
 * sync：0=立即执行，1=先缓存，需再发 ZDT_SyncStart() 才一起动。
 */
#ifndef ZDT_CMD_H
#define ZDT_CMD_H

#ifdef __cplusplus
extern "C" {
#endif

#include "zdt_protocol.h"

/* ======================== 5.2 触发动作（发短命令，改电机状态） ======================== */

/** 触发编码器空载校准（正转一圈再反转）；闭环未校准时精度差。帧：Addr 06 45 6B */
zdt_status_t ZDT_Calibrate(void);

/** 重启驱动（X42S/Y42）。帧：Addr 08 97 6B */
zdt_status_t ZDT_Reboot(void);

/** 将当前位置角度清零。帧：Addr 0A 6D 6B */
zdt_status_t ZDT_ClearPos(void);

/** 解除堵转/过热/过流保护后才能继续运动。帧：Addr 0E 52 6B */
zdt_status_t ZDT_ClearProtect(void);

/** 恢复出厂设置（之后需断电再校准）。帧：Addr 0F 5F 6B */
zdt_status_t ZDT_FactoryReset(void);

/* ======================== 5.3 运动控制（发使能/速度/位置/停止） ======================== */

/**
 * 电机使能/松轴。
 * @param enable 1=使能锁轴，0=不使能松轴
 * @param sync   0立即 / 1缓存
 * 帧：Addr F3 AB en sync 6B
 */
zdt_status_t ZDT_Enable(uint8_t enable, uint8_t sync);

/**
 * 【X固件】力矩模式：按电流方向拖动（如夹爪）。
 * @param dir 0=CW 1=CCW；slope_mA_s 电流斜率；current_mA 目标电流
 * 帧功能码 F5
 */
zdt_status_t ZDT_Torque_X(uint8_t dir, uint16_t slope_mA_s, uint16_t current_mA, uint8_t sync);

/** 【X固件】力矩模式 + 限最高转速(0.1RPM)。功能码 C5 */
zdt_status_t ZDT_TorqueLimitVel_X(uint8_t dir, uint16_t slope_mA_s, uint16_t current_mA,
                                  uint8_t sync, uint16_t max_vel_0p1rpm);

/**
 * 【X固件】速度模式。
 * @param vel_0p1rpm 速度，单位 0.1RPM（例如 2000 表示 200.0RPM）
 * @param accel_rpm_s 加速度 RPM/S
 * 帧功能码 F6
 */
zdt_status_t ZDT_Vel_X(uint8_t dir, uint16_t accel_rpm_s, uint16_t vel_0p1rpm, uint8_t sync);

/** 【X固件】速度模式 + 限最大电流(mA)。功能码 C6 */
zdt_status_t ZDT_VelLimitCur_X(uint8_t dir, uint16_t accel_rpm_s, uint16_t vel_0p1rpm,
                               uint8_t sync, uint16_t max_cur_mA);

/**
 * 【Emm固件】速度模式（联调常用）。
 * @param dir    0=CW 1=CCW
 * @param vel_rpm 转速 RPM（0~3000）
 * @param accel  加速度档位 0~255（0=无曲线直接启停；越大加速越快）
 * @param sync   0立即 / 1缓存
 * 帧：Addr F6 dir velH velL accel sync 6B
 */
zdt_status_t ZDT_Vel_Emm(uint8_t dir, uint16_t vel_rpm, uint8_t accel, uint8_t sync);

/**
 * 【X固件】直通限速位置模式。
 * @param angle_0p1deg 角度，单位 0.1°；mode：0相对上次目标/1绝对零点/2相对当前位置
 * 功能码 FB
 */
zdt_status_t ZDT_PosDirect_X(uint8_t dir, uint16_t vel_0p1rpm, uint32_t angle_0p1deg,
                             uint8_t mode, uint8_t sync);

/** 【X固件】直通位置 + 限流。功能码 CB */
zdt_status_t ZDT_PosDirectLimitCur_X(uint8_t dir, uint16_t vel_0p1rpm, uint32_t angle_0p1deg,
                                     uint8_t mode, uint8_t sync, uint16_t max_cur_mA);

/**
 * 【X固件】梯形加减速位置模式。
 * accel/decel：RPM/S；max_vel：0.1RPM；angle：0.1°
 * 功能码 FD
 */
zdt_status_t ZDT_PosTrap_X(uint8_t dir, uint16_t accel, uint16_t decel, uint16_t max_vel_0p1rpm,
                           uint32_t angle_0p1deg, uint8_t mode, uint8_t sync);

/** 【X固件】梯形位置 + 限流。功能码 CD */
zdt_status_t ZDT_PosTrapLimitCur_X(uint8_t dir, uint16_t accel, uint16_t decel,
                                   uint16_t max_vel_0p1rpm, uint32_t angle_0p1deg,
                                   uint8_t mode, uint8_t sync, uint16_t max_cur_mA);

/**
 * 【Emm固件】位置模式（按脉冲数）。
 * 默认 1.8°+16 细分时约 3200 脉冲/圈。
 * mode：0相对上次目标 / 1绝对零点 / 2相对当前；功能码 FD
 */
zdt_status_t ZDT_Pos_Emm(uint8_t dir, uint16_t vel_rpm, uint8_t accel, uint32_t pulses,
                         uint8_t mode, uint8_t sync);

/**
 * 【Emm】快速位置：先发运动参数（F1），再发脉冲目标（FC）。
 * 用于频繁改位置时先改速度/加速度，再改脉冲。
 */
zdt_status_t ZDT_PosFastParams_Emm(uint16_t vel_rpm, uint8_t accel, uint8_t mode, uint8_t sync);
/** 【Emm】快速位置第二帧：有符号脉冲数。功能码 FC */
zdt_status_t ZDT_PosFastPulse_Emm(int32_t pulses);

/** 【X】快速位置参数（F1）+ 角度目标（FC，单位 0.1°） */
zdt_status_t ZDT_PosFastParams_X(uint16_t accel, uint16_t decel, uint16_t max_vel_0p1rpm);
zdt_status_t ZDT_PosFastAngle_X(int32_t angle_0p1deg);

/**
 * 立即停止。
 * @param sync 0立即停 / 1缓存停
 * 帧：Addr FE 98 sync 6B
 */
zdt_status_t ZDT_Stop(uint8_t sync);

/**
 * 多机同步启动：让所有“sync=1 已缓存”的电机同时执行。
 * 默认用广播地址 0 发送。帧：00 FF 66 6B
 */
zdt_status_t ZDT_SyncStart(void);

/**
 * 多电机命令（手册 5.3.1）：00 AA | LenBE(整帧总长) | 子帧… | 6B
 * @param subs 已含各自尾 6B 的子命令拼接区
 * @param subs_len 子命令总长（Len 字段 = subs_len + 5）
 * @param expect_func 期望回包功能码（F3/F6/FE 等，不是 AA）
 */
zdt_status_t ZDT_MultiCmd(const uint8_t *subs, uint16_t subs_len,
                          uint8_t expect_func, uint32_t timeout_ms);

/** 地址 1~4 使能/松轴，一条 00 AA（sync=0） */
zdt_status_t ZDT_MultiEnable4(uint8_t en);

/** 地址 1~4 同向同速 Emm 速度模式，一条 00 AA（sync=0） */
zdt_status_t ZDT_MultiVel_Emm4(uint8_t dir, uint16_t vel_rpm, uint8_t accel);

/**
 * 四轮各自方向/转速 Emm 速度，一条 00 AA（底盘差速必用）。
 * @param addr 长度 4；dir 长度 4（0=CW 1=CCW）；rpm 长度 4（0~3000）
 * @param accel 加速度档位 0~255（四轮共用）
 */
zdt_status_t ZDT_MultiVel_EmmDiff(const uint8_t addr[4], const uint8_t dir[4],
                                  const uint16_t rpm[4], uint8_t accel);

/**
 * 与 MultiEnable4 / MultiVel_EmmDiff 同帧，但 zdt_tx_only（不等 ACK）。
 * @return ZDT_ERR_BUSY 若本机 UART TX DMA 未就绪
 */
zdt_status_t ZDT_MultiEnable4_Send(uint8_t en);
zdt_status_t ZDT_MultiVel_EmmDiff_Send(const uint8_t addr[4], const uint8_t dir[4],
                                       const uint16_t rpm[4], uint8_t accel);

/** 地址 1~4 立即停止，一条 00 AA */
zdt_status_t ZDT_MultiStop4(void);

/* ======================== 5.4 回零（发回零相关命令） ======================== */

typedef struct {
  uint8_t  mode;          /* 0~5：就近/方向/碰撞/限位/绝对零/掉电位置 */
  uint8_t  dir;           /* 0 CW / 1 CCW */
  uint16_t speed_rpm;
  uint32_t timeout_ms;
  uint16_t collide_rpm;
  uint16_t collide_mA;
  uint16_t collide_ms;
  uint8_t  power_on_home; /* 上电是否自动回零 */
} zdt_home_params_t;

/** 把当前位置设为单圈零点；store=1 掉电保存。帧：Addr 93 88 store 6B */
zdt_status_t ZDT_SetHomeZero(uint8_t store);

/** 触发回零；mode 见手册 00~05。帧：Addr 9A mode sync 6B */
zdt_status_t ZDT_TriggerHome(uint8_t mode, uint8_t sync);

/** 强制中断回零。帧：Addr 9C 48 6B */
zdt_status_t ZDT_AbortHome(void);

/** 读回零状态标志。发：Addr 3B 6B */
zdt_status_t ZDT_ReadHomeFlag(uint8_t *flag);

/** 读/写回零参数。发：22 读 / 4C AE ... 写 */
zdt_status_t ZDT_ReadHomeParams(zdt_home_params_t *p);
zdt_status_t ZDT_WriteHomeParams(uint8_t store, const zdt_home_params_t *p);

/* ======================== 5.5 读取（发读命令，解析返回数据） ======================== */

typedef struct {
  uint16_t fw_ver;
  uint8_t  hw_series;
  uint8_t  hw_type;
  uint8_t  hw_ver;
} zdt_version_t;

typedef struct {
  uint16_t phase_R_mohm;
  uint16_t phase_L_uH;
} zdt_phase_rl_t;

/**
 * 定时主动回报：让电机周期性上报某读命令数据，无需主机反复读。
 * @param info_func 被定时的功能码，如 0x36=实时位置；period_ms=0 停止
 * 帧：Addr 11 18 info_func periodH periodL 6B
 */
zdt_status_t ZDT_SetTimedReport(uint8_t info_func, uint16_t period_ms);

zdt_status_t ZDT_ReadVersion(zdt_version_t *v);                 /**< 发 1F：固件/硬件版本 */
zdt_status_t ZDT_ReadPhaseRL(zdt_phase_rl_t *rl);               /**< 发 20：相电阻/电感 */
zdt_status_t ZDT_ReadBusVoltage_mV(uint16_t *mV);               /**< 发 24：母线电压 mV */
zdt_status_t ZDT_ReadBusCurrent_mA(uint16_t *mA);               /**< 发 26：母线电流 mA */
zdt_status_t ZDT_ReadPhaseCurrent_mA(uint16_t *mA);             /**< 发 27：相电流 mA */
zdt_status_t ZDT_ReadEncoder(uint16_t *enc);                    /**< 发 31：线性化编码器 */
zdt_status_t ZDT_ReadInputPulses(int32_t *pulses);              /**< 发 32：输入脉冲数 */
zdt_status_t ZDT_ReadTargetPos(int32_t *pos);                   /**< 发 33：目标位置 */
zdt_status_t ZDT_ReadRealtimeTargetPos(int32_t *pos);           /**< 发 34：实时设定目标 */
zdt_status_t ZDT_ReadSpeed(int16_t *speed);                     /**< 发 35：实时转速 */
zdt_status_t ZDT_ReadTemp_C(int16_t *temp_c);                   /**< 发 39：驱动温度 ℃ */
zdt_status_t ZDT_ReadRealtimePos(int32_t *pos);                 /**< 发 36：实时位置 */
zdt_status_t ZDT_ReadPosError(int32_t *err);                    /**< 发 37：位置误差 */
zdt_status_t ZDT_ReadStatusFlag(uint8_t *flag);                 /**< 发 3A：使能/到位/堵转等 */
zdt_status_t ZDT_ReadHomeAndStatus(uint8_t *home_flag, uint8_t *status_flag); /**< 发 3C */
zdt_status_t ZDT_ReadPinIO(uint8_t *io);                        /**< 发 3D：IO 电平 */
zdt_status_t ZDT_ReadBattery_mV(uint16_t *mV);                  /**< 发 38：掉电电池电压(Y42) */

/* ======================== 5.6 配置（发改参数命令） ======================== */

/** 修改电机通讯地址；store=1 掉电保存，成功后本地 addr 会更新。发 AE 4B */
zdt_status_t ZDT_SetMotorId(uint8_t store, uint8_t new_id);

/** 修改细分；00 表示 256。发 84 8A */
zdt_status_t ZDT_SetMicrostep(uint8_t store, uint8_t subdiv);

/** 修改掉电标志。发 50 */
zdt_status_t ZDT_SetPowerDownFlag(uint8_t flag);

/** 读选项标志（电机类型/固件类型/开闭环等）。发 1A */
zdt_status_t ZDT_ReadOptionFlags(uint8_t *flags);

/** 电机类型：0x19=0.9°，0x32=1.8°。发 D7 35 */
zdt_status_t ZDT_SetMotorType(uint8_t store, uint8_t type_code);

/** 固件类型：0=X，1=Emm，2=Emm狂暴。发 D5 69 */
zdt_status_t ZDT_SetFirmwareType(uint8_t store, uint8_t type);

/** 开环/闭环：0开环 1闭环。发 46 69 */
zdt_status_t ZDT_SetCtrlMode(uint8_t store, uint8_t mode);

/** 运动正方向：0=CW 1=CCW。发 D4 60 */
zdt_status_t ZDT_SetPositiveDir(uint8_t store, uint8_t dir);

/** 锁定板载按键防误触。发 D0 B3 */
zdt_status_t ZDT_SetKeyLock(uint8_t store, uint8_t lock);

/** 命令缩小 10 倍输入（X角度/Emm速度精度）。发 4F 71 */
zdt_status_t ZDT_SetScale10x(uint8_t store, uint8_t enable);

/** 开环工作电流 mA。发 44 33 */
zdt_status_t ZDT_SetOpenLoopCurrent_mA(uint8_t store, uint16_t mA);

/** 闭环最大电流 mA。发 45 66 */
zdt_status_t ZDT_SetClosedLoopMaxCurrent_mA(uint8_t store, uint16_t mA);

typedef struct {
  uint32_t pTkp;
  uint32_t pBkp;
  uint32_t vkp;
  uint32_t vki;
} zdt_pid_x_t;

typedef struct {
  uint32_t kp;
  uint32_t ki;
  uint32_t kd;
} zdt_pid_emm_t;

/** 读/写 X 固件 PID。发 21 读 / 4A C3 写 */
zdt_status_t ZDT_ReadPID_X(zdt_pid_x_t *pid);
zdt_status_t ZDT_WritePID_X(uint8_t store, const zdt_pid_x_t *pid);

/** 读/写 Emm 固件 PID。发 21 读 / 4A C3 写 */
zdt_status_t ZDT_ReadPID_Emm(zdt_pid_emm_t *pid);
zdt_status_t ZDT_WritePID_Emm(uint8_t store, const zdt_pid_emm_t *pid);

#ifdef __cplusplus
}
#endif

#endif /* ZDT_CMD_H */
