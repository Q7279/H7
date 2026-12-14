/**
 * @file zdt_cmd.c
 * @brief ZDT 自由协议命令实现（手册第 5 章）
 *
 * 本文件只组帧并调用传输层；参数语义与返回值见 zdt_cmd.h。
 * 命名后缀：_Emm / _X 对应不同固件帧布局；Multi* 为广播地址 0x00 + 功能 0xAA。
 * 章节标记与手册一致：5.2 系统 / 5.3 运动 / 5.4 回零 / 5.5 读取 / 5.6 参数。
 */
#include "zdt_cmd.h"

#include "zdt_test_cfg.h"

#if ZDT_SPEED_TEST
#include "zdt_speed_test.h"
#endif

#include <string.h>

/** 组好的载荷（无校验）→ 等状态应答 */
static zdt_status_t send_ack(uint8_t *pl, uint16_t n, uint8_t func)
{
  return zdt_cmd_simple(pl, n, func, ZDT_DEFAULT_TIMEOUT_MS);
}

/* ===================== 5.2 系统类（校准/复位/清保护等） ===================== */

zdt_status_t ZDT_Calibrate(void)
{
  uint8_t pl[3] = { zdt_get_addr(), 0x06, 0x45 };
  return send_ack(pl, 3, 0x06);
}

zdt_status_t ZDT_Reboot(void)
{
  uint8_t pl[3] = { zdt_get_addr(), 0x08, 0x97 };
  return send_ack(pl, 3, 0x08);
}

zdt_status_t ZDT_ClearPos(void)
{
  uint8_t pl[3] = { zdt_get_addr(), 0x0A, 0x6D };
  return send_ack(pl, 3, 0x0A);
}

zdt_status_t ZDT_ClearProtect(void)
{
  uint8_t pl[3] = { zdt_get_addr(), 0x0E, 0x52 };
  return send_ack(pl, 3, 0x0E);
}

zdt_status_t ZDT_FactoryReset(void)
{
  uint8_t pl[3] = { zdt_get_addr(), 0x0F, 0x5F };
  return send_ack(pl, 3, 0x0F);
}

/* ===================== 5.3 使能 / 力矩 / 速度 / 位置 ===================== */

zdt_status_t ZDT_Enable(uint8_t enable, uint8_t sync)
{
  uint8_t pl[5] = { zdt_get_addr(), 0xF3, 0xAB, enable ? 0x01U : 0x00U, sync ? 0x01U : 0x00U };
  return send_ack(pl, 5, 0xF3);
}

zdt_status_t ZDT_Torque_X(uint8_t dir, uint16_t slope_mA_s, uint16_t current_mA, uint8_t sync)
{
  uint8_t pl[8];
  pl[0] = zdt_get_addr();
  pl[1] = 0xF5;
  pl[2] = dir ? 0x01U : 0x00U;
  zdt_put_u16_be(&pl[3], slope_mA_s);
  zdt_put_u16_be(&pl[5], current_mA);
  pl[7] = sync ? 0x01U : 0x00U;
  return send_ack(pl, 8, 0xF5);
}

zdt_status_t ZDT_TorqueLimitVel_X(uint8_t dir, uint16_t slope_mA_s, uint16_t current_mA,
                                  uint8_t sync, uint16_t max_vel_0p1rpm)
{
  uint8_t pl[10];
  pl[0] = zdt_get_addr();
  pl[1] = 0xC5;
  pl[2] = dir ? 0x01U : 0x00U;
  zdt_put_u16_be(&pl[3], slope_mA_s);
  zdt_put_u16_be(&pl[5], current_mA);
  pl[7] = sync ? 0x01U : 0x00U;
  zdt_put_u16_be(&pl[8], max_vel_0p1rpm);
  return send_ack(pl, 10, 0xC5);
}

zdt_status_t ZDT_Vel_X(uint8_t dir, uint16_t accel_rpm_s, uint16_t vel_0p1rpm, uint8_t sync)
{
  uint8_t pl[8];
  pl[0] = zdt_get_addr();
  pl[1] = 0xF6;
  pl[2] = dir ? 0x01U : 0x00U;
  zdt_put_u16_be(&pl[3], accel_rpm_s);
  zdt_put_u16_be(&pl[5], vel_0p1rpm);
  pl[7] = sync ? 0x01U : 0x00U;
  return send_ack(pl, 8, 0xF6);
}

zdt_status_t ZDT_VelLimitCur_X(uint8_t dir, uint16_t accel_rpm_s, uint16_t vel_0p1rpm,
                               uint8_t sync, uint16_t max_cur_mA)
{
  uint8_t pl[10];
  pl[0] = zdt_get_addr();
  pl[1] = 0xC6;
  pl[2] = dir ? 0x01U : 0x00U;
  zdt_put_u16_be(&pl[3], accel_rpm_s);
  zdt_put_u16_be(&pl[5], vel_0p1rpm);
  pl[7] = sync ? 0x01U : 0x00U;
  zdt_put_u16_be(&pl[8], max_cur_mA);
  return send_ack(pl, 10, 0xC6);
}

zdt_status_t ZDT_Vel_Emm(uint8_t dir, uint16_t vel_rpm, uint8_t accel, uint8_t sync)
{
  uint8_t pl[7];
  pl[0] = zdt_get_addr();
  pl[1] = 0xF6;
  pl[2] = dir ? 0x01U : 0x00U;
  zdt_put_u16_be(&pl[3], vel_rpm);
  pl[5] = accel;
  pl[6] = sync ? 0x01U : 0x00U;
  return send_ack(pl, 7, 0xF6);
}

zdt_status_t ZDT_PosDirect_X(uint8_t dir, uint16_t vel_0p1rpm, uint32_t angle_0p1deg,
                             uint8_t mode, uint8_t sync)
{
  uint8_t pl[12];
  pl[0] = zdt_get_addr();
  pl[1] = 0xFB;
  pl[2] = dir ? 0x01U : 0x00U;
  zdt_put_u16_be(&pl[3], vel_0p1rpm);
  zdt_put_u32_be(&pl[5], angle_0p1deg);
  pl[9] = mode;
  pl[10] = sync ? 0x01U : 0x00U;
  return send_ack(pl, 11, 0xFB);
}

zdt_status_t ZDT_PosDirectLimitCur_X(uint8_t dir, uint16_t vel_0p1rpm, uint32_t angle_0p1deg,
                                     uint8_t mode, uint8_t sync, uint16_t max_cur_mA)
{
  uint8_t pl[14];
  pl[0] = zdt_get_addr();
  pl[1] = 0xCB;
  pl[2] = dir ? 0x01U : 0x00U;
  zdt_put_u16_be(&pl[3], vel_0p1rpm);
  zdt_put_u32_be(&pl[5], angle_0p1deg);
  pl[9] = mode;
  pl[10] = sync ? 0x01U : 0x00U;
  zdt_put_u16_be(&pl[11], max_cur_mA);
  return send_ack(pl, 13, 0xCB);
}

zdt_status_t ZDT_PosTrap_X(uint8_t dir, uint16_t accel, uint16_t decel, uint16_t max_vel_0p1rpm,
                           uint32_t angle_0p1deg, uint8_t mode, uint8_t sync)
{
  uint8_t pl[16];
  pl[0] = zdt_get_addr();
  pl[1] = 0xFD;
  pl[2] = dir ? 0x01U : 0x00U;
  zdt_put_u16_be(&pl[3], accel);
  zdt_put_u16_be(&pl[5], decel);
  zdt_put_u16_be(&pl[7], max_vel_0p1rpm);
  zdt_put_u32_be(&pl[9], angle_0p1deg);
  pl[13] = mode;
  pl[14] = sync ? 0x01U : 0x00U;
  return send_ack(pl, 15, 0xFD);
}

zdt_status_t ZDT_PosTrapLimitCur_X(uint8_t dir, uint16_t accel, uint16_t decel,
                                   uint16_t max_vel_0p1rpm, uint32_t angle_0p1deg,
                                   uint8_t mode, uint8_t sync, uint16_t max_cur_mA)
{
  uint8_t pl[18];
  pl[0] = zdt_get_addr();
  pl[1] = 0xCD;
  pl[2] = dir ? 0x01U : 0x00U;
  zdt_put_u16_be(&pl[3], accel);
  zdt_put_u16_be(&pl[5], decel);
  zdt_put_u16_be(&pl[7], max_vel_0p1rpm);
  zdt_put_u32_be(&pl[9], angle_0p1deg);
  pl[13] = mode;
  pl[14] = sync ? 0x01U : 0x00U;
  zdt_put_u16_be(&pl[15], max_cur_mA);
  return send_ack(pl, 17, 0xCD);
}

zdt_status_t ZDT_Pos_Emm(uint8_t dir, uint16_t vel_rpm, uint8_t accel, uint32_t pulses,
                         uint8_t mode, uint8_t sync)
{
  uint8_t pl[13];
  pl[0] = zdt_get_addr();
  pl[1] = 0xFD;
  pl[2] = dir ? 0x01U : 0x00U;
  zdt_put_u16_be(&pl[3], vel_rpm);
  pl[5] = accel;
  zdt_put_u32_be(&pl[6], pulses);
  pl[10] = mode;
  pl[11] = sync ? 0x01U : 0x00U;
  return send_ack(pl, 12, 0xFD);
}

zdt_status_t ZDT_PosFastParams_Emm(uint16_t vel_rpm, uint8_t accel, uint8_t mode, uint8_t sync)
{
  uint8_t pl[8];
  pl[0] = zdt_get_addr();
  pl[1] = 0xF1;
  zdt_put_u16_be(&pl[2], vel_rpm);
  pl[4] = accel;
  pl[5] = mode;
  pl[6] = sync ? 0x01U : 0x00U;
  return send_ack(pl, 7, 0xF1);
}

zdt_status_t ZDT_PosFastPulse_Emm(int32_t pulses)
{
  uint8_t pl[6];
  pl[0] = zdt_get_addr();
  pl[1] = 0xFC;
  zdt_put_u32_be(&pl[2], (uint32_t)pulses);
  return send_ack(pl, 6, 0xFC);
}

zdt_status_t ZDT_PosFastParams_X(uint16_t accel, uint16_t decel, uint16_t max_vel_0p1rpm)
{
  uint8_t pl[8];
  pl[0] = zdt_get_addr();
  pl[1] = 0xF1;
  zdt_put_u16_be(&pl[2], accel);
  zdt_put_u16_be(&pl[4], decel);
  zdt_put_u16_be(&pl[6], max_vel_0p1rpm);
  return send_ack(pl, 8, 0xF1);
}

zdt_status_t ZDT_PosFastAngle_X(int32_t angle_0p1deg)
{
  uint8_t pl[6];
  pl[0] = zdt_get_addr();
  pl[1] = 0xFC;
  zdt_put_u32_be(&pl[2], (uint32_t)angle_0p1deg);
  return send_ack(pl, 6, 0xFC);
}

zdt_status_t ZDT_Stop(uint8_t sync)
{
  uint8_t pl[4] = { zdt_get_addr(), 0xFE, 0x98, sync ? 0x01U : 0x00U };
  return send_ack(pl, 4, 0xFE);
}

zdt_status_t ZDT_SyncStart(void)
{
  uint8_t pl[3] = { 0x00, 0xFF, 0x66 }; /* broadcast */
  return send_ack(pl, 3, 0xFF);
}

#ifndef ZDT_MULTI_TIMEOUT_MS
#define ZDT_MULTI_TIMEOUT_MS 500U
#endif

/* ---- 多电机：00 AA + 子命令串；期望回包功能码与子命令一致 ---- */

/** 校验多机回包：地址可为 0；拒绝参数/格式错状态字节 */
static zdt_status_t multi_check_ack(const uint8_t *resp, uint16_t rlen,
                                    uint8_t expect_func)
{
  zdt_status_t st = zdt_validate_reply(resp, rlen, 0U, expect_func);
  if (st != ZDT_OK)
  {
    return st;
  }
  if (rlen < 4U)
  {
    return ZDT_ERR_FORMAT;
  }
  if (resp[2] == ZDT_ACK_PARAM || resp[2] == ZDT_ACK_FORMAT)
  {
    return ZDT_ERR_NACK;
  }
  if (resp[2] != ZDT_ACK_OK && resp[2] != ZDT_ACK_HOME_LIM &&
      resp[2] != ZDT_ACK_LIM && resp[2] != ZDT_ACK_DONE)
  {
    return ZDT_ERR_NACK;
  }
  return ZDT_OK;
}

/**
 * @brief 组多机原始包：00 AA len_be(2) + subs[] + cs
 * @note 手册 5.3.1：字节长度 = 整帧总字节数（含 00 AA、Len、subs、尾校验）
 * @return 帧长；0=参数错
 */
static uint16_t multi_build_frame(uint8_t *frame, const uint8_t *subs,
                                  uint16_t subs_len)
{
  uint16_t total;
  if (frame == NULL || subs == NULL || subs_len == 0U)
  {
    return 0U;
  }
  /* 00 AA + LenBE(2) + subs + cs */
  total = (uint16_t)(4U + subs_len + 1U);
  if (total > ZDT_TX_BUF_SIZE)
  {
    return 0U;
  }
  frame[0] = 0x00U;
  frame[1] = 0xAAU;
  zdt_put_u16_be(&frame[2], total);
  memcpy(&frame[4], subs, subs_len);
  return zdt_frame_append_checksum(frame, (uint16_t)(4U + subs_len));
}

/**
 * @brief 多机原始包：00 AA len_be(2) + subs[] + cs
 * @param subs 已含各子机地址/功能/参数/子校验的串联载荷
 */
zdt_status_t ZDT_MultiCmd(const uint8_t *subs, uint16_t subs_len,
                          uint8_t expect_func, uint32_t timeout_ms)
{
  uint8_t frame[ZDT_TX_BUF_SIZE];
  uint8_t resp[ZDT_RX_BUF_SIZE];
  uint16_t rlen = 0U;
  uint16_t flen;
  zdt_status_t st;

  flen = multi_build_frame(frame, subs, subs_len);
  if (flen == 0U)
  {
    return ZDT_ERR_PARAM;
  }

  st = zdt_tx_rx_expect(frame, flen, 0U, expect_func, resp, &rlen, timeout_ms);
  if (st != ZDT_OK)
  {
    return st;
  }
  return multi_check_ack(resp, rlen, expect_func);
}

/** 多机包只发不等 ACK（控制主路径） */
static zdt_status_t multi_send_only(const uint8_t *subs, uint16_t subs_len)
{
  uint8_t frame[ZDT_TX_BUF_SIZE];
  uint16_t flen = multi_build_frame(frame, subs, subs_len);
  zdt_status_t st;

  if (flen == 0U)
  {
    return ZDT_ERR_PARAM;
  }
  st = zdt_tx_only(frame, flen);
#if ZDT_SPEED_TEST
  if (st == ZDT_OK)
  {
    ZDT_SpeedTest_OnFrame(frame, flen); /* 抓实际发出的帧（测试用） */
  }
#endif
  return st;
}

/** 地址 1..4 同时使能/失能（每子包 6 字节含校验） */
zdt_status_t ZDT_MultiEnable4(uint8_t en)
{
  uint8_t subs[24];
  uint8_t i;
  uint8_t en_b = en ? 0x01U : 0x00U;
  uint8_t cs = zdt_get_checksum_fixed();
  for (i = 0U; i < 4U; i++)
  {
    uint8_t *p = &subs[(uint16_t)i * 6U];
    p[0] = (uint8_t)(i + 1U);
    p[1] = 0xF3U;
    p[2] = 0xABU;
    p[3] = en_b;
    p[4] = 0x00U; /* sync 立即 */
    p[5] = cs;
  }
  return ZDT_MultiCmd(subs, 24U, 0xF3U, ZDT_MULTI_TIMEOUT_MS);
}

/** 四轮同向同速 Emm 速度；sync=立即，包内同时起步 */
zdt_status_t ZDT_MultiVel_Emm4(uint8_t dir, uint16_t vel_rpm, uint8_t accel)
{
  uint8_t subs[32];
  uint8_t i;
  uint8_t dir_b = dir ? 0x01U : 0x00U;
  uint8_t cs = zdt_get_checksum_fixed();
  if (vel_rpm > 3000U)
  {
    vel_rpm = 3000U;
  }
  for (i = 0U; i < 4U; i++)
  {
    uint8_t *p = &subs[(uint16_t)i * 8U];
    p[0] = (uint8_t)(i + 1U);
    p[1] = 0xF6U;
    p[2] = dir_b;
    zdt_put_u16_be(&p[3], vel_rpm);
    p[5] = accel;
    p[6] = 0x00U; /* sync 立即；多电机包内同时起步 */
    p[7] = cs;
  }
  return ZDT_MultiCmd(subs, 32U, 0xF6U, ZDT_MULTI_TIMEOUT_MS);
}

/** 四轮分速：各 addr/dir/rpm 可不同（底盘麦轮主路径） */
zdt_status_t ZDT_MultiVel_EmmDiff(const uint8_t addr[4], const uint8_t dir[4],
                                  const uint16_t rpm[4], uint8_t accel)
{
  uint8_t subs[32];
  uint8_t i;
  uint8_t cs = zdt_get_checksum_fixed();
  if (addr == NULL || dir == NULL || rpm == NULL)
  {
    return ZDT_ERR_PARAM;
  }
  for (i = 0U; i < 4U; i++)
  {
    uint16_t v = rpm[i];
    uint8_t *p = &subs[(uint16_t)i * 8U];
    if (v > 3000U)
    {
      v = 3000U;
    }
    p[0] = addr[i];
    p[1] = 0xF6U;
    p[2] = dir[i] ? 0x01U : 0x00U;
    zdt_put_u16_be(&p[3], v);
    p[5] = accel;
    p[6] = 0x00U;
    p[7] = cs;
  }
  return ZDT_MultiCmd(subs, 32U, 0xF6U, ZDT_MULTI_TIMEOUT_MS);
}

zdt_status_t ZDT_MultiEnable4_Send(uint8_t en)
{
  uint8_t subs[24];
  uint8_t i;
  uint8_t en_b = en ? 0x01U : 0x00U;
  uint8_t cs = zdt_get_checksum_fixed();
  for (i = 0U; i < 4U; i++)
  {
    uint8_t *p = &subs[(uint16_t)i * 6U];
    p[0] = (uint8_t)(i + 1U);
    p[1] = 0xF3U;
    p[2] = 0xABU;
    p[3] = en_b;
    p[4] = 0x00U;
    p[5] = cs;
  }
  return multi_send_only(subs, 24U);
}

zdt_status_t ZDT_MultiVel_EmmDiff_Send(const uint8_t addr[4], const uint8_t dir[4],
                                       const uint16_t rpm[4], uint8_t accel)
{
  uint8_t subs[32];
  uint8_t i;
  uint8_t cs = zdt_get_checksum_fixed();
  if (addr == NULL || dir == NULL || rpm == NULL)
  {
    return ZDT_ERR_PARAM;
  }
  for (i = 0U; i < 4U; i++)
  {
    uint16_t v = rpm[i];
    uint8_t *p = &subs[(uint16_t)i * 8U];
    if (v > 3000U)
    {
      v = 3000U;
    }
    p[0] = addr[i];
    p[1] = 0xF6U;
    p[2] = dir[i] ? 0x01U : 0x00U;
    zdt_put_u16_be(&p[3], v);
    p[5] = accel;
    p[6] = 0x00U;
    p[7] = cs;
  }
  return multi_send_only(subs, 32U);
}

/** 地址 1..4 同时停止 */
zdt_status_t ZDT_MultiStop4(void)
{
  uint8_t subs[20];
  uint8_t i;
  uint8_t cs = zdt_get_checksum_fixed();
  for (i = 0U; i < 4U; i++)
  {
    uint8_t *p = &subs[(uint16_t)i * 5U];
    p[0] = (uint8_t)(i + 1U);
    p[1] = 0xFEU;
    p[2] = 0x98U;
    p[3] = 0x00U; /* sync 立即 */
    p[4] = cs;
  }
  return ZDT_MultiCmd(subs, 20U, 0xFEU, ZDT_MULTI_TIMEOUT_MS);
}

/* ===================== 5.4 回零相关 ===================== */

zdt_status_t ZDT_SetHomeZero(uint8_t store)
{
  uint8_t pl[4] = { zdt_get_addr(), 0x93, 0x88, store ? 0x01U : 0x00U };
  return send_ack(pl, 4, 0x93);
}

zdt_status_t ZDT_TriggerHome(uint8_t mode, uint8_t sync)
{
  uint8_t pl[4] = { zdt_get_addr(), 0x9A, mode, sync ? 0x01U : 0x00U };
  return send_ack(pl, 4, 0x9A);
}

zdt_status_t ZDT_AbortHome(void)
{
  uint8_t pl[3] = { zdt_get_addr(), 0x9C, 0x48 };
  return send_ack(pl, 3, 0x9C);
}

zdt_status_t ZDT_ReadHomeFlag(uint8_t *flag)
{
  uint8_t pl[2] = { zdt_get_addr(), 0x3B };
  uint8_t resp[ZDT_RX_BUF_SIZE];
  uint16_t rlen = 0U;
  zdt_status_t st = zdt_cmd_raw(pl, 2, resp, &rlen, ZDT_DEFAULT_TIMEOUT_MS);
  if (st != ZDT_OK || flag == NULL || rlen < 4U)
  {
    return (st != ZDT_OK) ? st : ZDT_ERR_FORMAT;
  }
  *flag = resp[2];
  return ZDT_OK;
}

zdt_status_t ZDT_ReadHomeParams(zdt_home_params_t *p)
{
  uint8_t pl[2] = { zdt_get_addr(), 0x22 };
  uint8_t resp[ZDT_RX_BUF_SIZE];
  uint16_t rlen = 0U;
  zdt_status_t st = zdt_cmd_raw(pl, 2, resp, &rlen, ZDT_DEFAULT_TIMEOUT_MS);
  if (st != ZDT_OK || p == NULL || rlen < 18U)
  {
    return (st != ZDT_OK) ? st : ZDT_ERR_FORMAT;
  }
  /* Addr 22 mode dir speed(2) timeout(4) col_rpm(2) col_mA(2) col_ms(2) en cs */
  p->mode = resp[2];
  p->dir = resp[3];
  p->speed_rpm = zdt_get_u16_be(&resp[4]);
  p->timeout_ms = zdt_get_u32_be(&resp[6]);
  p->collide_rpm = zdt_get_u16_be(&resp[10]);
  p->collide_mA = zdt_get_u16_be(&resp[12]);
  p->collide_ms = zdt_get_u16_be(&resp[14]);
  p->power_on_home = resp[16];
  return ZDT_OK;
}

zdt_status_t ZDT_WriteHomeParams(uint8_t store, const zdt_home_params_t *p)
{
  if (p == NULL)
  {
    return ZDT_ERR_PARAM;
  }
  uint8_t pl[19];
  pl[0] = zdt_get_addr();
  pl[1] = 0x4C;
  pl[2] = 0xAE;
  pl[3] = store ? 0x01U : 0x00U;
  pl[4] = p->mode;
  pl[5] = p->dir;
  zdt_put_u16_be(&pl[6], p->speed_rpm);
  zdt_put_u32_be(&pl[8], p->timeout_ms);
  zdt_put_u16_be(&pl[12], p->collide_rpm);
  zdt_put_u16_be(&pl[14], p->collide_mA);
  zdt_put_u16_be(&pl[16], p->collide_ms);
  pl[18] = p->power_on_home;
  return send_ack(pl, 19, 0x4C);
}

/* ===================== 5.5 状态 / 位置 / 版本等读取 ===================== */

/** 通用：校验回包地址/功能码且长度 ≥ min_len */
static zdt_status_t read_check(const uint8_t *resp, uint16_t rlen,
                               uint8_t addr, uint8_t func, uint16_t min_len)
{
  zdt_status_t st = zdt_validate_reply(resp, rlen, addr, func);
  if (st != ZDT_OK)
  {
    return st;
  }
  if (rlen < min_len)
  {
    return ZDT_ERR_FORMAT;
  }
  return ZDT_OK;
}

static zdt_status_t read_u16_cmd(uint8_t func, uint16_t *out)
{
  uint8_t pl[2] = { zdt_get_addr(), func };
  uint8_t resp[ZDT_RX_BUF_SIZE];
  uint16_t rlen = 0U;
  zdt_status_t st = zdt_cmd_raw(pl, 2, resp, &rlen, ZDT_DEFAULT_TIMEOUT_MS);
  if (st != ZDT_OK || out == NULL)
  {
    return (st != ZDT_OK) ? st : ZDT_ERR_PARAM;
  }
  st = read_check(resp, rlen, pl[0], func, 5U);
  if (st != ZDT_OK)
  {
    return st;
  }
  *out = zdt_get_u16_be(&resp[2]);
  return ZDT_OK;
}

static zdt_status_t read_signed_u32_cmd(uint8_t func, int32_t *out)
{
  uint8_t pl[2] = { zdt_get_addr(), func };
  uint8_t resp[ZDT_RX_BUF_SIZE];
  uint16_t rlen = 0U;
  zdt_status_t st = zdt_cmd_raw(pl, 2, resp, &rlen, ZDT_DEFAULT_TIMEOUT_MS);
  if (st != ZDT_OK || out == NULL)
  {
    return (st != ZDT_OK) ? st : ZDT_ERR_PARAM;
  }
  st = read_check(resp, rlen, pl[0], func, 8U);
  if (st != ZDT_OK)
  {
    return st;
  }
  *out = zdt_parse_signed_u32(resp[2], zdt_get_u32_be(&resp[3]));
  return ZDT_OK;
}

zdt_status_t ZDT_SetTimedReport(uint8_t info_func, uint16_t period_ms)
{
  uint8_t pl[6];
  pl[0] = zdt_get_addr();
  pl[1] = 0x11;
  pl[2] = 0x18;
  pl[3] = info_func;
  zdt_put_u16_be(&pl[4], period_ms);
  /* stop may return short ack */
  uint8_t resp[ZDT_RX_BUF_SIZE];
  uint16_t rlen = 0U;
  return zdt_cmd_raw(pl, 6, resp, &rlen, ZDT_DEFAULT_TIMEOUT_MS);
}

zdt_status_t ZDT_ReadVersion(zdt_version_t *v)
{
  uint8_t pl[2] = { zdt_get_addr(), 0x1F };
  uint8_t resp[ZDT_RX_BUF_SIZE];
  uint16_t rlen = 0U;
  zdt_status_t st = zdt_cmd_raw(pl, 2, resp, &rlen, ZDT_DEFAULT_TIMEOUT_MS);
  if (st != ZDT_OK || v == NULL || rlen < 7U)
  {
    return (st != ZDT_OK) ? st : ZDT_ERR_FORMAT;
  }
  v->fw_ver = zdt_get_u16_be(&resp[2]);
  /* V1.03: 7 字节（HW_Series/HW_Type 打包在 [4..5]）
     V2.0.x: 8 字节（HW_Series[4] / HW_Type[5] / HW_Ver[6]） */
  if (rlen >= 8U)
  {
    v->hw_series = resp[4];
    v->hw_type = resp[5];
    v->hw_ver = resp[6];
  }
  else
  {
    uint16_t hw = zdt_get_u16_be(&resp[4]);
    v->hw_series = (uint8_t)((hw >> 12) & 0x0FU);
    v->hw_type = (uint8_t)((hw >> 8) & 0x0FU);
    v->hw_ver = (uint8_t)(hw & 0xFFU);
  }
  return ZDT_OK;
}

zdt_status_t ZDT_ReadPhaseRL(zdt_phase_rl_t *rl)
{
  uint8_t pl[2] = { zdt_get_addr(), 0x20 };
  uint8_t resp[ZDT_RX_BUF_SIZE];
  uint16_t rlen = 0U;
  zdt_status_t st = zdt_cmd_raw(pl, 2, resp, &rlen, ZDT_DEFAULT_TIMEOUT_MS);
  if (st != ZDT_OK || rl == NULL || rlen < 7U)
  {
    return (st != ZDT_OK) ? st : ZDT_ERR_FORMAT;
  }
  rl->phase_R_mohm = zdt_get_u16_be(&resp[2]);
  rl->phase_L_uH = zdt_get_u16_be(&resp[4]);
  return ZDT_OK;
}

zdt_status_t ZDT_ReadBusVoltage_mV(uint16_t *mV) { return read_u16_cmd(0x24, mV); }
zdt_status_t ZDT_ReadBusCurrent_mA(uint16_t *mA) { return read_u16_cmd(0x26, mA); }
zdt_status_t ZDT_ReadPhaseCurrent_mA(uint16_t *mA) { return read_u16_cmd(0x27, mA); }
zdt_status_t ZDT_ReadEncoder(uint16_t *enc) { return read_u16_cmd(0x31, enc); }
zdt_status_t ZDT_ReadInputPulses(int32_t *pulses) { return read_signed_u32_cmd(0x32, pulses); }
zdt_status_t ZDT_ReadTargetPos(int32_t *pos) { return read_signed_u32_cmd(0x33, pos); }
zdt_status_t ZDT_ReadRealtimeTargetPos(int32_t *pos) { return read_signed_u32_cmd(0x34, pos); }

zdt_status_t ZDT_ReadSpeed(int16_t *speed)
{
  uint8_t pl[2] = { zdt_get_addr(), 0x35 };
  uint8_t resp[ZDT_RX_BUF_SIZE];
  uint16_t rlen = 0U;
  zdt_status_t st = zdt_cmd_raw(pl, 2, resp, &rlen, ZDT_DEFAULT_TIMEOUT_MS);
  if (st != ZDT_OK || speed == NULL || rlen < 6U)
  {
    return (st != ZDT_OK) ? st : ZDT_ERR_FORMAT;
  }
  *speed = zdt_parse_signed_u16(resp[2], zdt_get_u16_be(&resp[3]));
  return ZDT_OK;
}

zdt_status_t ZDT_ReadTemp_C(int16_t *temp_c)
{
  uint8_t pl[2] = { zdt_get_addr(), 0x39 };
  uint8_t resp[ZDT_RX_BUF_SIZE];
  uint16_t rlen = 0U;
  zdt_status_t st = zdt_cmd_raw(pl, 2, resp, &rlen, ZDT_DEFAULT_TIMEOUT_MS);
  if (st != ZDT_OK || temp_c == NULL || rlen < 5U)
  {
    return (st != ZDT_OK) ? st : ZDT_ERR_FORMAT;
  }
  /* sign + 1-byte temp in example layout; some returns may be sign+u16 — use byte[3] */
  int16_t t = (int16_t)resp[3];
  if (resp[2] == 0x01U)
  {
    t = (int16_t)(-t);
  }
  *temp_c = t;
  return ZDT_OK;
}

zdt_status_t ZDT_ReadRealtimePos(int32_t *pos) { return read_signed_u32_cmd(0x36, pos); }
zdt_status_t ZDT_ReadPosError(int32_t *err) { return read_signed_u32_cmd(0x37, err); }

zdt_status_t ZDT_ReadStatusFlag(uint8_t *flag)
{
  uint8_t pl[2] = { zdt_get_addr(), 0x3A };
  uint8_t resp[ZDT_RX_BUF_SIZE];
  uint16_t rlen = 0U;
  zdt_status_t st = zdt_cmd_raw(pl, 2, resp, &rlen, ZDT_DEFAULT_TIMEOUT_MS);
  if (st != ZDT_OK || flag == NULL || rlen < 4U)
  {
    return (st != ZDT_OK) ? st : ZDT_ERR_FORMAT;
  }
  *flag = resp[2];
  return ZDT_OK;
}

zdt_status_t ZDT_ReadHomeAndStatus(uint8_t *home_flag, uint8_t *status_flag)
{
  uint8_t pl[2] = { zdt_get_addr(), 0x3C };
  uint8_t resp[ZDT_RX_BUF_SIZE];
  uint16_t rlen = 0U;
  zdt_status_t st = zdt_cmd_raw(pl, 2, resp, &rlen, ZDT_DEFAULT_TIMEOUT_MS);
  if (st != ZDT_OK || home_flag == NULL || status_flag == NULL || rlen < 5U)
  {
    return (st != ZDT_OK) ? st : ZDT_ERR_FORMAT;
  }
  *home_flag = resp[2];
  *status_flag = resp[3];
  return ZDT_OK;
}

zdt_status_t ZDT_ReadPinIO(uint8_t *io)
{
  uint8_t pl[2] = { zdt_get_addr(), 0x3D };
  uint8_t resp[ZDT_RX_BUF_SIZE];
  uint16_t rlen = 0U;
  zdt_status_t st = zdt_cmd_raw(pl, 2, resp, &rlen, ZDT_DEFAULT_TIMEOUT_MS);
  if (st != ZDT_OK || io == NULL || rlen < 4U)
  {
    return (st != ZDT_OK) ? st : ZDT_ERR_FORMAT;
  }
  *io = resp[2];
  return ZDT_OK;
}

zdt_status_t ZDT_ReadBattery_mV(uint16_t *mV) { return read_u16_cmd(0x38, mV); }

/* ===================== 5.6 参数读写 ===================== */

zdt_status_t ZDT_SetMotorId(uint8_t store, uint8_t new_id)
{
  uint8_t pl[5] = { zdt_get_addr(), 0xAE, 0x4B, store ? 0x01U : 0x00U, new_id };
  zdt_status_t st = send_ack(pl, 5, 0xAE);
  if (st == ZDT_OK && store && new_id != 0U)
  {
    zdt_set_addr(new_id);
  }
  return st;
}

zdt_status_t ZDT_SetMicrostep(uint8_t store, uint8_t subdiv)
{
  uint8_t pl[5] = { zdt_get_addr(), 0x84, 0x8A, store ? 0x01U : 0x00U, subdiv };
  return send_ack(pl, 5, 0x84);
}

zdt_status_t ZDT_SetPowerDownFlag(uint8_t flag)
{
  uint8_t pl[3] = { zdt_get_addr(), 0x50, flag ? 0x01U : 0x00U };
  return send_ack(pl, 3, 0x50);
}

zdt_status_t ZDT_ReadOptionFlags(uint8_t *flags)
{
  uint8_t pl[2] = { zdt_get_addr(), 0x1A };
  uint8_t resp[ZDT_RX_BUF_SIZE];
  uint16_t rlen = 0U;
  zdt_status_t st = zdt_cmd_raw(pl, 2, resp, &rlen, ZDT_DEFAULT_TIMEOUT_MS);
  if (st != ZDT_OK || flags == NULL || rlen < 4U)
  {
    return (st != ZDT_OK) ? st : ZDT_ERR_FORMAT;
  }
  *flags = resp[2];
  return ZDT_OK;
}

zdt_status_t ZDT_SetMotorType(uint8_t store, uint8_t type_code)
{
  uint8_t pl[5] = { zdt_get_addr(), 0xD7, 0x35, store ? 0x01U : 0x00U, type_code };
  return send_ack(pl, 5, 0xD7);
}

zdt_status_t ZDT_SetFirmwareType(uint8_t store, uint8_t type)
{
  uint8_t pl[5] = { zdt_get_addr(), 0xD5, 0x69, store ? 0x01U : 0x00U, type };
  return send_ack(pl, 5, 0xD5);
}

zdt_status_t ZDT_SetCtrlMode(uint8_t store, uint8_t mode)
{
  uint8_t pl[5] = { zdt_get_addr(), 0x46, 0x69, store ? 0x01U : 0x00U, mode };
  return send_ack(pl, 5, 0x46);
}

zdt_status_t ZDT_SetPositiveDir(uint8_t store, uint8_t dir)
{
  uint8_t pl[5] = { zdt_get_addr(), 0xD4, 0x60, store ? 0x01U : 0x00U, dir };
  return send_ack(pl, 5, 0xD4);
}

zdt_status_t ZDT_SetKeyLock(uint8_t store, uint8_t lock)
{
  uint8_t pl[5] = { zdt_get_addr(), 0xD0, 0xB3, store ? 0x01U : 0x00U, lock };
  return send_ack(pl, 5, 0xD0);
}

zdt_status_t ZDT_SetScale10x(uint8_t store, uint8_t enable)
{
  uint8_t pl[5] = { zdt_get_addr(), 0x4F, 0x71, store ? 0x01U : 0x00U, enable };
  return send_ack(pl, 5, 0x4F);
}

zdt_status_t ZDT_SetOpenLoopCurrent_mA(uint8_t store, uint16_t mA)
{
  uint8_t pl[6];
  pl[0] = zdt_get_addr();
  pl[1] = 0x44;
  pl[2] = 0x33;
  pl[3] = store ? 0x01U : 0x00U;
  zdt_put_u16_be(&pl[4], mA);
  return send_ack(pl, 6, 0x44);
}

zdt_status_t ZDT_SetClosedLoopMaxCurrent_mA(uint8_t store, uint16_t mA)
{
  uint8_t pl[6];
  pl[0] = zdt_get_addr();
  pl[1] = 0x45;
  pl[2] = 0x66;
  pl[3] = store ? 0x01U : 0x00U;
  zdt_put_u16_be(&pl[4], mA);
  return send_ack(pl, 6, 0x45);
}

zdt_status_t ZDT_ReadPID_X(zdt_pid_x_t *pid)
{
  uint8_t pl[2] = { zdt_get_addr(), 0x21 };
  uint8_t resp[ZDT_RX_BUF_SIZE];
  uint16_t rlen = 0U;
  zdt_status_t st = zdt_cmd_raw(pl, 2, resp, &rlen, ZDT_DEFAULT_TIMEOUT_MS);
  if (st != ZDT_OK || pid == NULL || rlen < 19U)
  {
    return (st != ZDT_OK) ? st : ZDT_ERR_FORMAT;
  }
  pid->pTkp = zdt_get_u32_be(&resp[2]);
  pid->pBkp = zdt_get_u32_be(&resp[6]);
  pid->vkp = zdt_get_u32_be(&resp[10]);
  pid->vki = zdt_get_u32_be(&resp[14]);
  return ZDT_OK;
}

zdt_status_t ZDT_WritePID_X(uint8_t store, const zdt_pid_x_t *pid)
{
  if (pid == NULL)
  {
    return ZDT_ERR_PARAM;
  }
  uint8_t pl[20];
  pl[0] = zdt_get_addr();
  pl[1] = 0x4A;
  pl[2] = 0xC3;
  pl[3] = store ? 0x01U : 0x00U;
  zdt_put_u32_be(&pl[4], pid->pTkp);
  zdt_put_u32_be(&pl[8], pid->pBkp);
  zdt_put_u32_be(&pl[12], pid->vkp);
  zdt_put_u32_be(&pl[16], pid->vki);
  return send_ack(pl, 20, 0x4A);
}

zdt_status_t ZDT_ReadPID_Emm(zdt_pid_emm_t *pid)
{
  uint8_t pl[2] = { zdt_get_addr(), 0x21 };
  uint8_t resp[ZDT_RX_BUF_SIZE];
  uint16_t rlen = 0U;
  zdt_status_t st = zdt_cmd_raw(pl, 2, resp, &rlen, ZDT_DEFAULT_TIMEOUT_MS);
  if (st != ZDT_OK || pid == NULL || rlen < 15U)
  {
    return (st != ZDT_OK) ? st : ZDT_ERR_FORMAT;
  }
  pid->kp = zdt_get_u32_be(&resp[2]);
  pid->ki = zdt_get_u32_be(&resp[6]);
  pid->kd = zdt_get_u32_be(&resp[10]);
  return ZDT_OK;
}

zdt_status_t ZDT_WritePID_Emm(uint8_t store, const zdt_pid_emm_t *pid)
{
  if (pid == NULL)
  {
    return ZDT_ERR_PARAM;
  }
  uint8_t pl[16];
  pl[0] = zdt_get_addr();
  pl[1] = 0x4A;
  pl[2] = 0xC3;
  pl[3] = store ? 0x01U : 0x00U;
  zdt_put_u32_be(&pl[4], pid->kp);
  zdt_put_u32_be(&pl[8], pid->ki);
  zdt_put_u32_be(&pl[12], pid->kd);
  return send_ack(pl, 16, 0x4A);
}
