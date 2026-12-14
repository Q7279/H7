/**
 * @file zdt_bus_test.c
 * @brief ZDT 总线联调：4 地址版本探测（默认）+ 单电机动作测试（可选）
 */
#include "zdt_bus_test.h"

#include "dbg.h"
#include "usart.h"
#include "zdt_cmd.h"

/**
 * @brief 4 地址版本探测：地址 1..4 依次发 0x1F，打印固件/硬件版本与应答长度
 * @note V1.0.3 应答 7 字节，V2.x 应答 8 字节；解析在 ZDT_ReadVersion 内兼容
 *       同时把结果存到 g_zdt_scan[]，串口不方便时可用 SWD 直接读
 */

/** 每地址扫描结果（每项 4 个字，便于 SWD mdw 读） */
typedef struct {
  uint32_t status; /* zdt_status_t：0=OK */
  uint32_t fw;     /* fw_ver 低 16 位 */
  uint32_t hw;     /* hw_series<<16 | hw_type<<8 | hw_ver */
  uint32_t rx_len; /* 该地址上次应答长度（7=V1.0.3，8=V2.x） */
} zdt_scan_evt_t;

volatile zdt_scan_evt_t g_zdt_scan[4];
volatile uint32_t g_zdt_scan_done;

void ZDT_BusScan_Run(void)
{
  uint8_t pass;
  uint8_t addr;
  zdt_version_t v;

  zdt_set_firmware(ZDT_FW_EMM);
  zdt_set_checksum_fixed(0x6BU);
  g_zdt_scan_done = 0U;

  /* 电机上电启动比 MCU 慢：先等 1 s，再扫两轮，后一轮覆盖前一轮 */
  HAL_Delay(1000U);

  for (pass = 0U; pass < 2U; pass++)
  {
    DBG_Print("\r\nZDT scan A1..A4 (0x1F)\r\n");
    for (addr = 1U; addr <= 4U; addr++)
    {
      zdt_status_t st;

      v = (zdt_version_t){0};
      zdt_set_addr(addr);
      st = ZDT_ReadVersion(&v);

      g_zdt_scan[addr - 1U].status = (uint32_t)st;
      g_zdt_scan[addr - 1U].fw = (uint32_t)v.fw_ver;
      g_zdt_scan[addr - 1U].hw = ((uint32_t)v.hw_series << 16) |
                                 ((uint32_t)v.hw_type << 8) |
                                 (uint32_t)v.hw_ver;
      g_zdt_scan[addr - 1U].rx_len = (uint32_t)uart1_rx_len;

      if (st != ZDT_OK)
      {
        DBG_Printf("A%u FAIL st=%d last=%02X rx_len=%u\r\n", (unsigned)addr, (int)st,
                   (unsigned)zdt_get_last_ack(), (unsigned)uart1_rx_len);
      }
      else
      {
        DBG_Printf("A%u OK fw=%u.%u.%u hw=%X/%X/%X rx_len=%u\r\n", (unsigned)addr,
                   (unsigned)(v.fw_ver / 100U), (unsigned)((v.fw_ver / 10U) % 10U),
                   (unsigned)(v.fw_ver % 10U), (unsigned)v.hw_series,
                   (unsigned)v.hw_type, (unsigned)v.hw_ver, (unsigned)uart1_rx_len);
      }
      HAL_Delay(60U);
    }
  }
  zdt_set_addr(2U);
  g_zdt_scan_done = 1U;
  DBG_Print("ZDT scan done\r\n");
}

static void show_fail(const char *msg)
{
  DBG_Printf("ZDT %s\r\n", msg);
  (void)ZDT_Stop(0U);
}

void ZDT_BusTest_Run(void)
{
  zdt_version_t ver;
  zdt_status_t st;

  zdt_set_firmware(ZDT_FW_EMM);
  zdt_set_checksum_fixed(0x6BU);
  zdt_set_addr(2U);

  DBG_Print("A2 PING...\r\n");
  st = ZDT_ReadVersion(&ver);
  if (st != ZDT_OK)
  {
    uint32_t ok = 0U;
    uint32_t nack = 0U;
    ZDT_CommStats_Get(&ok, &nack);
    DBG_Printf("A2 PING FAIL st=%d last=%02X rx_flag=%u rx_len=%u ok=%lu nack=%lu\r\n",
               (int)st, zdt_get_last_ack(), (unsigned)uart1_rx_flag,
               (unsigned)uart1_rx_len, (unsigned long)ok, (unsigned long)nack);
    show_fail("A2 PING FAIL");
    return;
  }
  DBG_Print("A2 PING OK\r\n");
  HAL_Delay(300U);

  DBG_Print("A2 EN...\r\n");
  st = ZDT_Enable(1U, 0U);
  if (st != ZDT_OK)
  {
    show_fail("A2 EN FAIL");
    return;
  }
  DBG_Print("A2 EN OK\r\n");
  HAL_Delay(300U);

  DBG_Print("A2 VEL 60...\r\n");
  st = ZDT_Vel_Emm(0U, 60U, 10U, 0U);
  if (st != ZDT_OK)
  {
    show_fail("A2 VEL FAIL");
    return;
  }
  DBG_Print("A2 VEL OK\r\n");
  HAL_Delay(2000U);

  DBG_Print("A2 STOP...\r\n");
  st = ZDT_Stop(0U);
  if (st != ZDT_OK)
  {
    show_fail("A2 STOP FAIL");
    return;
  }
  DBG_Print("A2 MOTOR OK\r\n");
  (void)ver;
}
