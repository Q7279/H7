/**
 * @file quanliucheng_host_test.c
 * @brief 全流程状态机主机仿真：桩掉 HAL/电机/视觉，直接编译 quanliucheng.c 跑两轮
 *
 * 编译（工程根目录）：
 *   gcc -std=c99 -Wall -Wextra -I tests/sim/stub -I App/Jixiebi \
 *       tests/sim/quanliucheng_host_test.c App/Jixiebi/quanliucheng.c -o qlc_sim.exe
 *
 * 说明：
 *  - 20+ / 90+ 状态是 quanliucheng.c 的真代码在跑。
 *  - 19→2…17（取物段）仍属 main.c，这里用"桩"按老状态链推进，只为验证段边界，
 *    不代表 main.c 的取物逻辑被仿真覆盖。
 *  - 假时间每帧 +10ms，电机/夹爪/转盘/视觉均即时完成，用来验证状态迁移与两轮推进。
 */
#include <stdio.h>
#include <stdint.h>
#include <string.h>

#include "quanliucheng.h"
#include "zdt_gan.h"
#include "jiazhua.h"
#include "zhuangpan.h"

volatile uint8_t ceshi_zhuangtai = 0U;
volatile float   ceshi_du  = 0.0f;
volatile float   ceshi_mm  = 0.0f;
volatile float   ceshi_42  = 0.0f;
volatile float   cfg_siqu  = 7.0f;
volatile float   cfg_gao_siqu = 12.0f;
volatile float   cfg_die_siqu = 10.0f;

GAN_YD gan_yd[2];
ZDT_JS zdt;
ZDT_JS zdt42;

static uint32_t s_tick = 0U;
uint32_t HAL_GetTick(void) { return s_tick; }

/* ===== 机械臂/底盘桩 ===== */
uint8_t gan_mingling(uint8_t zhou, float mubiao_mm)
{
  gan_yd[zhou].xian_mm = mubiao_mm;  /* 记录目标位，模拟即时到位 */
  gan_yd[zhou].mang = 0U;
  return 0U;
}
void gan_she_sudu(uint8_t zhou, uint32_t rpm) { (void)zhou; (void)rpm; }

void    jiazhua_zhangkai(void) {}
void    jiazhua_hebi(void) {}
uint8_t jiazhua_mang(void) { return 0U; }

void    Zhuangpan_Goto(uint8_t cao) { printf("        [zp] Goto %u\n", (unsigned)cao); }
void    Zhuangpan_Home(void)        { printf("        [zp] Home\n"); }
uint8_t Zhuangpan_Mang(void) { return 0U; }

/* 底盘薄接口桩：只记录目标角，立即到位 */
void    jixiebi_zhuan(float du, uint8_t kua) { (void)kua; ceshi_du = du; }
void    jixiebi_su_kua(uint8_t kua) { (void)kua; }
uint8_t jixiebi_dao_wei(void) { return 1U; }

/* 视觉对准桩：每次重置后第 1 帧未对准、第 2 帧对准，模拟两拍收敛 */
static uint8_t s_duiz_fa = 0U;
uint8_t jd_gen_sui(uint8_t cat, uint8_t gao, float siqu_px)
{
  (void)cat; (void)gao; (void)siqu_px;
  s_duiz_fa++;
  return (uint8_t)((s_duiz_fa >= 2U) ? 1U : 0U);
}
void jd_gen_sui_chongzhi(void) { s_duiz_fa = 0U; }

/* ===== main.c 取物段桩（只为推进段边界） ===== */
static uint8_t s_jian = 0U;
static void zhuaqu_zhuang(volatile uint8_t *zt)
{
  switch (*zt)
  {
    case 19U: s_jian = 0U; *zt = 2U; break;      /* 取物入口 */
    case 2U: case 3U: case 4U: *zt = (uint8_t)(*zt + 1U); break;
    case 5U:  *zt = 24U; break;                  /* 视觉跟随完成 -> 降深闭合 */
    case 24U: *zt = 7U;  break;
    case 7U: case 8U: case 9U: case 10U: *zt = (uint8_t)(*zt + 1U); break;
    case 11U:                                    /* 判断三件 */
      s_jian++;
      *zt = (s_jian >= 3U) ? 16U : 12U;
      break;
    case 12U: case 13U: *zt = (uint8_t)(*zt + 1U); break;
    case 14U: *zt = 2U; break;                   /* 下一件 */
    case 16U: *zt = 17U; break;
    case 17U: *zt = 99U; break;                  /* 取物段结束 */
    default: break;
  }
}

int main(void)
{
  memset(gan_yd, 0, sizeof(gan_yd));
  gan_yd[0].yuan_dian_youxiao = 1U;
  gan_yd[1].yuan_dian_youxiao = 1U;
  zdt.yuan_dian_youxiao = 1U;
  zdt42.yuan_dian_youxiao = 1U;

  printf("=== 全流程主机仿真开始 ===\n");
  uint8_t ben;
  int ting = 0;
  int i;
  for (i = 0; i < 400000; i++)
  {
    s_tick += 10U;
    ben = ceshi_zhuangtai;
    uint8_t ban = quanliucheng_poll();
    if (ban == 0U) { zhuaqu_zhuang(&ceshi_zhuangtai); }
    if (ceshi_zhuangtai != ben)
    {
      printf("帧%6d  %3u -> %3u   42=%.1f 28=%.1f du=%.1f\n",
             i, (unsigned)ben, (unsigned)ceshi_zhuangtai,
             (double)gan_yd[1].xian_mm, (double)gan_yd[0].xian_mm,
             (double)ceshi_du);
      ting = 0;
    }
    if (ceshi_zhuangtai == 99U) { ting++; if (ting > 30) { break; } }
  }
  printf("=== 结束：帧=%d 状态=%u 假时间=%.1f s ===\n",
         i, (unsigned)ceshi_zhuangtai, (double)s_tick / 1000.0);
  return (ceshi_zhuangtai == 99U) ? 0 : 1;
}
