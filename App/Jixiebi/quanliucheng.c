/**
 * @file quanliucheng.c
 * @brief 机械臂全流程状态机：两轮各 11 段，全程非阻塞自动推进
 *
 * 阶段序列（每轮）：
 *   初始 → 准备 → 取物 → 初始 → 准备 → 识别 → 放置 → 放回 → 初始 → 暂存 → 初始
 * 阶段完成置 ceshi_zhuangtai=99，jd_tiao_du() 推进下一段；两轮跑完停在 99。
 *
 * 分工：本文件只管 20 以上、90 以上的状态；0~19（老取物段 + 取物入口）仍由 main.c 执行。
 * 底盘斜坡变量归 main.c，这里一律经 jixiebi_* 薄接口操作，不直接碰 s_du_*。
 */
#include "quanliucheng.h"

#include "main.h"
#include "zdt_gan.h"
#include "jiazhua.h"
#include "zhuangpan.h"
#include "dbg.h"

/* main.c 定义的全局运行状态 */
extern volatile uint8_t ceshi_zhuangtai;
extern volatile float   ceshi_du;
extern volatile float   ceshi_mm;
extern volatile float   ceshi_42;
extern volatile float   cfg_siqu;
extern volatile float   cfg_die_siqu;   /* 叠放对准死区 px，串口 w 可改 */
extern volatile float   cfg_gao_siqu;   /* 高位对准死区 px，串口 t 可改 */

typedef struct { float du; float mm; } JD_WZ;

/* ===== 阶段序列表：1初始 2准备 3取物 4识别 5放置 6暂存 7放回 ===== */
#define JD_XU_SHU 11U
static const uint8_t s_jd_xu[JD_XU_SHU] = { 1U, 2U, 3U, 1U, 2U, 4U, 5U, 7U, 1U, 6U, 1U };
static uint8_t  s_jd_qi = 0U;        /* 序列表下标 */
static uint8_t  s_lun   = 1U;        /* 第几轮 1/2 */
static uint8_t  s_liucheng_qi = 0U;  /* 全流程是否已初始化 */

static JD_WZ    s_tubiao[3];         /* 粗加工区图标位置（识别阶段写） */
static JD_WZ    s_zancun[3];         /* 暂存区图标位置（第一轮暂存开头写） */

/* 各轮放置环号：与自己那一轮的粗加工区同环（第一轮=段2，第二轮=段4，当前写死） */
static const uint8_t s_fang_biao[3]  = { 2U, 1U, 3U };   /* 第一轮：槽 A/B/C -> 图标 2/1/3 */
static const uint8_t s_fang_biao2[3] = { 3U, 2U, 1U };   /* 第二轮 */
/* 第一轮颜色顺序（视觉类别），须与 main.c 的 cs_yanse_xu 一致；用于查第二轮叠放目标颜色 */
static const uint8_t s_fang_yan[3] = { 5U, 2U, 0U };
/* 图标名义角（识别粗定位目标） */
static const float   s_tubiao_du[3] = { JD_TUBIAO1, JD_TUBIAO2, JD_TUBIAO3 };
/* 转盘抓件槽序：A=槽1 B=槽2 C=槽0 */
static const uint8_t s_cao_xu[3]    = { 0U, 1U, 2U };  /* 件i->槽i：槽0/槽1/槽2 单向 +120，回零回槽1(0度) */

/* 本轮第 i 件的环号表下标 0~2（粗加工区与暂存区同环） */
static uint8_t jd_ben_lun_biao(uint8_t i)
{
  return (uint8_t)(((s_lun == 1U) ? s_fang_biao[i] : s_fang_biao2[i]) - 1U);
}

/* 第二轮第 i 件要叠的那一环上，第一层物体的颜色（视觉对准目标） */
static uint8_t jd_die_yan(uint8_t i)
{
  uint8_t r = s_fang_biao2[i];
  uint8_t k;
  for (k = 0U; k < 3U; k++)
  {
    if (s_fang_biao[k] == r) { return s_fang_yan[k]; }
  }
  return s_fang_yan[i];
}

/* ===== 阶段内通用子步（识别/放置/暂存复用，三者不同时运行） ===== */
static uint8_t  jd_i        = 0U;    /* 当前件序号 0~2 */
static uint8_t  jd_biao_shi = 0U;    /* 0=识别写 s_tubiao，1=识别写 s_zancun */
static uint8_t  jd_hui      = 0U;    /* 识别结束后的回跳状态 */
static uint8_t  jd_jian_cat = 0U;    /* 本图标识别用的视觉类别（第一轮 NUM，第二轮下层颜色） */
static uint32_t jd_t0       = 0U;    /* 子步起始时刻 */

/* 轴/底盘是否都停稳：42/28 闭环步进不忙 + 底盘斜坡走完 + 稳定 300ms */
static uint8_t jd_ting_wen(uint32_t t0)
{
  return (uint8_t)(((gan_yd[GAN_ZHOU_42].mang == 0U) &&
                    (gan_yd[GAN_ZHOU_28].mang == 0U) &&
                    (jixiebi_dao_wei() != 0U) &&
                    ((HAL_GetTick() - t0) >= JD_WEN_MS)) ? 1U : 0U);
}

/* 阶段停顿：返回 1 表示停够时间，可以把阶段交出去 */
static uint8_t  s_qi_dong   = 0U;   /* 上电第一对（初始->准备->取物）不延时 */
static uint8_t  s_dun_zhong = 0U;   /* 正在停顿 */
static uint32_t s_dun_t0    = 0U;

static uint8_t jd_dun_wan(void)
{
  if (s_dun_zhong == 0U)
  {
    s_dun_zhong = 1U;
    s_dun_t0    = HAL_GetTick();
    DBG_Printf("[jd] dun 5s\r\n");
    return 0U;
  }
  if ((HAL_GetTick() - s_dun_t0) >= JD_DUN_MS)
  {
    s_dun_zhong = 0U;
    return 1U;
  }
  return 0U;
}

/* 阶段调度：99 时推进到下一阶段；两轮跑完停住 */
static void jd_tiao_du(void)
{
  uint8_t jd;
  if (s_jd_qi >= JD_XU_SHU)
  {
    if (s_lun >= 2U) { return; }     /* 两轮跑完，保持 99 停住 */
    s_lun++;
    s_jd_qi = 0U;
  }
  jd = s_jd_xu[s_jd_qi];
  s_jd_qi++;
  DBG_Printf("[jd] lun=%d qi=%d jd=%d\r\n", (int)s_lun, (int)(s_jd_qi - 1U), (int)jd);
  switch (jd)
  {
    case 1U: ceshi_zhuangtai = 90U; break;   /* 初始 */
    case 2U: ceshi_zhuangtai = 92U; break;   /* 准备 */
    case 3U: ceshi_zhuangtai = 19U; break;   /* 取物入口 */
    case 4U: jd_biao_shi = 0U; jd_hui = JD_ZT_WAN; ceshi_zhuangtai = 20U; break;   /* 识别 */
    case 5U: ceshi_zhuangtai = 30U; break;   /* 放置 */
    case 6U: ceshi_zhuangtai = 40U; break;   /* 暂存 */
    case 7U: ceshi_zhuangtai = 60U; break;   /* 放回 */
    default: break;
  }
}

uint8_t quanliucheng_poll(void)
{
  /* 首次进入：置 99，让调度器从阶段1(初始)开始 */
  if (s_liucheng_qi == 0U)
  {
    s_liucheng_qi = 1U;
    s_jd_qi = 0U;
    s_lun = 1U;
    ceshi_zhuangtai = JD_ZT_WAN;
  }

  /* 当前阶段完成时推进到下一阶段 */
  if (ceshi_zhuangtai == JD_ZT_WAN)
  {
    jd_tiao_du();
    if (ceshi_zhuangtai == JD_ZT_WAN) { return 1U; }   /* 两轮跑完，停住 */
  }

  switch (ceshi_zhuangtai)
  {
    case 20U:  /* 识别入口 */
      jd_i = 0U;
      ceshi_zhuangtai = 21U;
      break;

    case 21U:  /* 转向识别起点，42/28 抬到 0；夹爪张开 60 度让镜头看全 */
      ceshi_mm = 0.0f;
      ceshi_42 = 0.0f;
      gan_she_sudu(GAN_ZHOU_28, JD_NUM_28_SU);   /* 先设速度再下令：回零这条不再按默认 150RPM 冲 */
      gan_she_js(GAN_ZHOU_28, JD_NUM_28_JS);     /* 加速度档降到 60，起步/刹车更柔 */
      (void)gan_mingling(GAN_ZHOU_28, 0.0f);
      (void)gan_mingling(GAN_ZHOU_42, 0.0f);
      jd_jian_cat = (uint8_t)(6U + jd_i);   /* 两轮一致：都按摄像头识别 NUM 图标 */
      jd_she_jin_mo(0U);
      if (s_lun == 2U)
      {
        /* 第二轮同一批图标，直接用第一轮实测到的角度起步，少一次大摆 */
        jixiebi_zhuan(s_tubiao[jd_i].du, 0U);
      }
      else
      {
        jixiebi_zhuan(s_tubiao_du[jd_i], 1U);
      }
      jiazhua_zhangkai();                       /* 识别时张开 55 度，夹爪不挡镜头 */
      jd_gen_sui_chongzhi();
      jd_t0 = HAL_GetTick();
      DBG_Printf("[jd] shi bie %d cat=%d lun=%d\r\n",
                 (int)jd_i, (int)jd_jian_cat, (int)s_lun);
      ceshi_zhuangtai = 22U;
      break;

    case 22U:  /* 等 42/28 归零 + 底盘到位 */
      if (jd_ting_wen(jd_t0))
      {
        jixiebi_su_kua(0U);
        jd_t0 = HAL_GetTick();
        ceshi_zhuangtai = 23U;
      }
      break;

    case 23U:  /* 高位粗定位（图标 NUM） */
      if (jd_gen_sui(jd_jian_cat, 1U, cfg_gao_siqu))
      {
        ceshi_42 = JD_GAO_BIAO_KAN;
        gan_she_sudu(GAN_ZHOU_28, CS_28_SU_DI);
        (void)gan_mingling(GAN_ZHOU_42, JD_GAO_BIAO_KAN);
        jd_gen_sui_chongzhi();
        jd_t0 = HAL_GetTick();
        ceshi_zhuangtai = 25U;
      }
      break;

    case 25U:  /* 等 42 降到精定位高度 */
      if ((gan_yd[GAN_ZHOU_42].mang == 0U) && ((HAL_GetTick() - jd_t0) >= JD_WEN_MS))
      {
        jd_t0 = HAL_GetTick();
        ceshi_zhuangtai = 26U;
      }
      break;

    case 26U:  /* 低位精定位 -> 记录位置 -> 抬升 */
      if (jd_gen_sui(jd_jian_cat, 0U, cfg_siqu))
      {
        if (jd_biao_shi == 0U)
        {
          s_tubiao[jd_i].du = ceshi_du;
          s_tubiao[jd_i].mm = ceshi_mm;
        }
        else
        {
          s_zancun[jd_i].du = ceshi_du;
          s_zancun[jd_i].mm = ceshi_mm;
        }
        DBG_Printf("[jd] shi bie %d wan du=%d mm=%d\r\n",
                   (int)jd_i, (int)ceshi_du, (int)ceshi_mm);
        ceshi_42 = 0.0f;
        ceshi_mm = 0.0f;
        (void)gan_mingling(GAN_ZHOU_42, 0.0f);
        (void)gan_mingling(GAN_ZHOU_28, 0.0f);
        jd_t0 = HAL_GetTick();
        ceshi_zhuangtai = 27U;
      }
      break;

    case 27U:  /* 等抬升回零 -> 下一图标 / 回跳 */
      if (jd_ting_wen(jd_t0))
      {
        jd_i++;
        if (jd_i < 3U) { ceshi_zhuangtai = 21U; }
        else
        {
          jd_i = 0U;
          jiazhua_zhangkai();   /* 识别结束恢复常规张开角 */
          gan_she_js(GAN_ZHOU_28, 0U);   /* 加速度档恢复默认 */
          jd_she_jin_mo(0U);
          ceshi_zhuangtai = jd_hui;
        }
      }
      break;

    case 29U:  /* 放置：等回零 -> 下一件 / 完成 */
      if (jd_ting_wen(jd_t0))
      {
        if (jd_i < 3U) { ceshi_zhuangtai = 31U; }
        else           { ceshi_zhuangtai = JD_ZT_WAN; }
      }
      break;

    case 30U:  /* 放置入口 */
      jd_i = 0U;
      ceshi_zhuangtai = 31U;
      break;

    case 31U:  /* 底盘到转盘上方；槽位由上一件的状态36提前转好 */
      if (jd_i == 0U) { Zhuangpan_Goto(s_cao_xu[0]); }   /* 首件兜底：0度接A */
      jixiebi_zhuan(JD_DP_CAO, 1U);
      jd_t0 = HAL_GetTick();
      DBG_Printf("[jd] fang %d cao=%d\r\n", (int)jd_i, (int)s_cao_xu[jd_i]);
      ceshi_zhuangtai = 32U;
      break;

    case 32U:  /* 等转盘+底盘到位 -> 42/28 到抓件位 */
      if ((Zhuangpan_Mang() == 0U) && jd_ting_wen(jd_t0))
      {
        ceshi_42 = JD_GAO_ZHUACAO;
        ceshi_mm = 10.0f;
        (void)gan_mingling(GAN_ZHOU_28, 10.0f);
        (void)gan_mingling(GAN_ZHOU_42, JD_GAO_ZHUACAO);
        jd_t0 = HAL_GetTick();
        ceshi_zhuangtai = 33U;
      }
      break;

    case 33U:  /* 等 42/28 到位 -> 夹爪闭合 */
      if (jd_ting_wen(jd_t0))
      {
        jiazhua_hebi();
        jd_t0 = HAL_GetTick();
        ceshi_zhuangtai = 34U;
      }
      break;

    case 34U:  /* 等闭合 -> 42/28 回零 */
      if ((jiazhua_mang() == 0U) && ((HAL_GetTick() - jd_t0) >= JD_WEN_MS))
      {
        ceshi_42 = 0.0f;
        ceshi_mm = 0.0f;
        (void)gan_mingling(GAN_ZHOU_42, 0.0f);
        (void)gan_mingling(GAN_ZHOU_28, 0.0f);
        jd_t0 = HAL_GetTick();
        ceshi_zhuangtai = 35U;
      }
      break;

    case 35U:  /* 等回零 -> 底盘转到目标图标角 */
      if (jd_ting_wen(jd_t0))
      {
        jixiebi_zhuan(s_tubiao[jd_ben_lun_biao(jd_i)].du, 1U);
        jd_t0 = HAL_GetTick();
        DBG_Printf("[jd] fang %d -> biao %d du=%d\r\n",
                   (int)jd_i, (int)jd_ben_lun_biao(jd_i),
                   (int)s_tubiao[jd_ben_lun_biao(jd_i)].du);
        ceshi_zhuangtai = 36U;
      }
      break;

    case 36U:  /* 等底盘到位（已离开转盘）-> 转盘进位 -> 28 回放 */
      if (jd_ting_wen(jd_t0))
      {
        if ((jd_i + 1U) < 3U) { Zhuangpan_Goto(s_cao_xu[jd_i + 1U]); }  /* 下一件提前就位 */
        else                 { Zhuangpan_Home(); }                    /* 3件取完回零接A */
        ceshi_mm = s_tubiao[jd_ben_lun_biao(jd_i)].mm;
        (void)gan_mingling(GAN_ZHOU_28, s_tubiao[jd_ben_lun_biao(jd_i)].mm);
        jd_t0 = HAL_GetTick();
        ceshi_zhuangtai = 37U;
      }
      break;

    case 37U:  /* 等 28 到位 -> 42 降到放置高度 */
      if (jd_ting_wen(jd_t0))
      {
        ceshi_42 = JD_GAO_FANG;
        (void)gan_mingling(GAN_ZHOU_42, JD_GAO_FANG);
        jd_t0 = HAL_GetTick();
        ceshi_zhuangtai = 38U;
      }
      break;

    case 38U:  /* 等 42 到位 -> 张开 */
      if (jd_ting_wen(jd_t0))
      {
        jiazhua_zhangkai();
        jd_t0 = HAL_GetTick();
        ceshi_zhuangtai = 39U;
      }
      break;

    case 39U:  /* 等张开 -> 42/28 回零 */
      if ((jiazhua_mang() == 0U) && ((HAL_GetTick() - jd_t0) >= JD_WEN_MS))
      {
        ceshi_42 = 0.0f;
        ceshi_mm = 0.0f;
        (void)gan_mingling(GAN_ZHOU_42, 0.0f);
        (void)gan_mingling(GAN_ZHOU_28, 0.0f);
        jd_i++;
        jd_t0 = HAL_GetTick();
        ceshi_zhuangtai = 29U;
      }
      break;

    case 40U:  /* 暂存入口：第一轮先识别暂存区位置，第二轮复用 */
      jd_i = 0U;
      if (s_lun == 1U)
      {
        jd_biao_shi = 1U;
        jd_hui = 41U;
        ceshi_zhuangtai = 20U;
      }
      else
      {
        ceshi_zhuangtai = 41U;
      }
      break;

    case 41U:  /* 暂存：底盘到转盘上方；槽位由上一件的状态46提前转好 */
      if (jd_i == 0U) { Zhuangpan_Goto(s_cao_xu[0]); }
      jixiebi_zhuan(JD_DP_CAO, 1U);
      jd_t0 = HAL_GetTick();
      DBG_Printf("[jd] zan qu %d cao=%d\r\n", (int)jd_i, (int)s_cao_xu[jd_i]);
      ceshi_zhuangtai = 42U;
      break;

    case 42U:  /* 等转盘+底盘到位 -> 42/28 到转盘抓件位 */
      if ((Zhuangpan_Mang() == 0U) && jd_ting_wen(jd_t0))
      {
        ceshi_42 = JD_GAO_ZHUACAO;
        ceshi_mm = 10.0f;
        (void)gan_mingling(GAN_ZHOU_28, 10.0f);
        (void)gan_mingling(GAN_ZHOU_42, JD_GAO_ZHUACAO);
        jd_t0 = HAL_GetTick();
        ceshi_zhuangtai = 43U;
      }
      break;

    case 43U:  /* 等 42/28 到位 -> 夹爪闭合 */
      if (jd_ting_wen(jd_t0))
      {
        jiazhua_hebi();
        jd_t0 = HAL_GetTick();
        ceshi_zhuangtai = 44U;
      }
      break;

    case 44U:  /* 等闭合 -> 42/28 回零 */
      if ((jiazhua_mang() == 0U) && ((HAL_GetTick() - jd_t0) >= JD_WEN_MS))
      {
        ceshi_42 = 0.0f;
        ceshi_mm = 0.0f;
        (void)gan_mingling(GAN_ZHOU_42, 0.0f);
        (void)gan_mingling(GAN_ZHOU_28, 0.0f);
        jd_t0 = HAL_GetTick();
        ceshi_zhuangtai = 45U;
      }
      break;

    case 45U:  /* 等回零 -> 底盘转到暂存区位置 */
      if (jd_ting_wen(jd_t0))
      {
        jixiebi_zhuan(s_zancun[jd_ben_lun_biao(jd_i)].du, 1U);
        jd_t0 = HAL_GetTick();
        ceshi_zhuangtai = 46U;
      }
      break;

    case 46U:  /* 等底盘到位（已离开转盘）-> 转盘进位 -> 回放 28 */
      if (jd_ting_wen(jd_t0))
      {
        if ((jd_i + 1U) < 3U) { Zhuangpan_Goto(s_cao_xu[jd_i + 1U]); }
        else                 { Zhuangpan_Home(); }
        if (s_lun == 1U)
        {
          ceshi_mm = s_zancun[jd_ben_lun_biao(jd_i)].mm;
          (void)gan_mingling(GAN_ZHOU_28, s_zancun[jd_ben_lun_biao(jd_i)].mm);
          jd_t0 = HAL_GetTick();
          ceshi_zhuangtai = 47U;
        }
        else
        {
          /* 下层上平面高一个物高：先用第一轮本环记录的伸出量把下层物摆进视野 */
          ceshi_mm = s_zancun[jd_ben_lun_biao(jd_i)].mm;
          gan_she_sudu(GAN_ZHOU_28, CS_28_SU_GAO);   /* 先设速度再下令，否则按默认 150RPM 冲出去 */
          (void)gan_mingling(GAN_ZHOU_28, ceshi_mm);
          jd_t0 = HAL_GetTick();
          ceshi_zhuangtai = 53U;
        }
      }
      break;

    case 47U:  /* 第一轮：等 28 回放 -> 42 降到 -123 */
      if (jd_ting_wen(jd_t0))
      {
        ceshi_42 = JD_GAO_FANG;
        (void)gan_mingling(GAN_ZHOU_42, JD_GAO_FANG);
        jd_t0 = HAL_GetTick();
        ceshi_zhuangtai = 48U;
      }
      break;

    case 48U:  /* 第一轮：等 42 到位 -> 张开 */
      if (jd_ting_wen(jd_t0))
      {
        jiazhua_zhangkai();
        jd_t0 = HAL_GetTick();
        ceshi_zhuangtai = 49U;
      }
      break;

    case 49U:  /* 等张开 -> 42/28 回零 */
      if ((jiazhua_mang() == 0U) && ((HAL_GetTick() - jd_t0) >= JD_WEN_MS))
      {
        ceshi_42 = 0.0f;
        ceshi_mm = 0.0f;
        (void)gan_mingling(GAN_ZHOU_42, 0.0f);
        (void)gan_mingling(GAN_ZHOU_28, 0.0f);
        jd_t0 = HAL_GetTick();
        ceshi_zhuangtai = 52U;
      }
      break;

    case 50U:  /* 第二轮：高位粗定位上平面（10px 死区）-> 42 降到 -50 */
      if (jd_gen_sui(jd_die_yan(jd_i), 1U, cfg_die_siqu))
      {
        /* 把上层上平面当作地面：精定位高度整体抬高一个物高 */
        ceshi_42 = JD_GAO_JING2;
        gan_she_sudu(GAN_ZHOU_28, CS_28_SU_DI);
        (void)gan_mingling(GAN_ZHOU_42, JD_GAO_JING2);
        jd_gen_sui_chongzhi();
        jd_t0 = HAL_GetTick();
        ceshi_zhuangtai = 54U;
      }
      break;

    case 53U:  /* 第二轮：等 28 回放到位 -> 高位粗定位 */
      if (jd_ting_wen(jd_t0))
      {
        jd_gen_sui_chongzhi();
        jixiebi_su_kua(0U);
        jd_she_jin_mo(1U);   /* 叠放对下层物体：也走 ±10px / 小步 28 的收紧参数 */
        jd_t0 = HAL_GetTick();
        ceshi_zhuangtai = 50U;
      }
      break;

    case 54U:  /* 第二轮：等 42 到 -50 -> 低位精定位（上平面当地面）-> 42 到 -71 */
      if ((gan_yd[GAN_ZHOU_42].mang == 0U) && ((HAL_GetTick() - jd_t0) >= JD_WEN_MS))
      {
        if (jd_gen_sui(jd_die_yan(jd_i), 0U, cfg_siqu))
        {
          ceshi_42 = JD_GAO_ZAN2;
          (void)gan_mingling(GAN_ZHOU_42, JD_GAO_ZAN2);
          jd_t0 = HAL_GetTick();
          ceshi_zhuangtai = 51U;
        }
      }
      break;

    case 51U:  /* 第二轮：等 42 到 -71 -> 张开 */
      if (jd_ting_wen(jd_t0))
      {
        jiazhua_zhangkai();
        jd_she_jin_mo(0U);   /* 叠放对准结束，参数档复位 */
        jd_t0 = HAL_GetTick();
        ceshi_zhuangtai = 49U;
      }
      break;

    case 52U:  /* 等回零 -> 下一件 / 完成 */
      if (jd_ting_wen(jd_t0))
      {
        jd_i++;
        if (jd_i < 3U) { ceshi_zhuangtai = 41U; }
        else           { jd_i = 0U; ceshi_zhuangtai = JD_ZT_WAN; }
      }
      break;

    /* ===== 放回阶段：粗加工区图标 -> 机器人转盘 ===== */
    case 60U:  /* 放回入口 */
      jd_i = 0U;
      ceshi_zhuangtai = 61U;
      break;

    case 61U:  /* 底盘转到该件图标角，28 回放到识别位置，42 保持 0 */
      jixiebi_zhuan(s_tubiao[jd_ben_lun_biao(jd_i)].du, 1U);
      ceshi_mm = s_tubiao[jd_ben_lun_biao(jd_i)].mm;
      (void)gan_mingling(GAN_ZHOU_28, s_tubiao[jd_ben_lun_biao(jd_i)].mm);
      jd_t0 = HAL_GetTick();
      DBG_Printf("[jd] fang hui %d biao=%d\r\n",
                 (int)jd_i, (int)jd_ben_lun_biao(jd_i));
      ceshi_zhuangtai = 62U;
      break;

    case 62U:  /* 等底盘+28 到位 -> 42 降到精定位高度 -110 */
      if (jd_ting_wen(jd_t0))
      {
        ceshi_42 = CS_GAO_KAN;
        (void)gan_mingling(GAN_ZHOU_42, CS_GAO_KAN);
        jd_t0 = HAL_GetTick();
        ceshi_zhuangtai = 63U;
      }
      break;

    case 63U:  /* 等 -110 -> 再下降 13mm 到 -123 */
      if ((gan_yd[GAN_ZHOU_42].mang == 0U) && ((HAL_GetTick() - jd_t0) >= JD_WEN_MS))
      {
        ceshi_42 = JD_GAO_FANG;
        (void)gan_mingling(GAN_ZHOU_42, JD_GAO_FANG);
        jd_t0 = HAL_GetTick();
        ceshi_zhuangtai = 64U;
      }
      break;

    case 64U:  /* 等 -123 -> 夹爪闭合，同时转盘进位（0/120/240 保 A/B/C） */
      if ((gan_yd[GAN_ZHOU_42].mang == 0U) && ((HAL_GetTick() - jd_t0) >= JD_WEN_MS))
      {
        jiazhua_hebi();
        Zhuangpan_Goto(s_cao_xu[jd_i]);
        jd_t0 = HAL_GetTick();
        ceshi_zhuangtai = 65U;
      }
      break;

    case 65U:  /* 等闭合 -> 42 抬到 0、28 直接到 10mm(1cm 放盘位)，不回零 */
      if ((jiazhua_mang() == 0U) && ((HAL_GetTick() - jd_t0) >= JD_WEN_MS))
      {
        ceshi_42 = 0.0f;
        ceshi_mm = 10.0f;
        (void)gan_mingling(GAN_ZHOU_42, 0.0f);
        (void)gan_mingling(GAN_ZHOU_28, 10.0f);
        jd_t0 = HAL_GetTick();
        ceshi_zhuangtai = 66U;
      }
      break;

    case 66U:  /* 等 42/28 到位 -> 底盘转到转盘正上方（槽已在64转好） */
      if (jd_ting_wen(jd_t0))
      {
        jixiebi_zhuan(JD_DP_CAO, 1U);
        jd_t0 = HAL_GetTick();
        ceshi_zhuangtai = 67U;
      }
      break;

    case 67U:  /* 等转盘+底盘到 34 -> 只降 42 到 -30（28 已在 10mm 不再动） */
      if ((Zhuangpan_Mang() == 0U) && jd_ting_wen(jd_t0))
      {
        ceshi_42 = -38.0f;
        (void)gan_mingling(GAN_ZHOU_42, -38.0f);
        jd_t0 = HAL_GetTick();
        ceshi_zhuangtai = 68U;
      }
      break;

    case 68U:  /* 等到位 -> 张开 */
      if (jd_ting_wen(jd_t0))
      {
        jiazhua_zhangkai();
        jd_t0 = HAL_GetTick();
        ceshi_zhuangtai = 69U;
      }
      break;

    case 69U:  /* 等张开 -> 只抬 42 回零，28 先不动 */
      if ((jiazhua_mang() == 0U) && ((HAL_GetTick() - jd_t0) >= JD_WEN_MS))
      {
        ceshi_42 = 0.0f;
        (void)gan_mingling(GAN_ZHOU_42, 0.0f);
        jd_t0 = HAL_GetTick();
        ceshi_zhuangtai = 71U;
      }
      break;

    case 71U:  /* 等 42 抬到位 -> 28 才回零 */
      if (jd_ting_wen(jd_t0))
      {
        ceshi_mm = 0.0f;
        (void)gan_mingling(GAN_ZHOU_28, 0.0f);
        jd_t0 = HAL_GetTick();
        ceshi_zhuangtai = 70U;
      }
      break;

    case 70U:  /* 等回零 -> 下一件 / 完成 */
      if (jd_ting_wen(jd_t0))
      {
        jd_i++;
        if (jd_i < 3U) { ceshi_zhuangtai = 61U; }
        else           { jd_i = 0U; ceshi_zhuangtai = JD_ZT_WAN; }
      }
      break;

    case 90U:  /* 初始：42/28 回零、底盘 0、转盘 Home、夹爪张开 */
      jiazhua_zhangkai();   /* 夹爪不受步进回零约束：回零没成功也先张开，便于区分故障 */
      if ((zdt.yuan_dian_youxiao != 0U) && (zdt42.yuan_dian_youxiao != 0U))
      {
        ceshi_42 = 0.0f;
        ceshi_mm = 0.0f;
        (void)gan_mingling(GAN_ZHOU_42, 0.0f);
        (void)gan_mingling(GAN_ZHOU_28, 0.0f);
        jixiebi_zhuan(0.0f, 1U);
        Zhuangpan_Home();
        jixiebi_she_yanse(s_lun);
        jd_t0 = HAL_GetTick();
        DBG_Printf("[jd] chu shi lun=%d\r\n", (int)s_lun);
        ceshi_zhuangtai = 91U;
      }
      break;

    case 91U:  /* 等各轴到位 -> 停 5s 再交阶段（上电第一对不停） */
      if ((jd_ting_wen(jd_t0)) && (Zhuangpan_Mang() == 0U) && (jiazhua_mang() == 0U))
      {
        jixiebi_su_kua(0U);
        if (s_qi_dong == 0U) { ceshi_zhuangtai = JD_ZT_WAN; }          /* 上电：直接接准备 */
        else if (((s_jd_qi >= 2U) ? s_jd_xu[s_jd_qi - 2U] : s_jd_xu[JD_XU_SHU - 1U]) == 1U)
        {
          ceshi_zhuangtai = JD_ZT_WAN;                                  /* 上一个是初始：同姿态不重复停 */
        }
        else if (jd_dun_wan() != 0U) { ceshi_zhuangtai = JD_ZT_WAN; }
      }
      break;

    case 92U:  /* 准备：42/28 回零、转盘 Home、底盘 180、夹爪张开 */
      ceshi_42 = 0.0f;
      ceshi_mm = 0.0f;
      (void)gan_mingling(GAN_ZHOU_42, 0.0f);
      (void)gan_mingling(GAN_ZHOU_28, 0.0f);
      jixiebi_zhuan(CS_JIAODU0, 1U);
      Zhuangpan_Home();
      jiazhua_zhangkai();
      jd_t0 = HAL_GetTick();
      DBG_Printf("[jd] zhun bei\r\n");
      ceshi_zhuangtai = 93U;
      break;

    case 93U:  /* 等各轴到位 -> 停 5s 再交阶段（上电第一对不停） */
      if ((jd_ting_wen(jd_t0)) && (Zhuangpan_Mang() == 0U) && (jiazhua_mang() == 0U))
      {
        jixiebi_su_kua(0U);
        if (s_qi_dong == 0U) { s_qi_dong = 1U; ceshi_zhuangtai = JD_ZT_WAN; }
        else if (jd_dun_wan() != 0U) { ceshi_zhuangtai = JD_ZT_WAN; }
      }
      break;

    default:
      return 0U;   /* 0~19：交给 main.c 的 switch */
  }
  return 1U;
}
