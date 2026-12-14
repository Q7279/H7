/**
 * @file quanliucheng.h
 * @brief 机械臂全流程：两轮各 11 段，非阻塞状态机 + 阶段调度
 *
 * 阶段序列（每轮）：初始→准备→取物→初始→准备→识别→放置→放回→初始→暂存→初始
 * 阶段完成置 ceshi_zhuangtai=99，由调度器推进下一段；两轮跑完停在 99。
 * 本模块只处理 20 以上及 90 以上的状态；0~19（老取物段 + 取物入口）仍由 main.c 执行。
 */
#ifndef __QUANLIUCHENG_H
#define __QUANLIUCHENG_H

#include <stdint.h>

/* ===== 与 main.c 共用的常量（原定义在 main.c，统一收到此处，避免两处不一致） ===== */
#define CS_GAO_SIQU   12.0f  /* 高位死区 px：收到 12 内再下降 */
#define CS_DU_SU_ZHUAN 70.0f /* 放置往返的巡航速度 °/s：只改转动快慢，不改定位参数 */
#define CS_28_SU_GAO 90U     /* 高位 28 转速 RPM：慢 */
#define JD_NUM_28_SU  50U     /* 图标粗定位 28 转速上限 RPM（实际按帧间隔算，见 jd_gen_sui） */
#define JD_NUM_28_JS  60U     /* 粗识别 28 加速度档：默认 150 起停冲，60 起步更柔 */
#define CS_28_SU_DI  0U      /* 低位 28 转速 RPM：0=用默认 150 */
#define CS_GAO_KAN  (-110.0f) /* 精定位高度：下探 11cm */
#define JD_GAO_BIAO_KAN (-120.0f) /* 识别图标精定位高度：比通用精定位再低 1cm，图标更准 */
#define CS_JIAODU0  180.0f   /* 抓取侧基准角 */

/* ===== 全流程高度 / 角度 ===== */
#define JD_WU_GAO      60.0f     /* 实测物高 60mm：第二层叠放要比第一层高出的量 */
#define JD_GAO_FANG    (-127.0f) /* 放粗加工区图标 / 暂存第一层：比精定位低 17mm */
#define JD_GAO_ZHUACAO (-43.0f)  /* 从转盘抓件高度（再加深 4mm） */
#define JD_GAO_JING2  (CS_GAO_KAN + JD_WU_GAO)  /* 叠放精定位高度 -50：把下层上平面当地面 */
#define JD_GAO_ZAN2   (JD_GAO_FANG + JD_WU_GAO - 5.0f) /* 叠放落料高度 -72：叠放再多降 5mm 压稳 */
#define JD_DP_CAO      35.0f     /* 底盘在转盘正上方的角度：取件/放料统一 35 */
#define JD_DUN_MS      5000U     /* 初始/准备阶段之后的停顿（上电第一对不停） */
#define JD_TUBIAO1     210.0f    /* 图标1 左 */
#define JD_TUBIAO2     180.0f    /* 图标2 中 */
#define JD_TUBIAO3     150.0f    /* 图标3 右 */
#define JD_DIE_SIQU    10.0f     /* 第二轮叠放：识别上平面死区 10px */
#define JD_WEN_MS      300U      /* 轴动作到位后的稳定延时 */
#define JD_ZT_WAN      99U       /* 阶段完成哨兵 */

/**
 * 全流程轮询：首次进入置 99 从阶段1开始；99 时推进下一阶段；再执行本模块的状态机。
 * @return 1=本模块处理了当前状态（调用方应直接返回）；0=不是本模块的状态（0~19），
 *         调用方继续走自己的 switch。
 */
uint8_t quanliucheng_poll(void);

/* ===== main.c 提供：视觉对准原语与底盘薄接口 ===== */

/** 通用视觉对准一步：cat 类别、gao 1=高位/0=低位、siqu_px 死区；返回 1=已对准 */
uint8_t jd_gen_sui(uint8_t cat, uint8_t gao, float siqu_px);

/** 强制用图标收紧参数（cat<6 也生效）：第二轮识别下层物体颜色时用 */
void jd_she_jin_mo(uint8_t on);

/** 清视觉对准的 6 个去重/滞回缓存，每次重新对准前调用 */
void jd_gen_sui_chongzhi(void);

/** 底盘转到 du，kua=1 用巡航速度、0 用跟随速度；同时置 ceshi_du */
void jixiebi_zhuan(float du, uint8_t kua);

/** 只切换底盘速度档：1=巡航 / 0=跟随（不改目标角） */
void jixiebi_su_kua(uint8_t kua);


/** 底盘斜坡是否已走到目标角（软件斜坡量，非实测） */
uint8_t jixiebi_dao_wei(void);

/** 按轮切换取物颜色顺序：1=第一轮 黄绿黑，2=第二轮 黑绿黄 */
void jixiebi_she_yanse(uint8_t lun);

#endif /* __QUANLIUCHENG_H */
