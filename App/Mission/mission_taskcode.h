/**
 * @file mission_taskcode.h
 * @brief 二维码任务码解析（例：452+321+254+312）
 *
 * 四段三位数，以 '+' 连接：
 *   段1：第一批颜色顺序（每位 1~6）
 *   段2：第一批放置环号（每位 1~3）
 *   段3：第二批颜色顺序
 *   段4：第二批放置环号
 */
#ifndef MISSION_TASKCODE_H
#define MISSION_TASKCODE_H

#include <stdint.h>

/** 单批任务：3 件的颜色与放置环 */
typedef struct {
  uint8_t color_seq[3]; /* 第 0..2 件要搬的颜色编号 1~6（目前未驱动抓取，仅存储） */
  uint8_t ring_seq[3];  /* 第 0..2 件放置环号 1~3；整批抓放暂未使用，固定中心 */
} mission_batch_task_t;

/** 整场任务码（存在 mission.c 的 g_task） */
typedef struct {
  mission_batch_task_t b1; /* 第一批：颜色序 + 环号序 */
  mission_batch_task_t b2; /* 第二批：颜色序 + 环号序 */
  uint8_t ok;              /* 1=Parse 成功可用；0=无效，TaskBatch 返回 NULL */
  char raw[32];            /* 原始字符串，OLED 第 2 行常显 */
} mission_taskcode_t;

/**
 * 解析任务码字符串
 * @return 1 成功并写入 out；0 格式非法
 */
uint8_t Mission_TaskParse(const char *s, mission_taskcode_t *out);

/** 第 2 行 OLED / TFT 显示 raw（MISSION_USE_DISPLAY=0 时为空实现） */
void Mission_TaskShow(const mission_taskcode_t *task);

/**
 * 取指定批任务指针
 * @param batch 1→b1，2→b2；任务未 ok 时返回 NULL
 */
const mission_batch_task_t *Mission_TaskBatch(const mission_taskcode_t *task, uint8_t batch);

#endif /* MISSION_TASKCODE_H */
