/**
 * @file dipan.c
 * @brief 底盘舵机：上电直接给 500us，固定在端点不动
 *
 * 只负责启动 TIM3 并把三路上电初值定住：
 *   第 1 路（PC6）= 500us 端点，上电直接到位并保持不动；
 *   第 2 路（PC8）= 1500us 中位 = 夹爪上电瞬间的安全值；
 *   第 3 路（PC7）= 1500us，暂未使用。
 *
 * 注意：TIM3 由本函数启动，夹爪等其它使用 TIM3 的模块必须在本函数之后调用。
 */
#include "dipan.h"

#include "main.h"
#include "board_pins.h"
#include "servo.h"

void dipan_chushihua(void)
{
  uint16_t chushi[SERVO_NUM] = {
      (uint16_t)SERVO_PULSE_MIN_US, /* 第 1 路：500us 端点，上电固定不动 */
      (uint16_t)SERVO_PULSE_MID_US, /* 第 2 路：1500us 中位，随后 jiazhua 立即改为张开角 */
      (uint16_t)SERVO_PULSE_MID_US, /* 第 3 路：未用 */
  };

  Servo_InitUs(chushi);
}
