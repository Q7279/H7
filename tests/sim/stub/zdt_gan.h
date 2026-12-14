#ifndef __STUB_ZDT_GAN_H
#define __STUB_ZDT_GAN_H

#include <stdint.h>

#define GAN_ZHOU_28 0U
#define GAN_ZHOU_42 1U

typedef struct
{
  volatile uint8_t mang;              /* 1=忙 */
  volatile float   xian_mm;           /* 当前 mm */
  volatile uint8_t yuan_dian_youxiao; /* 原位有效 */
} GAN_YD;

typedef struct
{
  volatile uint8_t yuan_dian_youxiao; /* 原位有效（无编码器回零时恒 1） */
} ZDT_JS;

extern GAN_YD gan_yd[2];
extern ZDT_JS zdt;
extern ZDT_JS zdt42;

uint8_t gan_mingling(uint8_t zhou, float mubiao_mm);
void    gan_she_sudu(uint8_t zhou, uint32_t rpm);

#endif
