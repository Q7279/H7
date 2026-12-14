/**
 * @file vision_link.h
 * @brief 瑙嗚涓插彛锛圲SART3 / CN4锛夊抚瑙ｆ瀽锛氫换鍔＄爜 + 瑙嗚鍋忓樊
 *
 * 甯ф牸寮忥細`<` PAYLOAD `>`锛堟部鐢?F407 HC05 鐨?`<>` 瀹氱晫锛屼究浜庝覆鍙ｈ皟璇曪級
 *   T<浠诲姟鐮?             渚嬶細<T452+321+254+312>      鈫?Mission_SetTaskString
 *   V<dx_mm>,<dy_mm>,<dyaw_mrad>  渚嬶細<V12,-3,25>    鈫?Mission_SetVision
 *      dx/dy锛氳溅浣撶郴鍋忓樊 (mm)锛沝yaw锛氳埅鍚戝亸宸?(0.001 rad)
 *
 * 涓柇閲屽彧缁勫抚锛沄isionLink_Poll() 鍦ㄤ富寰幆鍒嗗彂锛堜笉闃诲銆佷笉鍒嗛厤鍐呭瓨锛夈€? * 鏈敞鍐屽洖璋冩椂甯ц涓㈠純銆備换鍔＄爜鏈€闀?31 瀛楃锛堜笌 mission 鐨勭紦鍐蹭竴鑷达級銆? */
#ifndef VISION_LINK_H
#define VISION_LINK_H

#include <stdint.h>

/** USART3 娉㈢壒鐜囷紙瑙嗚妯″潡渚ч』涓€鑷达級 */
#define VISION_BAUD 115200U

/** 鍗曞抚涓婇檺锛堝惈绫诲瀷瀛楃锛涗换鍔＄爜 31 + 'T' 杩滃皬浜庢锛?*/
#define VISION_FRAME_MAX 64U

/** 1=App 閲屾墦鍗版敹鍒扮殑瑙嗚甯э紙鑱旇皟鐢級锛涚敓浜?0 */
#ifndef VISION_DEBUG
#define VISION_DEBUG 0
#endif

typedef struct {
  /** 浠诲姟鐮佸瓧绗︿覆锛堝 "452+321+254+312"锛?*/
  void (*on_task)(const char *task);
  /** 瑙嗚鍋忓樊锛歞x/dy (m)锛宒yaw (rad) */
  void (*on_offset)(float dx_m, float dy_m, float dyaw_rad);
  /* 目标帧：cat 0~5 颜色、6~8 数字环 NUM1~NUM3；x/y 为像素，中心为 0 */
  void (*on_target)(uint8_t cat, int16_t x, int16_t y);
} vision_link_handlers_t;

/** 澶嶄綅瑙ｆ瀽鍣ㄤ笌缁熻锛涗笉鎵撳紑 UART */
void VisionLink_Init(void);

/** 娉ㄥ唽鍥炶皟锛堝湪 App_Init 閲岀粦瀹?Mission_SetTaskString / Mission_SetVision锛?*/
void VisionLink_SetHandlers(const vision_link_handlers_t *handlers);

/** 鍠備竴涓帴鏀跺瓧鑺傦紙USART3 涓柇閲岃皟鐢紱鍙粍甯э級 */
void VisionLink_OnByte(uint8_t byte);

/**
 * @brief 涓诲惊鐜皟鐢細鑻ユ湁瀹屾暣甯у垯瑙ｆ瀽骞跺垎鍙? * @return 1=澶勭悊浜嗕竴甯э紙鏃犺鎴愬姛澶辫触锛夛紱0=鏃犳柊甯? */
uint8_t VisionLink_Poll(void);

/** 缁熻锛歰k=鎴愬姛鍒嗗彂鐨勫抚鏁帮紱bad=鏈煡绫诲瀷/瑙ｆ瀽澶辫触 */
void VisionLink_GetStats(uint32_t *ok, uint32_t *bad);

/* 联调计数（Watch 观察，不参与控制） */

#endif /* VISION_LINK_H */
