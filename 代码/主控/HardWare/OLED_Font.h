#ifndef __OLED_FONT_H
#define __OLED_FONT_H

#include "stm32f4xx.h"

typedef enum
{
	OLED_CN_NI = 0,       /* 你 */
	OLED_CN_HAO,          /* 好 */
	OLED_CN_CE,           /* 测 */
	OLED_CN_SHI,          /* 试 */
	OLED_CN_ZHONG,        /* 中 */
	OLED_CN_ZHI,          /* 智 */
	OLED_CN_NENG,         /* 能 */
	OLED_CN_DA,           /* 大 */
	OLED_CN_PENG,         /* 棚 */
	OLED_CN_WEN,          /* 温 */
	OLED_CN_DU,           /* 度 */
	OLED_CN_SHI2,         /* 湿 */
	OLED_CN_GUANG,        /* 光 */
	OLED_CN_QIANG         /* 强 */
} OLED_CN_Char;

extern const uint8_t F8X16[][16];
extern const uint8_t HZ16x16[][32];
extern const uint8_t HZ16x16_Count;

#endif
