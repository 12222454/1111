#ifndef __OLED_H
#define __OLED_H

#include "stm32f4xx.h"
#include "OLED_Font.h"

/* 4-pin OLED (SSD1306 I2C)
 * VCC -> 3V3/5V
 * GND -> GND
 * SCL -> PB8 (default in OLED.c)
 * SDA -> PB9 (default in OLED.c)
 */

void OLED_Init(void);
void OLED_Clear(void);
void OLED_SetCursor(uint8_t page, uint8_t x);
void OLED_ShowChar(uint8_t Line, uint8_t Col, char ch);
void OLED_ShowString(uint8_t Line, uint8_t Col, const char *str);
void OLED_ShowNum(uint8_t Line, uint8_t Col, uint32_t num, uint8_t len);
void OLED_ShowChinese(uint8_t Line, uint8_t Col, uint8_t index);
void OLED_ShowChineseString(uint8_t Line, uint8_t Col, const uint8_t *indices, uint8_t count);
void OLED_ShowChineseText(uint8_t Line, uint8_t Col, const OLED_CN_Char *text, uint8_t count);

#endif
