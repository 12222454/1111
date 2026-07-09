#ifndef __DELAY_H
#define __DELAY_H

#include "stm32f4xx.h"

// 如果工程没有定义 u8 u16 u32，加上下面这三行
typedef unsigned int u32;
typedef unsigned short u16;
typedef unsigned char u8;

void Delay_Init(void);
void Delay_us(u32 us);
void Delay_ms(u32 ms);

#endif
