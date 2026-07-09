#ifndef __STEPPER_28BYJ_H
#define __STEPPER_28BYJ_H

#include "stm32f4xx.h"
#include <stdint.h>

/* 输出轴半拍步数/转（28BYJ-48 常见标称，实测可微调） */
#define STEPPER_28BYJ_HALF_STEPS_PER_REV  4096U

void Stepper28BYJ_Init(void);
void Stepper28BYJ_SetStepDelayMs(uint16_t ms);
uint16_t Stepper28BYJ_GetStepDelayMs(void);

/* steps > 0 正转，steps < 0 反转；阻塞式，内部逐步延时 */
void Stepper28BYJ_Step(int32_t steps);

/* 四相全部掉电，节省功耗；下次转动可能略有错位 */
void Stepper28BYJ_Relax(void);

#endif
