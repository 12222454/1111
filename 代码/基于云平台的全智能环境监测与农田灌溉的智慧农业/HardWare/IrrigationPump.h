#ifndef __IRRIGATION_PUMP_H
#define __IRRIGATION_PUMP_H

#include "stm32f4xx.h"

void IrrigationPump_Init(void);

/* 灌溉泵流量标定 ml/s（用量筒接 PC6 这一路实测） */
void IrrigationPump_SetFlowCalibration(float ml_per_s);

/* 直接开关（手动或继电器逻辑） */
void Irrigation_Set(uint8_t on);
uint8_t Irrigation_GetState(void);

/* 按体积非阻塞灌溉（依赖流量标定）；与配比互斥 */
uint8_t Irrigation_StartVolumeMl(float volume_ml);
/* 按固定时间(ms)非阻塞开泵 */
uint8_t Irrigation_StartTimedMs(uint32_t run_ms);

void Irrigation_Tick(uint32_t dt_ms);
uint8_t Irrigation_IsBusy(void);
void Irrigation_Stop(void);

#endif
