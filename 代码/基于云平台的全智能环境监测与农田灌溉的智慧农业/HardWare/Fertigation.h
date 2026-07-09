#ifndef __FERTIGATION_H
#define __FERTIGATION_H

#include "stm32f4xx.h"

typedef enum
{
	FERTIGATION_IDLE = 0,
	FERTIGATION_RUNNING,
	FERTIGATION_DONE,
	FERTIGATION_ERR_CALIB
} FertigationStatus;

void Fertigation_Init(void);

/* 泵 0/1 做水肥比；泵 2 为灌溉泵不可选入此角色 */
void Fertigation_SetPumpRoles(uint8_t water_pump_index, uint8_t fert_pump_index);

/* 流量标定（ml/s）：用量筒接液实测后填入 */
void Fertigation_SetFlowCalibration(float water_ml_per_s, float fert_ml_per_s);

/* 非阻塞任务：主循环每周期调用，dt_ms 建议与主循环 Delay 一致（如 100） */
void Fertigation_Tick(uint32_t dt_ms);

FertigationStatus Fertigation_GetStatus(void);
uint8_t Fertigation_IsBusy(void);

/* 启动一次开环配比：先打 fert_vol_ml 肥液，再打 (fert_vol_ml * water_per_fert) 清水
 * 例：fert_vol_ml=5, water_per_fert=200 → 5mL 肥 + 1000mL 水（稀释约 200:1 体积比）
 *  busy 时返回 0 */
uint8_t Fertigation_StartOpenLoop(float fert_vol_ml, float water_per_fert);

/* 阻塞式（调试用）：整段完成才返回，期间不能响应其它逻辑 */
void Fertigation_MixOpenLoopBlocking(float fert_vol_ml, float water_per_fert);

/* 简单 TDS 修正：读混合液 TDS，低于目标点动肥泵，高于点动水泵；max_cycles 防止死循环 */
void Fertigation_TrimTDS_Toward(uint16_t target_ppm, float water_temp_c, uint8_t max_cycles);

void Fertigation_Stop(void);

#endif
