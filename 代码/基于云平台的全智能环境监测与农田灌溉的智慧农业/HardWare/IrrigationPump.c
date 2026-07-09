#include "IrrigationPump.h"
#include "WaterPump.h"
#include "Fertigation.h"

#ifndef IRRIGATION_DEFAULT_FLOW_ML_S
#define IRRIGATION_DEFAULT_FLOW_ML_S  10.0f
#endif

#define IRR_FLOW_MIN_ML_S  0.05f

static float s_flow_ml_s;
static uint8_t s_running;
static uint32_t s_rem_ms;

void IrrigationPump_Init(void)
{
	s_flow_ml_s = IRRIGATION_DEFAULT_FLOW_ML_S;
	s_running = 0U;
	s_rem_ms = 0U;
	Irrigation_Set(0U);
}

void IrrigationPump_SetFlowCalibration(float ml_per_s)
{
	if (ml_per_s < IRR_FLOW_MIN_ML_S)
	{
		return;
	}
	s_flow_ml_s = ml_per_s;
}

void Irrigation_Set(uint8_t on)
{
	WaterPump_Set(WATER_PUMP_IRRIGATION_INDEX, on);
}

uint8_t Irrigation_GetState(void)
{
	return WaterPump_GetState(WATER_PUMP_IRRIGATION_INDEX);
}

static uint32_t VolumeToMs(float ml)
{
	float sec;

	if (ml <= 0.0f || s_flow_ml_s < IRR_FLOW_MIN_ML_S)
	{
		return 0U;
	}
	sec = ml / s_flow_ml_s;
	return (uint32_t)(sec * 1000.0f + 0.5f);
}

uint8_t Irrigation_StartVolumeMl(float volume_ml)
{
	uint32_t ms;

	if (s_running || Fertigation_IsBusy())
	{
		return 0U;
	}
	ms = VolumeToMs(volume_ml);
	if (ms == 0U)
	{
		return 0U;
	}
	s_rem_ms = ms;
	s_running = 1U;
	Irrigation_Set(1U);
	return 1U;
}

uint8_t Irrigation_StartTimedMs(uint32_t run_ms)
{
	if (s_running || Fertigation_IsBusy())
	{
		return 0U;
	}
	if (run_ms == 0U)
	{
		return 0U;
	}
	s_rem_ms = run_ms;
	s_running = 1U;
	Irrigation_Set(1U);
	return 1U;
}

void Irrigation_Tick(uint32_t dt_ms)
{
	if (!s_running)
	{
		return;
	}
	if (dt_ms >= s_rem_ms)
	{
		s_rem_ms = 0U;
	}
	else
	{
		s_rem_ms -= dt_ms;
		return;
	}
	Irrigation_Set(0U);
	s_running = 0U;
}

uint8_t Irrigation_IsBusy(void)
{
	return s_running;
}

void Irrigation_Stop(void)
{
	s_rem_ms = 0U;
	s_running = 0U;
	Irrigation_Set(0U);
}
