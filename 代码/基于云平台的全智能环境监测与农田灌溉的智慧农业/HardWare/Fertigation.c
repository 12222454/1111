#include "Fertigation.h"
#include "WaterPump.h"
#include "IrrigationPump.h"
#include "Delay.h"
#include "TDSSensor.h"

#ifndef FERTIGATION_DEFAULT_FLOW_WATER_ML_S
#define FERTIGATION_DEFAULT_FLOW_WATER_ML_S  8.0f
#endif
#ifndef FERTIGATION_DEFAULT_FLOW_FERT_ML_S
#define FERTIGATION_DEFAULT_FLOW_FERT_ML_S   3.0f
#endif

#define FERT_MIN_FLOW_ML_S  0.05f

typedef enum
{
	PHASE_IDLE = 0,
	PHASE_FERT,
	PHASE_WATER,
	PHASE_DONE
} FertigationPhase;

static uint8_t s_w_idx;
static uint8_t s_f_idx;
static float s_flow_w;
static float s_flow_f;

static FertigationPhase s_phase;
static FertigationStatus s_status;
static uint32_t s_rem_ms;
static uint32_t s_pending_water_ms;

static void PumpsAllOff(void)
{
	WaterPump_Set(s_w_idx, 0U);
	WaterPump_Set(s_f_idx, 0U);
}

void Fertigation_Init(void)
{
	s_w_idx = 0U;
	s_f_idx = 1U;
	s_flow_w = FERTIGATION_DEFAULT_FLOW_WATER_ML_S;
	s_flow_f = FERTIGATION_DEFAULT_FLOW_FERT_ML_S;
	s_phase = PHASE_IDLE;
	s_status = FERTIGATION_IDLE;
	s_rem_ms = 0U;
	s_pending_water_ms = 0U;
	PumpsAllOff();
}

void Fertigation_SetPumpRoles(uint8_t water_pump_index, uint8_t fert_pump_index)
{
	if (water_pump_index >= WATER_PUMP_COUNT || fert_pump_index >= WATER_PUMP_COUNT)
	{
		return;
	}
	if (water_pump_index == fert_pump_index)
	{
		return;
	}
	/* 索引 2 为灌溉泵，不可用于配比 */
	if (water_pump_index == WATER_PUMP_IRRIGATION_INDEX
		|| fert_pump_index == WATER_PUMP_IRRIGATION_INDEX)
	{
		return;
	}
	s_w_idx = water_pump_index;
	s_f_idx = fert_pump_index;
}

void Fertigation_SetFlowCalibration(float water_ml_per_s, float fert_ml_per_s)
{
	if (water_ml_per_s < FERT_MIN_FLOW_ML_S || fert_ml_per_s < FERT_MIN_FLOW_ML_S)
	{
		return;
	}
	s_flow_w = water_ml_per_s;
	s_flow_f = fert_ml_per_s;
}

static uint32_t MlToMs(float ml, float ml_per_s)
{
	float sec;

	if (ml_per_s < FERT_MIN_FLOW_ML_S || ml <= 0.0f)
	{
		return 0U;
	}
	sec = ml / ml_per_s;
	if (sec < 0.001f)
	{
		return 0U;
	}
	return (uint32_t)(sec * 1000.0f + 0.5f);
}

static void EnterDone(void)
{
	PumpsAllOff();
	s_phase = PHASE_DONE;
	s_status = FERTIGATION_DONE;
	s_rem_ms = 0U;
}

uint8_t Fertigation_StartOpenLoop(float fert_vol_ml, float water_per_fert)
{
	uint32_t t_f;
	uint32_t t_w;

	/* 仅 IDLE 或上一包 DONE 时可再次启动；运行中由 IsBusy 拦 */
	if (Fertigation_IsBusy())
	{
		return 0U;
	}
	if (s_phase != PHASE_IDLE && s_phase != PHASE_DONE)
	{
		return 0U;
	}
	if (s_flow_w < FERT_MIN_FLOW_ML_S || s_flow_f < FERT_MIN_FLOW_ML_S)
	{
		s_status = FERTIGATION_ERR_CALIB;
		return 0U;
	}
	if (fert_vol_ml <= 0.0f || water_per_fert < 0.0f)
	{
		return 0U;
	}
	if (Irrigation_IsBusy())
	{
		return 0U;
	}

	t_f = MlToMs(fert_vol_ml, s_flow_f);
	t_w = MlToMs(fert_vol_ml * water_per_fert, s_flow_w);

	PumpsAllOff();
	s_pending_water_ms = t_w;

	if (t_f > 0U)
	{
		s_phase = PHASE_FERT;
		s_rem_ms = t_f;
		WaterPump_Set(s_f_idx, 1U);
		s_status = FERTIGATION_RUNNING;
	}
	else if (t_w > 0U)
	{
		s_phase = PHASE_WATER;
		s_rem_ms = t_w;
		s_pending_water_ms = 0U;
		WaterPump_Set(s_w_idx, 1U);
		s_status = FERTIGATION_RUNNING;
	}
	else
	{
		EnterDone();
		return 1U;
	}

	return 1U;
}

void Fertigation_Tick(uint32_t dt_ms)
{
	if (s_phase != PHASE_FERT && s_phase != PHASE_WATER)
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

	if (s_phase == PHASE_FERT)
	{
		WaterPump_Set(s_f_idx, 0U);
		if (s_pending_water_ms > 0U)
		{
			s_phase = PHASE_WATER;
			s_rem_ms = s_pending_water_ms;
			s_pending_water_ms = 0U;
			WaterPump_Set(s_w_idx, 1U);
		}
		else
		{
			EnterDone();
		}
	}
	else if (s_phase == PHASE_WATER)
	{
		WaterPump_Set(s_w_idx, 0U);
		EnterDone();
	}
}

FertigationStatus Fertigation_GetStatus(void)
{
	return s_status;
}

uint8_t Fertigation_IsBusy(void)
{
	return (uint8_t)(s_phase == PHASE_FERT || s_phase == PHASE_WATER);
}

void Fertigation_MixOpenLoopBlocking(float fert_vol_ml, float water_per_fert)
{
	uint32_t t_f;
	uint32_t t_w;
	float water_ml;

	if (s_flow_w < FERT_MIN_FLOW_ML_S || s_flow_f < FERT_MIN_FLOW_ML_S)
	{
		return;
	}
	if (fert_vol_ml <= 0.0f || water_per_fert < 0.0f)
	{
		return;
	}

	water_ml = fert_vol_ml * water_per_fert;
	t_f = MlToMs(fert_vol_ml, s_flow_f);
	t_w = MlToMs(water_ml, s_flow_w);

	PumpsAllOff();

	if (t_f > 0U)
	{
		WaterPump_Set(s_f_idx, 1U);
		Delay_ms(t_f);
		WaterPump_Set(s_f_idx, 0U);
	}
	if (t_w > 0U)
	{
		WaterPump_Set(s_w_idx, 1U);
		Delay_ms(t_w);
		WaterPump_Set(s_w_idx, 0U);
	}
}

#define FERT_TRIM_PULSE_FERT_MS   150U
#define FERT_TRIM_PULSE_WATER_MS  500U
#define FERT_TRIM_SETTLE_MS       800U

void Fertigation_TrimTDS_Toward(uint16_t target_ppm, float water_temp_c, uint8_t max_cycles)
{
	uint8_t k;
	uint16_t ppm;

	if (s_flow_w < FERT_MIN_FLOW_ML_S || s_flow_f < FERT_MIN_FLOW_ML_S)
	{
		return;
	}

	for (k = 0U; k < max_cycles; k++)
	{
		ppm = TDSSensor_RawToPPM(TDSSensor_ReadFiltered(), water_temp_c);
		if (ppm + 20U >= target_ppm && ppm <= target_ppm + 30U)
		{
			break;
		}
		if (ppm < target_ppm)
		{
			WaterPump_Set(s_f_idx, 1U);
			Delay_ms(FERT_TRIM_PULSE_FERT_MS);
			WaterPump_Set(s_f_idx, 0U);
		}
		else
		{
			WaterPump_Set(s_w_idx, 1U);
			Delay_ms(FERT_TRIM_PULSE_WATER_MS);
			WaterPump_Set(s_w_idx, 0U);
		}
		Delay_ms(FERT_TRIM_SETTLE_MS);
	}
}

void Fertigation_Stop(void)
{
	PumpsAllOff();
	s_pending_water_ms = 0U;
	s_rem_ms = 0U;
	s_phase = PHASE_IDLE;
	s_status = FERTIGATION_IDLE;
}
