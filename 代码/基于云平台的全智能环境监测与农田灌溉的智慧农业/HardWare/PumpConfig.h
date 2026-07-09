#ifndef __PUMP_CONFIG_H
#define __PUMP_CONFIG_H

#include "stm32f4xx.h"

/* =============================================================================
 * 水泵硬件与标定（改这里即可，无需在 main / WaterPump 里到处找数字）
 *
 * 引脚（高电平导通，见 WaterPump.c；若继电器为低电平吸合，把 PUMPS_DRIVE_ACTIVE_HIGH 改为 0）
 *   索引 0 — 清水（配比）     GPIOB Pin1
 *   索引 1 — 母液（配比）     GPIOB Pin15
 *   索引 2 — 灌溉专用         GPIOC Pin6   （勿设为 Fertigation 角色，见 WaterPump.h）
 *
 * 流量标定 ml/s：出口接软管进量筒，秒表测 Δt，ΔV/Δt；多测几次取平均。
 * ============================================================================= */

#define PUMP_FLOW_CAL_WATER_ML_S        8.0f
#define PUMP_FLOW_CAL_FERT_ML_S         3.0f
#define PUMP_FLOW_CAL_IRRIGATION_ML_S   10.0f

/* 1 = GPIO 高电平开泵；0 = 低电平开泵（反相驱动） */
#define PUMPS_DRIVE_ACTIVE_HIGH         1U

#endif
