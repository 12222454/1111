#include "stm32f4xx.h"                  // Device header
#include <stddef.h>

#include "usart1.h"
#include "usart2.h"
#include "usart3.h"
#include "uart4.h"
#include "uart5.h"
#include "delay.h"
#include "DHT11.h"
#include "OLED.h"
#include "LightSensor.h"
#include "SmokeSensor.h"
#include "FlameSensor.h"
#include "TDSSensor.h"
#include "RainSensor.h"
#include "Fan.h"
#include "Buzzer.h"
#include "FillLight.h"
#include "WaterPump.h"
#include "Stepper28BYJ.h"
#include "HeaterHumidifier.h"
#include "Fertigation.h"
#include "IrrigationPump.h"

/* ====================== 执行器启动条件（本文件 while(1) 内） ======================
 * 阈值宏见下文 FAN_* / BUZZER_* / FILL_LIGHT_* / HUMIDIFIER_* / HEATER_*。
 *
 * 排风扇（Fan_Set(1) 为逻辑「开」；硬件 PB12 为低电平开启，见 Fan.c）
 *   仅按 DHT11 湿度滞环：≥ FAN_HUMI_ON_TH(80%) 开启，< FAN_HUMI_OFF_TH(70%) 关闭；
 *   70%~80% 区间内保持当前状态；读失败则关闭。
 *
 * 加湿器 PC5（Humidifier_Set(1)，高电平导通）
 *   启动：当前为关，且 DHT11 成功，且 湿度 ≤ HUMIDIFIER_HUMI_ON_TH
 *
 * 加热片 PC4（Heater_Set(1) 为逻辑「开」；硬件低电平导通，见 HeaterHumidifier.c）
 *   启动：当前为关，且 DHT11 成功，且 温度 ≤ HEATER_TEMP_ON_TH
 *
 * 补光灯 PB14（FillLight_Set(1)，高电平开）
 *   启动：当前为关，且 光照亮度百分比 ≤ FILL_LIGHT_ON_TH（环境偏暗）
 *
 * 蜂鸣器 PB13（Buzzer_Set(1)，高电平响）
 *   启动：当前为静，且满足其一
 *        - 火焰映射百分比 ≥ BUZZER_FLAME_ON_TH
 *        - 或 烟雾映射百分比 ≥ BUZZER_SMOKE_ON_TH
 *
 * 清水泵 / 母液泵 / 灌溉泵（PB1、PB15、PC6）
 *   本 main 内不直接写启停条件，由 Fertigation_Tick、Irrigation_Tick 内部与配比/灌溉
 *   策略决定；主循环仅周期性调用 Fertigation_Tick(100)、Irrigation_Tick(100)。
 *
 * 步进电机 28BYJ（PC0～PC3）
 *   本 main 仅 Stepper28BYJ_Init()，无在此循环内的自动启动条件；动作由其它模块或后续扩展调用。
 * ================================================================================ */

/* ====================== 串口4：39 字节农业帧；串口3：有人云 Modbus 轮询应答 + 主动上报 ======================
 * 整帧（旧 39 字节合一帧已拆分为 UART4 两帧，见下文 UART4 说明）
 * ----- UART4：拆为两帧交替发送（错开 250ms），9600 8N1 -----
 * 环境传感器帧（23 字节）：标识 11 11 00 + 帧头 AA BB + g_uart4_env_sensor[16] + 帧尾 FE FF
 * 土壤肥力帧（23 字节）：标识 11 11 00 + 帧头 CC DD + 土壤 Modbus 寄存器 16 + 帧尾 FE FF
 * g_uart4_env_sensor[16]：[0]温度 [1]湿度 [2]光照 [3]烟雾 [4]火焰 [5]TDS [6]雨滴 [7]下雨(0/70)
 *   [8]风扇 [9]加湿 [10]加热 [11]补光 [12]蜂鸣 [13]清水泵 [14]母液泵 [15]灌溉泵
 *
 *  ----- USART3：有人云 -----
 *  轮询：RX 收到 01 03… 时 USART3_ModbusSlavePoll 用 g_usr_hold 应答。
 *  主动：每 USART3_AGRI_TX_PERIOD_MS 发 42 字节 = 11 11 00 + [从机][0x46][起始地址2B][寄存器数2B][数据字节数][30B数据][CRC]；
 *       起始地址默认 0x0000（对应 40001 起）、寄存器数 15、数据与 g_usr_hold 大端一致。
 *       40001=空气温(℃整数) 40002=湿度(%整数) 40003~40007 同屏显百分比；40008 起为土壤物理量
 *       （土温℃、土湿%、EC µS/cm、pH 为四舍五入整数 0~14、N/P/K/盐 mg/kg 与传感器回包一致）。
 *  以下「字节下标」从整帧第 0 字节算起。
 *
 * 固定标识
 *   [0..2]  0x11 0x11 0x00
 * 帧头
 *   [3..4]  0xAA 0xBB
 * 传感器区（8 字节，[5]..[12]）
 *   [5]  温度占 0~100（由当前 ℃ 按 0~100℃ 线性映射：0℃→0、100℃→100，读失败送 0）
 *   [6]  湿度 0~100（读失败送 0）
 *   [7]  光照亮度 0~100
 *   [8]  烟雾 0~100（ADC 采集值 0~4095 线性映射）
 *   [9]  火焰 0~100（ADC 越小火越强，用反向：4095→0%、0→100%）
 *   [10] TDS 强度 0~100（由换算 ppm 0~2000 线性映射，非直接发 ppm 数值）
 *   [11] 雨滴潮湿 0~100（ADC 越小越湿，同上反向）
 *   [12] 下雨判定：70 表示下雨，0 否（与 RainSensor_IsRainingByAO 一致）
 * 执行器区（8 字节，每路独立一字节，十六进制取值 0x00 关 / 0x01 开）
 *   [13] 风扇  [14] 加湿  [15] 加热  [16] 补光  [17] 蜂鸣
 *   [18] 水泵0 清水  [19] 水泵1 母液  [20] 水泵2 灌溉
 * 土壤 Modbus 寄存器区（16 字节，[21]..[36]）
 * 帧尾
 *   [37..38] 0xFE 0xFF
 * ================================================================================ */

/* ====================== 当前工程引脚配置总览 ======================
 * 1) OLED 显示屏（软件I2C）
 *    - SCL: PB8
 *    - SDA: PB9
 *
 * 2) 环境传感器
 *    - DHT11 数据引脚: PA3（单总线）
 *    - 光照 DO: PA1（ADC1_CH1）
 *    - 雨滴 AO: PA2（ADC1_CH2）
 *    - 雨滴 DO: PB0（可选调试，不参与下雨判定）
 *    - 烟雾 AO: PA5（ADC1_CH5）
 *    - 火焰 AO: PA4（ADC1_CH4）
 *    - TDS  AO: PA6（ADC1_CH6）W
 *    - 下雨判定: 仅使用雨滴 AO 阈值（低 ADC 表示更湿，与 RainSensor 一致）
 *
 * 3) 串口通信
 *    - USART1: PA9(TX),  PA10(RX)
 *    - USART2: PD5(TX), PD6(RX)，接七合一土壤传感器 Modbus RTU（默认 9600，见 USART2_SoilSensorPoll）
 *    - USART3: PB10(TX), PB11(RX)，有人云：Modbus 从站 + 周期主动上报（11 11 00 + 0x46 帧，42 字节）
 *    - UART4 : PC10(TX), PC11(RX)，环境传感器帧 + 土壤肥力帧交替发送（各 23 字节，错开 250ms）
 *    - UART5 : PC12(TX), PD2(RX)
 *
 * 4) 排风扇控制（低电平开启）
 *    - FAN_CTRL: PB12
 *
 * 5) 蜂鸣器控制（高电平开启）
 *    - BUZZER: PB13
 *
 * 6) 补光灯控制（高电平开启）
 *    - FILL_LIGHT: PB14
 *
 * 7) 三路水泵（N-MOSFET 高电平开启，GND 共地）
 *    - PUMP_0 清水（配比）: PB1
 *    - PUMP_1 母液（配比）: PB15
 *    - PUMP_2 灌溉专用:     PC6
 *
 * 8) 步进电机 28BYJ-48 + ULN2003 驱动板
 *    - IN1~IN4: PC0, PC1, PC2, PC3（驱动板 VCC、GND 接 5V 与 GND，与 MCU 共地）
 *    - 半拍驱动；每步默认延时 2ms，可用 Stepper28BYJ_SetStepDelayMs 调整
 *
 * 9) 加热器 / 加湿器
 *    - ST021 加热片模块：IN -> PC4，低电平导通；关断时 PC4 置高。VCC/GND 接 5V 与共地（负载接陶瓷发热片）
 *    - HE-30 雾化加湿模块：S -> PC5，高电平开启；G/V 分别接 GND、5V（或独立供电负端共地）
 *      DHT11：湿度 <= HUMIDIFIER_HUMI_ON_TH 开加湿，>= HUMIDIFIER_HUMI_OFF_TH 关（读失败则关）
 *      DHT11：温度 <= HEATER_TEMP_ON_TH 开加热，>= HEATER_TEMP_OFF_TH 关（读失败则关）
 *
 * 10) 水肥配比 + 灌溉（见 Fertigation.c / IrrigationPump.c）
 *     - 泵0+泵1：配比；泵2：仅灌溉（与配比互斥启动）
 *     - Fertigation_SetFlowCalibration(清水, 母液)；IrrigationPump_SetFlowCalibration(灌溉泵 ml/s)
 *     - 主循环：Fertigation_Tick(100)、Irrigation_Tick(100)
 * ================================================================ */

uint8_t temp_val;   // ???
uint8_t humi_val;   // ???

#define DHT11_RETRY_COUNT 3U
#define DHT11_READ_PERIOD_MS 1000U

/* ===== 传感器示例标定区（按你的实测RAW微调） =====
 * 说明：
 * - LIGHT: 暗环境RAW高，亮环境RAW低，所以用反向映射
 * - 烟雾：ADC 越大通常烟雾越大 → 正向 0~4095→0~100
 * - 火焰 / 雨滴 AO：本硬件上 ADC 越小表示火越强、越潮湿 → 反向映射为高%
 */
#define LIGHT_RAW_DARK      3600U
#define LIGHT_RAW_BRIGHT     800U

/* TDS 串口百分比：由 RawToPPM 结果 0~2000 线性映射到 0~100（与 TDSSensor.c 上限一致） */
#define TDS_PPM_FOR_FULL_PCT  2000U

#define FAN_HUMI_ON_TH        80U
#define FAN_HUMI_OFF_TH       70U

#define BUZZER_FLAME_ON_TH    35U
#define BUZZER_FLAME_OFF_TH   20U
#define BUZZER_SMOKE_ON_TH    70U
#define BUZZER_SMOKE_OFF_TH   55U

#define FILL_LIGHT_ON_TH      20U
#define FILL_LIGHT_OFF_TH     35U

#define SHADE_OPEN_LIGHT_TH   90U
#define SHADE_CLOSE_LIGHT_TH  60U
#define STEPPER_SHADE_HALF_TURN_STEPS  ((int32_t)(STEPPER_28BYJ_HALF_STEPS_PER_REV / 2U))

/* 加湿器 PC5 高电平开启：湿度偏低则加湿，达标则停（滞环防抖动） */
#define HUMIDIFIER_HUMI_ON_TH   45U
#define HUMIDIFIER_HUMI_OFF_TH  60U

/* 加热片 PC4 低电平导通：温度偏低则加热，达标则停（Heater_Set 内部已按低有效驱动） */
#define HEATER_TEMP_ON_TH       18U
#define HEATER_TEMP_OFF_TH      24U

/* 串口3 有人云主动上报周期（与主循环 Delay_ms(100) 同频累加） */
#define USART3_AGRI_TX_PERIOD_MS      500U
/* 串口3 额外发送环境帧周期：与有人云 0x46 帧分开发送 */
#define USART3_ENV_TX_PERIOD_MS      500U
/* 串口2 向七合一土壤传感器发固定 Modbus 读帧的周期（过密易总线冲突） */
#define USART2_SOIL_QUERY_PERIOD_MS  300U

#define AGRI_FRM_MARK0  0x11U
#define AGRI_FRM_MARK1  0x11U
#define AGRI_FRM_MARK2  0x00U
#define AGRI_FRM_HEAD0       0xAAU
#define AGRI_FRM_HEAD1       0xBBU
#define USART3_ENV_FRM_HEAD0 0xAAU
#define USART3_ENV_FRM_HEAD1 0xBBU
#define AGRI_SOIL_FRM_HEAD0  0xCCU
#define AGRI_SOIL_FRM_HEAD1  0xDDU
#define AGRI_FRM_TAIL0       0xFEU
#define AGRI_FRM_TAIL1       0xFFU

#define UART4_ENV_SENSOR_LEN   16U
#define USART3_AGRI_DATA_LEN   30U
#define UART4_ENV_PAYLOAD_LEN  (UART4_ENV_SENSOR_LEN + USART3_AGRI_DATA_LEN)
#define UART4_ENV_PKT_LEN      (3U + 2U + UART4_ENV_PAYLOAD_LEN + 2U)
#define UART4_SOIL_PKT_LEN     (3U + 2U + USART2_SOIL_PAYLOAD_LEN + 2U)

#define ACT_BYTE_OFF  0x00U
#define ACT_BYTE_ON   0x01U

#define USR_MODBUS_SLAVE_ID  0x01U

static uint16_t g_usr_hold[15];
uint8_t g_usart3_ctrl_frame[USART3_CTRL_FRAME_MAX_LEN];
uint8_t g_usart3_ctrl_frame_len = 0U;

#define CTRL_DEV_FAN          0x00U
#define CTRL_DEV_HUMIDIFIER   0x01U
#define CTRL_DEV_HEATER       0x02U
#define CTRL_DEV_PUMP_WATER   0x03U
#define CTRL_DEV_PUMP_STOCK   0x04U
#define CTRL_DEV_PUMP_IRR     0x05U
#define CTRL_DEV_FILL_LIGHT   0x06U
#define CTRL_DEV_BUZZER       0x07U
#define CTRL_DEV_AUTO_RESUME  0xFFU
#define CTRL_DEV_COUNT        8U
#define CTRL_MANUAL_OFF_HOLD_MS 60000U

#define CTRL_MODE_AUTO        0U
#define CTRL_MODE_MANUAL_ON   1U
#define CTRL_MODE_MANUAL_OFF  2U

static uint8_t g_ctrl_manual_mode[CTRL_DEV_COUNT];
static uint16_t g_ctrl_manual_off_left_100ms[CTRL_DEV_COUNT];

static void SendControllerCtrlAck(uint8_t addr, uint8_t on, uint8_t ok)
{
	uint8_t ack[7];

	ack[0] = 0xAAU;
	ack[1] = 0xBBU;
	ack[2] = addr;
	ack[3] = on;
	ack[4] = ok;
	ack[5] = 0xFEU;
	ack[6] = 0xFFU;
	USART3_SendBuffer(ack, 7U);
}

static void ExecuteControllerCtrl(uint8_t addr, uint8_t on)
{
	switch (addr)
	{
	case CTRL_DEV_FAN:
		Fan_Set(on);
		break;
	case CTRL_DEV_HUMIDIFIER:
		Humidifier_Set(on);
		break;
	case CTRL_DEV_HEATER:
		Heater_Set(on);
		break;
	case CTRL_DEV_PUMP_WATER:
		WaterPump_Set(0U, on);
		break;
	case CTRL_DEV_PUMP_STOCK:
		WaterPump_Set(1U, on);
		break;
	case CTRL_DEV_PUMP_IRR:
		WaterPump_Set(2U, on);
		break;
	case CTRL_DEV_FILL_LIGHT:
		FillLight_Set(on);
		break;
	case CTRL_DEV_BUZZER:
		Buzzer_Set(on);
		break;
	default:
		break;
	}
}

static uint8_t IsCtrlDeviceAuto(uint8_t addr)
{
	if (addr >= CTRL_DEV_COUNT)
	{
		return 1U;
	}
	return (g_ctrl_manual_mode[addr] == CTRL_MODE_AUTO) ? 1U : 0U;
}

static void SetControllerManualState(uint8_t addr, uint8_t on)
{
	if (addr >= CTRL_DEV_COUNT)
	{
		return;
	}

	if (on != 0U)
	{
		g_ctrl_manual_mode[addr] = CTRL_MODE_MANUAL_ON;
		g_ctrl_manual_off_left_100ms[addr] = 0U;
	}
	else
	{
		g_ctrl_manual_mode[addr] = CTRL_MODE_MANUAL_OFF;
		g_ctrl_manual_off_left_100ms[addr] = (uint16_t)(CTRL_MANUAL_OFF_HOLD_MS / 100U);
	}
	ExecuteControllerCtrl(addr, on);
}

static void ResumeAllControllerAuto(void)
{
	uint8_t i;
	for (i = 0U; i < CTRL_DEV_COUNT; i++)
	{
		g_ctrl_manual_mode[i] = CTRL_MODE_AUTO;
		g_ctrl_manual_off_left_100ms[i] = 0U;
	}
}

static void ControllerManualTick100ms(void)
{
	uint8_t i;
	for (i = 0U; i < CTRL_DEV_COUNT; i++)
	{
		if (g_ctrl_manual_mode[i] == CTRL_MODE_MANUAL_OFF)
		{
			if (g_ctrl_manual_off_left_100ms[i] > 0U)
			{
				g_ctrl_manual_off_left_100ms[i]--;
			}
			if (g_ctrl_manual_off_left_100ms[i] == 0U)
			{
				g_ctrl_manual_mode[i] = CTRL_MODE_AUTO;
			}
		}
	}
}

static void ApplyManualOutputs(void)
{
	uint8_t i;
	for (i = 0U; i < CTRL_DEV_COUNT; i++)
	{
		if (g_ctrl_manual_mode[i] == CTRL_MODE_MANUAL_ON)
		{
			ExecuteControllerCtrl(i, 1U);
		}
		else if (g_ctrl_manual_mode[i] == CTRL_MODE_MANUAL_OFF)
		{
			ExecuteControllerCtrl(i, 0U);
		}
	}
}

static void ApplyControllerCtrlFrame(const uint8_t *frame, uint8_t len)
{
	uint8_t addr;
	uint8_t on;

	if (frame == NULL || len < 6U)
	{
		return;
	}
	if ((frame[0] != 0xAAU) || (frame[1] != 0xBBU) ||
		(frame[len - 2U] != 0xFEU) || (frame[len - 1U] != 0xFFU))
	{
		return;
	}

	addr = frame[2];
	on = (frame[3] == 0x01U) ? 1U : 0U;

	switch (addr)
	{
	case CTRL_DEV_FAN:
	case CTRL_DEV_HUMIDIFIER:
	case CTRL_DEV_HEATER:
	case CTRL_DEV_PUMP_WATER:
	case CTRL_DEV_PUMP_STOCK:
	case CTRL_DEV_PUMP_IRR:
	case CTRL_DEV_FILL_LIGHT:
	case CTRL_DEV_BUZZER:
		SetControllerManualState(addr, on);
		SendControllerCtrlAck(addr, on, 1U);
		break;
	case CTRL_DEV_AUTO_RESUME:
		ResumeAllControllerAuto();
		SendControllerCtrlAck(addr, on, 1U);
		break;
	default:
		SendControllerCtrlAck(addr, on, 0U);
		break;
	}
}

/* 前 16 字节为环境/执行器状态，后 30 字节追加有人云帧有效数据（15 个寄存器的大端展开）。 */
uint8_t g_uart4_env_sensor[UART4_ENV_PAYLOAD_LEN];

static uint16_t SoilSnapBeU16(const uint8_t *snap, uint8_t byte_off)
{
	return (uint16_t)(((uint16_t)snap[byte_off] << 8) | (uint16_t)snap[byte_off + 1U]);
}

/* 40001..40015 -> r[0..14]；空气湿/温为 0~100 整数；土壤区为解析后的物理量，便于有人云直采 ushort */
static void UsrFillHolding15(uint16_t r[15], uint8_t dht_ok, uint8_t air_temp_c, uint8_t air_humi_pct,
							  uint8_t light_pct, uint8_t smoke_pct, uint8_t flame_pct,
							  uint8_t tds_pct, uint8_t rain_moist_pct)
{
	float stc;
	float phf;
	uint16_t mraw;
	uint16_t st_u;
	uint8_t soil[USART2_SOIL_PAYLOAD_LEN];
	uint8_t si;

	r[0] = (dht_ok != 0U) ? (uint16_t)air_humi_pct : 0U;
	r[1] = (dht_ok != 0U) ? (uint16_t)air_temp_c : 0U;
	r[2] = (uint16_t)light_pct;
	r[3] = (uint16_t)smoke_pct;
	r[4] = (uint16_t)flame_pct;
	r[5] = (uint16_t)tds_pct;
	r[6] = (uint16_t)rain_moist_pct;

	/* 与 USART2_ParseSoilFrame 一致：土温为 ℃ 浮点再转整数上传，避免把 Modbus 原始码当 ℃ */
	stc = USART2_SoilData.temp_c;
	if (stc <= 0.f)
	{
		st_u = 0U;
	}
	else if (stc >= 99.5f)
	{
		st_u = 99U;
	}
	else
	{
		st_u = (uint16_t)(stc + 0.5f);
	}
	r[7] = st_u;

	mraw = USART2_SoilData.moisture_raw;
	r[8] = (mraw > 1000U) ? 100U : (uint16_t)((mraw + 5U) / 10U);

	r[9] = USART2_SoilData.ec_uS_cm;

	/* 有人云直读 ushort 作 pH 时，勿送传感器内部码(约30~100，7.0→70)；送四舍五入后的 pH 整数 0~14 */
	phf = USART2_SoilData.ph;
	if (phf <= 0.f)
	{
		r[10] = 0U;
	}
	else if (phf >= 14.0f)
	{
		r[10] = 14U;
	}
	else
	{
		r[10] = (uint16_t)(phf + 0.5f);
	}

	/* N/P/K/盐与 UART4 土壤区同源：从 Payload 快照取大端字，与 ParseSoilFrame 字节序一致 */
	__disable_irq();
	for (si = 0U; si < USART2_SOIL_PAYLOAD_LEN; si++)
	{
		soil[si] = USART2_SoilPayload16[si];
	}
	__enable_irq();
	r[11] = SoilSnapBeU16(soil, 8U);
	r[12] = SoilSnapBeU16(soil, 10U);
	r[13] = SoilSnapBeU16(soil, 12U);
	r[14] = SoilSnapBeU16(soil, 14U);
}

static void UART4_UpdateEnvSensorArray(uint8_t temp_pct, uint8_t humi_pct,
									   uint8_t light_pct, uint8_t smoke_pct, uint8_t flame_pct,
									   uint8_t tds_pct, uint8_t rain_moist_pct, uint8_t rain_evt_pct,
									   uint8_t fan, uint8_t humid, uint8_t heat, uint8_t fill,
									   uint8_t buzz, uint8_t pump0, uint8_t pump1, uint8_t pump2)
{
	g_uart4_env_sensor[0] = humi_pct;
	g_uart4_env_sensor[1] = temp_pct;
	g_uart4_env_sensor[2] = light_pct;
	g_uart4_env_sensor[3] = smoke_pct;
	g_uart4_env_sensor[4] = flame_pct;
	g_uart4_env_sensor[5] = tds_pct;
	g_uart4_env_sensor[6] = rain_moist_pct;
	g_uart4_env_sensor[7] = rain_evt_pct;
	g_uart4_env_sensor[8] = fan;
	g_uart4_env_sensor[9] = humid;
	g_uart4_env_sensor[10] = heat;
	g_uart4_env_sensor[11] = fill;
	g_uart4_env_sensor[12] = buzz;
	g_uart4_env_sensor[13] = pump0;
	g_uart4_env_sensor[14] = pump1;
	g_uart4_env_sensor[15] = pump2;
}

static void EnvFrameAppendAgriPayload(const uint16_t *holding15)
{
	uint8_t i;
	uint8_t pos = UART4_ENV_SENSOR_LEN;

	if (holding15 == NULL)
	{
		return;
	}

	for (i = 0U; i < 15U; i++)
	{
		uint16_t v = holding15[i];
		g_uart4_env_sensor[pos++] = (uint8_t)(v >> 8);
		g_uart4_env_sensor[pos++] = (uint8_t)(v & 0xFFU);
	}
}

/* 统一环境帧组包函数：payload = 16 字节环境/执行器状态 + 30 字节农业有效数据。 */
static uint16_t BuildEnvSensorFrame(uint8_t *buf, uint8_t head0, uint8_t head1)
{
	uint16_t n = 0U;
	uint8_t i;

	if (buf == NULL)
	{
		return 0U;
	}

	buf[n++] = AGRI_FRM_MARK0;
	buf[n++] = AGRI_FRM_MARK1;
	buf[n++] = AGRI_FRM_MARK2;
	buf[n++] = head0;
	buf[n++] = head1;
	for (i = 0U; i < UART4_ENV_PAYLOAD_LEN; i++)
	{
		buf[n++] = g_uart4_env_sensor[i];
	}
	buf[n++] = AGRI_FRM_TAIL0;
	buf[n++] = AGRI_FRM_TAIL1;
	return n;
}

/* 土壤帧组包：从 USART2 最近一次土壤 Modbus 回包快照中提取 16 字节负载。 */
static uint16_t BuildSoilSensorFrame(uint8_t *buf)
{
	uint16_t n = 0U;
	uint8_t si;
	uint8_t soil[USART2_SOIL_PAYLOAD_LEN];

	if (buf == NULL)
	{
		return 0U;
	}

	buf[n++] = AGRI_FRM_MARK0;
	buf[n++] = AGRI_FRM_MARK1;
	buf[n++] = AGRI_FRM_MARK2;
	buf[n++] = AGRI_SOIL_FRM_HEAD0;
	buf[n++] = AGRI_SOIL_FRM_HEAD1;
	__disable_irq();
	for (si = 0U; si < USART2_SOIL_PAYLOAD_LEN; si++)
	{
		soil[si] = USART2_SoilPayload16[si];
	}
	__enable_irq();
	for (si = 0U; si < USART2_SOIL_PAYLOAD_LEN; si++)
	{
		buf[n++] = soil[si];
	}
	buf[n++] = AGRI_FRM_TAIL0;
	buf[n++] = AGRI_FRM_TAIL1;
	return n;
}

/* UART4 专用环境帧发送：帧头固定为 AA BB。 */
static void UART4_SendEnvSensorFrame(void)
{
	uint8_t buf[UART4_ENV_PKT_LEN];
	uint16_t len;

	len = BuildEnvSensorFrame(buf, AGRI_FRM_HEAD0, AGRI_FRM_HEAD1);
	if (len != 0U)
	{
		UART4_SendBuffer(buf, len);
	}
}

/* USART3 新增环境帧发送：使用独立帧头 EE EF，便于与有人云 0x46 帧区分。 */
static void USART3_SendEnvSensorFrame(void)
{
	uint8_t buf[UART4_ENV_PKT_LEN];
	uint16_t len;

	len = BuildEnvSensorFrame(buf, USART3_ENV_FRM_HEAD0, USART3_ENV_FRM_HEAD1);
	if (len != 0U)
	{
		USART3_SendBuffer(buf, len);
	}
}

/* UART4 土壤帧发送：内容来自 USART2 七合一土壤传感器最新快照。 */
static void UART4_SendSoilSensorFrame(void)
{
	uint8_t buf[UART4_SOIL_PKT_LEN];
	uint16_t len;

	len = BuildSoilSensorFrame(buf);
	if (len != 0U)
	{
		UART4_SendBuffer(buf, len);
	}
}

static uint8_t MapRawToPercentU16(uint16_t raw, uint16_t low, uint16_t high, uint8_t invert)
{
	int32_t p;

	if (low == high)
	{
		return 0U;
	}

	if (!invert)
	{
		if (raw <= low) return 0U;
		if (raw >= high) return 100U;
		p = ((int32_t)(raw - low) * 100) / (int32_t)(high - low);
	}
	else
	{
		if (raw >= low) return 0U;
		if (raw <= high) return 100U;
		p = ((int32_t)(low - raw) * 100) / (int32_t)(low - high);
	}

	if (p < 0) p = 0;
	if (p > 100) p = 100;
	return (uint8_t)p;
}

/* 12 位 ADC 满量程 4095：烟雾为正向 raw 大→% 大；火焰/雨滴 AO 硬件为 raw 小→现象强，用反向 */
#define ADC12_FULL_SCALE  4095U

static uint8_t Adc12FullScaleToPercentU16(uint16_t raw)
{
	if (raw >= ADC12_FULL_SCALE)
	{
		return 100U;
	}
	return (uint8_t)(((uint32_t)raw * 100U) / ADC12_FULL_SCALE);
}

static uint8_t Adc12FullScaleToPercentU16_Inverted(uint16_t raw)
{
	if (raw >= ADC12_FULL_SCALE)
	{
		return 0U;
	}
	return (uint8_t)(((uint32_t)(ADC12_FULL_SCALE - raw) * 100U) / ADC12_FULL_SCALE);
}

static uint8_t DHT11_ReadStable(uint8_t *humi, uint8_t *temp)
{
	uint8_t i;
	uint8_t ok_count = 0;
	uint16_t sum_t = 0;
	uint16_t sum_h = 0;

	/* DHT11 updates slowly, do retry for communication robustness */
	for (i = 0; i < DHT11_RETRY_COUNT; i++)
	{
		uint8_t t = 0;
		uint8_t h = 0;
		if (DHT11_Read(&h, &t) == 0)
		{
			sum_t += t;
			sum_h += h;
			ok_count++;
		}
		Delay_ms(20);
	}

	if (ok_count == 0)
	{
		return 1;
	}

	*temp = (uint8_t)(sum_t / ok_count);
	*humi = (uint8_t)(sum_h / ok_count);
	return 0;
}

static void OLED_ShowLine(uint8_t line, const char *text)
{
	OLED_ShowString(line, 1, "                ");
	OLED_ShowString(line, 1, text);
}

static uint16_t SmoothU16(uint16_t input, uint16_t *hist, uint8_t *ready)
{
	if (!(*ready))
	{
		*hist = input;
		*ready = 1;
		return input;
	}
	/* Display-level smoothing: stable-priority */
	*hist = (uint16_t)(((uint32_t)(*hist) * 3U + input) / 4U);
	return *hist;
}

static uint8_t SmoothU8(uint8_t input, uint8_t *hist, uint8_t *ready)
{
	if (!(*ready))
	{
		*hist = input;
		*ready = 1;
		return input;
	}
	*hist = (uint8_t)(((*hist) * 3U + input) / 4U);
	return *hist;
}

/* 仅对 ±1℃ 级抖动做轻滤波；真实环境突变（升/降）直接采用新读数 */
static uint8_t DHT11_FilterTempU8(uint8_t raw, uint8_t last)
{
	int16_t d = (int16_t)raw - (int16_t)last;

	if (d >= -1 && d <= 1)
	{
		return (uint8_t)(((uint16_t)last + raw) / 2U);
	}
	return raw;
}

static uint8_t DHT11_FilterHumiU8(uint8_t raw, uint8_t last)
{
	int16_t d = (int16_t)raw - (int16_t)last;

	if (d >= -2 && d <= 2)
	{
		return (uint8_t)(((uint16_t)last + raw) / 2U);
	}
	return raw;
}

static void OLED_ShowPageTempLight(uint8_t temp, uint8_t humi, uint16_t light_raw, uint8_t light_pct, uint8_t ok,
										uint8_t rain_do, uint16_t rain_raw, uint8_t fan_on)
{
	char line1[] = "T:00C H:00%     ";
	char line2[] = "L:0000 000%     ";
	char line3[] = "RAIN:0 RAW:0000 ";
	char line4[] = "S:---- F:0      ";

	line1[2] = (char)('0' + (temp / 10) % 10);
	line1[3] = (char)('0' + temp % 10);
	line1[8] = (char)('0' + (humi / 10) % 10);
	line1[9] = (char)('0' + humi % 10);

	line2[2] = (char)('0' + (light_raw / 1000) % 10);
	line2[3] = (char)('0' + (light_raw / 100) % 10);
	line2[4] = (char)('0' + (light_raw / 10) % 10);
	line2[5] = (char)('0' + light_raw % 10);
	line2[7] = (char)('0' + (light_pct / 100) % 10);
	line2[8] = (char)('0' + (light_pct / 10) % 10);
	line2[9] = (char)('0' + light_pct % 10);

	line4[2] = ok ? 'O' : 'E';
	line4[3] = ok ? 'K' : 'R';
	line4[5] = '-';
	line4[5] = rain_do ? 'R' : '-';
	line4[9] = fan_on ? '1' : '0';

	if (!ok)
	{
		line1[2] = '-';
		line1[3] = '-';
		line1[8] = '-';
		line1[9] = '-';
	}
	/* line3: RAIN:0 RAW:0000 */
	line3[5] = rain_do ? '1' : '0';
	line3[11] = (char)('0' + (rain_raw / 1000) % 10);
	line3[12] = (char)('0' + (rain_raw / 100) % 10);
	line3[13] = (char)('0' + (rain_raw / 10) % 10);
	line3[14] = (char)('0' + (rain_raw % 10));

	OLED_ShowLine(1, line1);
	OLED_ShowLine(2, line2);
	OLED_ShowLine(3, line3);
	OLED_ShowLine(4, line4);
}

static void OLED_ShowPageSmokeTDS(uint16_t smoke_raw, uint8_t smoke_pct, uint16_t tds_ppm, uint8_t fan_on)
{
	char line1[] = "SMOKE SENSOR     ";
	char line2[] = "RAW:0000         ";
	char line3[] = "P:00% TDS:0000   ";
	char line4[] = "PAGE2 F:0        ";

	line2[4] = (char)('0' + (smoke_raw / 1000) % 10);
	line2[5] = (char)('0' + (smoke_raw / 100) % 10);
	line2[6] = (char)('0' + (smoke_raw / 10) % 10);
	line2[7] = (char)('0' + smoke_raw % 10);

	line3[2] = (char)('0' + (smoke_pct / 10) % 10);
	line3[3] = (char)('0' + smoke_pct % 10);
	line3[11] = (char)('0' + (tds_ppm / 1000) % 10);
	line3[12] = (char)('0' + (tds_ppm / 100) % 10);
	line3[13] = (char)('0' + (tds_ppm / 10) % 10);
	line3[14] = (char)('0' + tds_ppm % 10);
	line4[8] = fan_on ? '1' : '0';

	OLED_ShowLine(1, line1);
	OLED_ShowLine(2, line2);
	OLED_ShowLine(3, line3);
	OLED_ShowLine(4, line4);
}


int main ()
{
	  Delay_Init(); 
	  OLED_Init();
	  OLED_Clear();
	  OLED_ShowLine(1, "OLED BOOTING...");
	  Delay_ms(80);
	  DHT11_Init();  
	  LightSensor_Init();
	  SmokeSensor_Init();
	  FlameSensor_Init();
	  TDSSensor_Init();
	  RainSensor_Init();
	  Fan_Init();
	  Buzzer_Init();
	  FillLight_Init();
	  WaterPump_Init();
	  Fertigation_Init();
	  IrrigationPump_Init();
	  /* 用量筒标定后替换（ml/s） */
	  Fertigation_SetFlowCalibration(8.0f, 3.0f);
	  IrrigationPump_SetFlowCalibration(10.0f);
	  Stepper28BYJ_Init();
	  HeaterHumidifier_Init();
	
	
    USART1_Init(9600);
    USART2_Init(9600);
    USART2_SoilSensorRequest(); /* 先发一帧读命令，避免首包肥力区长时间为 0 */
    USART3_Init(9600);
    UART4_Init(9600);
    UART5_Init(115200);
	
	OLED_Clear();
	OLED_ShowPageTempLight(0, 0, 0, 0, 0, 0, 0, 0);
	

	while(1)
	{
		static uint8_t last_temp = 0;
		static uint8_t last_humi = 0;
		static uint8_t has_last = 0;
		static uint16_t dht_elapsed_ms = DHT11_READ_PERIOD_MS;
		static uint16_t page_elapsed_ms = 0;
		static uint8_t dht_ok = 0;
		static uint8_t page_idx = 0;
		static uint16_t light_raw_hist = 0;
		static uint8_t light_pct_hist = 0;
		static uint8_t light_raw_ready = 0;
		static uint8_t light_pct_ready = 0;
		static uint16_t usart3_agri_elapsed_ms = 0;
		static uint16_t usart3_env_elapsed_ms = 0;
		static uint16_t usart2_soil_query_elapsed_ms = 0;
		static uint8_t shade_opened = 0;
		uint8_t usart3_ctrl_len = 0U;
		uint8_t usart3_ctrl_pending = 0U;
		uint8_t ret = 1;
		uint8_t raw_temp = 0;
		uint8_t raw_humi = 0;
		uint16_t light_raw;
		uint8_t light_pct;
		uint16_t smoke_raw;
		uint8_t smoke_pct;
		uint8_t flame_pct;
		uint16_t tds_raw;
		uint16_t tds_ppm;
		float water_temp_c;
		uint8_t rain_state;
		uint16_t rain_raw;
		uint8_t fan_on;

		/* Single read for faster response */
		light_raw = LightSensor_ReadFiltered();
		light_raw = SmoothU16(light_raw, &light_raw_hist, &light_raw_ready);
		light_pct = MapRawToPercentU16(light_raw, LIGHT_RAW_DARK, LIGHT_RAW_BRIGHT, 1U);
		light_pct = SmoothU8(light_pct, &light_pct_hist, &light_pct_ready);
		smoke_raw = SmokeSensor_ReadFiltered();
		smoke_pct = Adc12FullScaleToPercentU16(smoke_raw);
		flame_pct = Adc12FullScaleToPercentU16_Inverted(FlameSensor_ReadFiltered());
		tds_raw = TDSSensor_ReadFiltered();
		rain_raw = RainSensor_ReadFilteredAO();
		rain_state = RainSensor_IsRainingByAO();

		if (dht_elapsed_ms >= DHT11_READ_PERIOD_MS)
		{
			dht_elapsed_ms = 0;
			ret = DHT11_ReadStable(&raw_humi, &raw_temp);
			if (ret == 0)
			{
				if (!has_last)
				{
					temp_val = raw_temp;
					humi_val = raw_humi;
					has_last = 1;
				}
				else
				{
					temp_val = DHT11_FilterTempU8(raw_temp, last_temp);
					humi_val = DHT11_FilterHumiU8(raw_humi, last_humi);
				}
				last_temp = temp_val;
				last_humi = humi_val;
				dht_ok = 1;
			}
			else
			{
				dht_ok = 0;
			}
		}

		water_temp_c = dht_ok ? (float)temp_val : 25.0f;
		tds_ppm = TDSSensor_RawToPPM(tds_raw, water_temp_c);

		/* 有人云：更新保持寄存器快照，并处理可能的 Modbus 轮询 */
		{
			uint8_t tds_pct_mb;
			uint8_t rain_moist_mb;
			uint8_t air_tx;
			uint8_t humi_mb;

			if (USART3_FetchControllerCtrlFrame(g_usart3_ctrl_frame, &usart3_ctrl_len, USART3_CTRL_FRAME_MAX_LEN) != 0U)
			{
				g_usart3_ctrl_frame_len = usart3_ctrl_len;
				usart3_ctrl_pending = 1U;
			}

			tds_pct_mb = (tds_ppm >= TDS_PPM_FOR_FULL_PCT) ? 100U
						 : (uint8_t)(((uint32_t)tds_ppm * 100U) / TDS_PPM_FOR_FULL_PCT);
			rain_moist_mb = Adc12FullScaleToPercentU16_Inverted(rain_raw);
			air_tx = 0U;
			humi_mb = 0U;
			if (dht_ok != 0U)
			{
				air_tx = (temp_val > 100U) ? 100U : temp_val;
				humi_mb = (humi_val > 100U) ? 100U : humi_val;
			}
			UsrFillHolding15(g_usr_hold, dht_ok, air_tx, humi_mb, light_pct, smoke_pct, flame_pct,
							 tds_pct_mb, rain_moist_mb);
			EnvFrameAppendAgriPayload(g_usr_hold);
			USART3_ModbusSlavePoll(g_usr_hold, USR_MODBUS_SLAVE_ID);
		}

		/* 排风扇：湿度 ≥80% 开，<70% 关，中间滞环保持 */
		fan_on = Fan_GetState();
		if (IsCtrlDeviceAuto(CTRL_DEV_FAN) != 0U)
		{
			if (fan_on == 0U)
			{
				if (dht_ok && (humi_val >= FAN_HUMI_ON_TH))
				{
					Fan_Set(1U);
					fan_on = 1U;
				}
			}
			else
			{
				if (!dht_ok || (humi_val < FAN_HUMI_OFF_TH))
				{
					Fan_Set(0U);
					fan_on = 0U;
				}
			}
		}

		/* Humidifier PC5 active-high: on when too dry, off when humid enough */
		if (IsCtrlDeviceAuto(CTRL_DEV_HUMIDIFIER) != 0U)
		{
			if (Humidifier_GetState() == 0U)
			{
				if (dht_ok && (humi_val <= HUMIDIFIER_HUMI_ON_TH))
				{
					Humidifier_Set(1U);
				}
			}
			else
			{
				if (!dht_ok || (humi_val >= HUMIDIFIER_HUMI_OFF_TH))
				{
					Humidifier_Set(0U);
				}
			}
		}

		/* Heater PC4 active-low module: on when cold, off when warm enough */
		if (IsCtrlDeviceAuto(CTRL_DEV_HEATER) != 0U)
		{
			if (Heater_GetState() == 0U)
			{
				if (dht_ok && (temp_val <= HEATER_TEMP_ON_TH))
				{
					Heater_Set(1U);
				}
			}
			else
			{
				if (!dht_ok || (temp_val >= HEATER_TEMP_OFF_TH))
				{
					Heater_Set(0U);
				}
			}
		}

		/* Fill light active-high control by low-light threshold */
		if (IsCtrlDeviceAuto(CTRL_DEV_FILL_LIGHT) != 0U)
		{
			if (FillLight_GetState() == 0U)
			{
				if (light_pct <= FILL_LIGHT_ON_TH)
				{
					FillLight_Set(1U);
				}
			}
			else
			{
				if (light_pct >= FILL_LIGHT_OFF_TH)
				{
					FillLight_Set(0U);
				}
			}
		}

		if (shade_opened == 0U)
		{
			if (light_pct >= SHADE_OPEN_LIGHT_TH)
			{
				Stepper28BYJ_Step(STEPPER_SHADE_HALF_TURN_STEPS);
				Stepper28BYJ_Relax();
				shade_opened = 1U;
			}
		}
		else
		{
			if (light_pct < SHADE_CLOSE_LIGHT_TH)
			{
				Stepper28BYJ_Step(-STEPPER_SHADE_HALF_TURN_STEPS);
				Stepper28BYJ_Relax();
				shade_opened = 0U;
			}
		}

		/* Buzzer active-high alarm: flame OR heavy smoke */
		if (IsCtrlDeviceAuto(CTRL_DEV_BUZZER) != 0U)
		{
			if (Buzzer_GetState() == 0U)
			{
				if ((flame_pct >= BUZZER_FLAME_ON_TH) || (smoke_pct >= BUZZER_SMOKE_ON_TH))
				{
					Buzzer_Set(1U);
				}
			}
			else
			{
				if ((flame_pct <= BUZZER_FLAME_OFF_TH) && (smoke_pct <= BUZZER_SMOKE_OFF_TH))
				{
					Buzzer_Set(0U);
				}
			}
		}

		if (page_elapsed_ms >= 2000U)
		{
			page_elapsed_ms = 0;
			page_idx ^= 1U;
		}

		/* 更新 UART4 环境传感器数组（不含土壤肥力） */
		{
			uint8_t temp_pct = 0U;
			uint8_t humi_tx = 0U;
			uint8_t tds_pct;
			uint8_t rain_moist_pct;
			uint8_t rain_evt_pct;

			if (dht_ok)
			{
				temp_pct = (temp_val > 100U) ? 100U : temp_val;
				humi_tx = humi_val;
			}
			tds_pct = (tds_ppm >= TDS_PPM_FOR_FULL_PCT) ? 100U
					 : (uint8_t)(((uint32_t)tds_ppm * 100U) / TDS_PPM_FOR_FULL_PCT);
			rain_moist_pct = Adc12FullScaleToPercentU16_Inverted(rain_raw);
			rain_evt_pct = rain_state ? 70U : 0U;

			UART4_UpdateEnvSensorArray(temp_pct, humi_tx,
									   light_pct, smoke_pct, flame_pct,
									   tds_pct, rain_moist_pct, rain_evt_pct,
									   Fan_GetState() ? ACT_BYTE_ON : ACT_BYTE_OFF,
									   Humidifier_GetState() ? ACT_BYTE_ON : ACT_BYTE_OFF,
									   Heater_GetState() ? ACT_BYTE_ON : ACT_BYTE_OFF,
									   FillLight_GetState() ? ACT_BYTE_ON : ACT_BYTE_OFF,
									   Buzzer_GetState() ? ACT_BYTE_ON : ACT_BYTE_OFF,
									   WaterPump_GetState(0U) ? ACT_BYTE_ON : ACT_BYTE_OFF,
									   WaterPump_GetState(1U) ? ACT_BYTE_ON : ACT_BYTE_OFF,
									   WaterPump_GetState(2U) ? ACT_BYTE_ON : ACT_BYTE_OFF);
		}

		if (page_idx == 0U)
		{
			OLED_ShowPageTempLight(temp_val, humi_val, light_raw, light_pct, dht_ok, rain_state, rain_raw, fan_on);
		}
		else
		{
			OLED_ShowPageSmokeTDS(smoke_raw, smoke_pct, tds_ppm, fan_on);
		}

		if ((IsCtrlDeviceAuto(CTRL_DEV_PUMP_WATER) != 0U) &&
			(IsCtrlDeviceAuto(CTRL_DEV_PUMP_STOCK) != 0U))
		{
			Fertigation_Tick(100);
		}
		if (IsCtrlDeviceAuto(CTRL_DEV_PUMP_IRR) != 0U)
		{
			Irrigation_Tick(100);
		}
		if (usart3_ctrl_pending != 0U)
		{
			ApplyControllerCtrlFrame(g_usart3_ctrl_frame, g_usart3_ctrl_frame_len);
		}
		ApplyManualOutputs();

		USART2_SoilSensorPoll();

		Delay_ms(100);
		ControllerManualTick100ms();
		dht_elapsed_ms += 100;
		page_elapsed_ms += 100;
		usart3_agri_elapsed_ms += 100;
		usart3_env_elapsed_ms += 100;
		usart2_soil_query_elapsed_ms += 100;
		if (usart2_soil_query_elapsed_ms >= USART2_SOIL_QUERY_PERIOD_MS)
		{
			usart2_soil_query_elapsed_ms = 0;
			USART2_SoilSensorRequest();
		}
		if (usart3_agri_elapsed_ms >= USART3_AGRI_TX_PERIOD_MS)
		{
			usart3_agri_elapsed_ms = 0;

			UsrFillHolding15(g_usr_hold, dht_ok, g_uart4_env_sensor[0], g_uart4_env_sensor[1],
							 g_uart4_env_sensor[2], g_uart4_env_sensor[3], g_uart4_env_sensor[4],
							 g_uart4_env_sensor[5], g_uart4_env_sensor[6]);
			/* 有人云主动上报：11 11 00 + 0x46 协议帧（见 usart3.c USART3_UsrCloudActivePush） */
			USART3_UsrCloudActivePush(g_usr_hold, USR_MODBUS_SLAVE_ID);
		}
		if (usart3_env_elapsed_ms >= USART3_ENV_TX_PERIOD_MS)
		{
			usart3_env_elapsed_ms = 0;
			/* USART3 额外发送一帧环境数据，供非有人云接收端直接抓取。 */
			USART3_SendEnvSensorFrame();
		}
	}
	
	
	

}
