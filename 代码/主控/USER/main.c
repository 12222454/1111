/* ========================= 工程功能与引脚使用说明（STM32F407VE）========================
 *
 * 一、工程当前主要功能说明
 * 1、USART1（串口1）具备发送与接收功能：
 *    （1）接收第一组数据，包头为 01 46。
 *         按协议长度字段接收完整一帧后，原样存入数组1（FRAME1_BUF）。
 *         不对数据内容做修改，确保收到什么就转发什么。
 *    （2）接收第二组数据，包头为 AA BB，包尾为 FE FF。
 *         接收完成后存入数组2（FRAME2_BUF）。
 *    （3）发送由 UART4 接收控制数据后组装出的执行器控制帧。
 *         发送格式为：00 00 01 AA BB 数据1 数据2 FE FF。
 *
 * 2、UART4（串口4）用于接收执行器控制数据：
 *    （1）接收格式：FF 数据1 数据2 FE。
 *    （2）去掉包头 FF 和包尾 FE 后，提取中间两位有效数据。
 *    （3）将这两位数据组装成执行器控制帧：
 *         00 00 01 AA BB 数据1 数据2 FE FF。
 *    （4）组装后的执行器控制帧通过 USART1（串口1）发送出去。
 *    （5）同时将这两位数据组装成 ESP-12F 控制器状态帧：
 *         EE FF 数据1 数据2 FF FF。
 *         该状态帧通过 USART3（串口3）发送出去。
 *
 * 3、主循环同时处理多路数据：
 *    （1）数组1（FRAME1_BUF）接收完成后，通过 USART2（串口2）发送出去。
 *    （2）数组2（FRAME2_BUF）接收完成后，通过 UART4（串口4）和 USART3（串口3）各发送一份。
 *    （3）执行器控制帧（EXEC_CTRL_FRAME）组装完成后，通过 USART1（串口1）发送出去。
 *    （4）ESP-12F 控制器状态帧（ESP12F_CTRL_STATE_FRAME）组装完成后，通过 USART3（串口3）发送出去。
 *
 * 4、USART3、UART5 当前已完成初始化，
 *    便于后续扩展通信、调试或接入其他模块。
 *
 * 二、当前工程已使用引脚说明
 * 1、OLED 显示屏（软件 I2C）
 *    - PB8  ：SCL，OLED 时钟线
 *    - PB9  ：SDA，OLED 数据线
 *
 * 2、串口1 USART1
 *    - PA9  ：TX，串口1发送引脚
 *    - PA10 ：RX，串口1接收引脚
 *    - 用途：接收两组协议数据，并发送执行器控制帧
 *
 * 3、串口2 USART2
 *    - PD5  ：TX，串口2发送引脚
 *    - PD6  ：RX，串口2接收引脚
 *    - 用途：发送数组1（FRAME1_BUF）中的原始数据
 *
 * 4、串口3 USART3
 *    - PB10 ：TX，串口3发送引脚
 *    - PB11 ：RX，串口3接收引脚
 *    - 用途：发送数组2（FRAME2_BUF）中的数据备份，并发送 ESP-12F 控制器状态帧
 *
 * 5、串口4 UART4
 *    - PC10 ：TX，串口4发送引脚
 *    - PC11 ：RX，串口4接收引脚
 *    - 用途：接收控制数据，并发送数组2（FRAME2_BUF）中的数据
 *
 * 6、串口5 UART5
 *    - PC12 ：TX，串口5发送引脚
 *    - PD2  ：RX，串口5接收引脚
 *    - 用途：当前仅初始化，暂未在主循环中使用
 *
 * 三、当前已占用 GPIO 汇总
 *    - GPIOA：PA9、PA10
 *    - GPIOB：PB8、PB9、PB10、PB11
 *    - GPIOC：PC10、PC11、PC12
 *    - GPIOD：PD2、PD5、PD6
 *
 * 四、程序中涉及的主要数据说明
 *    - FRAME1_BUF        ：数组1，存放包头为 01 46 的原始数据帧
 *    - FRAME1_CNT        ：数组1当前接收长度
 *    - FRAME1_READY      ：数组1接收完成标志
 *    - FRAME2_BUF        ：数组2，存放包头为 AA BB、包尾为 FE FF 的数据帧
 *    - FRAME2_CNT        ：数组2当前接收长度
 *    - FRAME2_READY      ：数组2接收完成标志
 *    - UART4_RX_BUF      ：串口4接收到的原始控制数据帧，格式为 FF 数据1 数据2 FE
 *    - CTRL_DATA_BUF     ：从串口4原始控制帧中提取出的两位有效数据
 *    - EXEC_CTRL_FRAME   ：执行器控制帧，格式为 00 00 01 AA BB 数据1 数据2 FE FF
 *    - EXEC_CTRL_FRAME_READY：执行器控制帧组装完成标志
 *    - ESP12F_CTRL_STATE_FRAME：ESP-12F控制器状态帧，格式为 EE FF 数据1 数据2 FF FF
 *    - ESP12F_CTRL_STATE_FRAME_READY：ESP-12F控制器状态帧组装完成标志
 *
 * ================================================================================ */
#include "stm32f4xx.h"                  // Device header
#include "usart1.h"
#include "usart2.h"
#include "usart3.h"
#include "uart4.h"
#include "uart5.h"

#include "delay.h"

int main(void)
{
	uint8_t tx1[FRAME1_BUF_SIZE];
	uint8_t tx2[FRAME2_BUF_SIZE];
	uint8_t exec_tx[EXEC_CTRL_FRAME_BUF_SIZE];
	uint8_t esp12f_tx[ESP12F_CTRL_STATE_FRAME_BUF_SIZE];
	uint16_t len1;
	uint16_t len2;
	uint16_t exec_len;
	uint16_t esp12f_len;
	uint16_t i;

	Delay_Init();
	USART1_Init(9600);
	USART2_Init(115200);
	USART3_Init(115200);
	UART4_Init(115200);
	UART5_Init(115200);

	while (1)
	{
		__disable_irq();
		if (FRAME1_READY != 0U)
		{
			len1 = FRAME1_CNT;
			for (i = 0U; i < len1; i++)
			{
				tx1[i] = FRAME1_BUF[i];
			}
			FRAME1_CNT = 0U;
			FRAME1_READY = 0U;
		}
		else
		{
			len1 = 0U;
		}

		if (FRAME2_READY != 0U)
		{
			len2 = FRAME2_CNT;
			for (i = 0U; i < len2; i++)
			{
				tx2[i] = FRAME2_BUF[i];
			}
			FRAME2_CNT = 0U;
			FRAME2_READY = 0U;
		}
		else
		{
			len2 = 0U;
		}

		if (EXEC_CTRL_FRAME_READY != 0U)
		{
			exec_len = EXEC_CTRL_FRAME_CNT;
			for (i = 0U; i < exec_len; i++)
			{
				exec_tx[i] = EXEC_CTRL_FRAME[i];
			}
			EXEC_CTRL_FRAME_CNT = 0U;
			EXEC_CTRL_FRAME_READY = 0U;
		}
		else
		{
			exec_len = 0U;
		}

		if (ESP12F_CTRL_STATE_FRAME_READY != 0U)
		{
			esp12f_len = ESP12F_CTRL_STATE_FRAME_CNT;
			for (i = 0U; i < esp12f_len; i++)
			{
				esp12f_tx[i] = ESP12F_CTRL_STATE_FRAME[i];
			}
			ESP12F_CTRL_STATE_FRAME_CNT = 0U;
			ESP12F_CTRL_STATE_FRAME_READY = 0U;
			UART4_RX_CNT = 0U;
			UART4_RX_READY = 0U;
			CTRL_DATA_CNT = 0U;
			CTRL_DATA_READY = 0U;
		}
		else
		{
			esp12f_len = 0U;
		}
		__enable_irq();

		if (len1 > 0U)
		{
			USART2_SendBuffer(tx1, len1);
		}

		if (len2 > 0U)
		{
			UART4_SendBuffer(tx2, len2);
			USART3_SendBuffer(tx2, len2);
		}

		if (exec_len > 0U)
		{
			USART1_SendExecCtrlFrame(exec_tx, exec_len);
		}

		if (esp12f_len > 0U)
		{
			USART3_SendBuffer(esp12f_tx, esp12f_len);
		}

		Delay_ms(10);
	}

}
