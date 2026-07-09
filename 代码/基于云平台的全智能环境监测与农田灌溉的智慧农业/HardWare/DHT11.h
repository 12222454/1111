#ifndef __DHT11_H
#define __DHT11_H

#include <stm32f4xx.h>

void DHT11_Init(void);
uint8_t DHT11_Read(uint8_t *humi, uint8_t *temp);
uint8_t DHT11_read(uint8_t *humi, uint8_t *temp); /* backward compatible */

#endif
