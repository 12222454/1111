#ifndef __TDS_SENSOR_H
#define __TDS_SENSOR_H

#include "stm32f4xx.h"

void TDSSensor_Init(void);
uint16_t TDSSensor_ReadRaw(void);
uint16_t TDSSensor_ReadFiltered(void);
uint16_t TDSSensor_RawToPPM(uint16_t raw, float temp_c);

#endif
