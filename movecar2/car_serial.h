#ifndef CAR_SERIAL_H
#define CAR_SERIAL_H

#include "stm32h7xx_hal.h"

HAL_StatusTypeDef CarSerial_Init(void);
void CarSerial_ReportReady(void);
void CarSerial_Poll(void);
void CarSerial_IrqHandler(void);

#endif
