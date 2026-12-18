#ifndef OLED_H
#define OLED_H

#include "stm32h7xx_hal.h"

#define OLED_WIDTH 128U
#define OLED_HEIGHT 64U

HAL_StatusTypeDef OLED_Init(void);
HAL_StatusTypeDef OLED_Refresh(void);
void OLED_Clear(void);
void OLED_SetPixel(uint16_t x, uint16_t y, uint8_t lit);

#endif
