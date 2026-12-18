#ifndef STM32H7XX_HAL_CONF_H
#define STM32H7XX_HAL_CONF_H
#define HAL_MODULE_ENABLED
#define HAL_CORTEX_MODULE_ENABLED
#define HAL_DMA_MODULE_ENABLED
#define HAL_GPIO_MODULE_ENABLED
#define HAL_RCC_MODULE_ENABLED
#define HAL_FDCAN_MODULE_ENABLED
#define HAL_I2C_MODULE_ENABLED
#define HSE_VALUE 25000000U
#define HSE_STARTUP_TIMEOUT 100U
#define LSE_STARTUP_TIMEOUT 5000U
#define HSI_VALUE 64000000U
#define CSI_VALUE 4000000U
#define LSE_VALUE 32768U
#define LSI_VALUE 32000U
#define EXTERNAL_CLOCK_VALUE 12288000U
#define TICK_INT_PRIORITY 15U
#define USE_RTOS 0U
#define USE_HAL_FDCAN_REGISTER_CALLBACKS 0U
#define USE_HAL_I2C_REGISTER_CALLBACKS 0U
#define assert_param(expr) ((void)0U)
#include "stm32h7xx_hal_rcc.h"
#include "stm32h7xx_hal_flash.h"
#include "stm32h7xx_hal_dma.h"
#include "stm32h7xx_hal_gpio.h"
#include "stm32h7xx_hal_cortex.h"
#include "stm32h7xx_hal_fdcan.h"
#include "stm32h7xx_hal_i2c.h"
#endif
