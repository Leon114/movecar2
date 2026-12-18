#ifndef IMU_H30_H
#define IMU_H30_H

#include "stm32h7xx_hal.h"
#include <stdint.h>

typedef struct {
    float pitch_deg;
    float roll_deg;
    float yaw_raw_deg;       /* Signed H30 yaw before software zero offset */
    float yaw_deg;           /* Relative yaw wrapped to (-180, +180], +CCW */
    float yaw_unwrapped_deg; /* Continuous multi-turn yaw, +CCW */
    float gx_deg_s;
    float gy_deg_s;
    float gz_deg_s;          /* Signed yaw angular rate (+CCW), used as PID D-term */
    uint32_t rx_count;
    uint32_t err_count;
    uint32_t last_rx_ms;
    uint8_t  valid;
    uint8_t  initialized;
} ImuData;

HAL_StatusTypeDef IMU_Init(void);
void IMU_Poll(void);
const ImuData *IMU_GetData(void);
uint8_t IMU_IsHealthy(void);

/* Software zeroing & visual re-anchoring (works in both I2C and UART modes) */
void IMU_ZeroYaw(void);
void IMU_AnchorYaw(float known_world_yaw_deg);

/* Shortest signed angular difference wrapped to (-180, +180] */
float IMU_Wrap180(float angle_deg);

/* Optional UART-only H30 Flash config commands (no-op in read-only I2C mode) */
HAL_StatusTypeDef IMU_SendStaticGyroCalib(void);
HAL_StatusTypeDef IMU_SetVruMode(void);

/* Called from EXTI9_5_IRQHandler (I2C mode) or UART4_IRQHandler (UART mode) */
void IMU_ExtiCallback(void);
void IMU_UartIrqHandler(void);

#endif
