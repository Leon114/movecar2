#ifndef VISION_H
#define VISION_H

#include "stm32h7xx_hal.h"
#include <stdint.h>

/* CUMT competition color codes (1=Red, 2=Blue, 3=Green) */
#define CUMT_COLOR_NONE  0U
#define CUMT_COLOR_RED   1U
#define CUMT_COLOR_BLUE  2U
#define CUMT_COLOR_GREEN 3U

typedef enum {
    VIS_ALIGN_IDLE = 0,
    VIS_ALIGN_RING_DUAL,    /* Two-stage: Coarse -> Crane Z-drop -> Fine 3-ring alignment */
    VIS_ALIGN_STACK,        /* High-elevation 3-material alignment for stacking */
    VIS_ALIGN_MATERIAL,     /* Single-color material alignment with IMU yaw lock */
    VIS_ALIGN_TURNTABLE     /* Turntable station-dwell & fine tracking alignment */
} VisionAlignMode;

typedef enum {
    VIS_STATUS_IDLE = 0,
    VIS_STATUS_RUNNING,
    VIS_STATUS_CONVERGED,
    VIS_STATUS_TIMEOUT,
    VIS_STATUS_LOST,
    VIS_STATUS_ERR_CRANE,
    VIS_STATUS_ERR_CAN
} VisionAlignStatus;

typedef struct {
    uint8_t  mode;           /* Last received packet unit (0x01,0x02,0x03,0x04,0x08,0x09) */
    uint8_t  color;          /* CUMT color ID (1=R, 2=B, 3=G) */
    uint16_t x;              /* Target pixel X (320x240) */
    uint16_t y;              /* Target pixel Y (320x240) */
    int16_t  tilt_dy;        /* Signed left_y - right_y (px) for 3-ring / 3-material yaw */
    uint8_t  order_code;     /* Optional 1..6 left->right order code from 0x08 */
    uint8_t  qr_valid;
    uint8_t  qr_digits[12];  /* CUMT 4x3 task code digits (1..3) */
    uint32_t frame_seq;      /* Monotonic counter incremented on every valid packet */
    uint32_t rx_tick_ms;     /* HAL_GetTick() of last valid packet */
    uint32_t err_count;
} VisionData;

HAL_StatusTypeDef Vision_Init(void);
void Vision_UartIrqHandler(void);
void Vision_Poll(void);

/* Send 4-byte mode switch command to MaixCAM/Jetson */
HAL_StatusTypeDef Vision_SendMode(uint8_t unit, uint8_t cumt_color);

/* Inject a simulated frame from PC Debug GUI for bench PID tuning */
void Vision_InjectSimulatedFrame(uint8_t mode, uint16_t x, uint16_t y,
                                 int16_t tilt_dy, uint8_t cumt_color);

/* Vision closed-loop alignment controller */
HAL_StatusTypeDef Vision_AlignStart(VisionAlignMode mode, uint8_t cumt_color,
                                    uint8_t anchor_imu_yaw, float expected_world_yaw_deg);
void Vision_AlignAbort(void);

const VisionData *Vision_GetData(void);
uint8_t Vision_IsFresh(void);
VisionAlignMode Vision_GetAlignMode(void);
VisionAlignStatus Vision_GetAlignStatus(void);
uint8_t Vision_GetAlignStage(void);

#endif
