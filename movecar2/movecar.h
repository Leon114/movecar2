#ifndef MOVECAR_H
#define MOVECAR_H

#include "stm32h7xx_hal.h"
#include <stdint.h>

typedef enum {
    CAR_FORWARD,
    CAR_BACKWARD,
    CAR_TURN_LEFT,
    CAR_TURN_RIGHT
} CarMotion;

typedef enum {
    CAR_MODE_IDLE = 0,
    CAR_MODE_MANUAL_VEL,
    CAR_MODE_TRANSLATE_CL,
    CAR_MODE_TURN_YAW,
    CAR_MODE_EXTERNAL
} CarControlMode;

typedef enum {
    CAR_RESULT_OK = 0,
    CAR_RESULT_RUNNING,
    CAR_RESULT_ERR_IMU,
    CAR_RESULT_ERR_CAN,
    CAR_RESULT_ERR_TIMEOUT
} CarMotionResult;

typedef struct {
    float revolutions;
    float rpm;
} CarWheelTarget;

typedef void (*CarCanRxCallback)(uint8_t motor_addr, uint8_t packet_idx,
                                 const uint8_t *data, uint8_t length);

/* Core startup & legacy open-loop APIs (kept 100% compatible) */
/* Array order: ID 1 (LF), ID 2 (RF), ID 3 (RR), ID 4 (LR).
 * 0 = CW when rolling forward, 1 = CCW when rolling forward. */
HAL_StatusTypeDef Car_Start(FDCAN_HandleTypeDef *can,
                            const uint8_t forward_dir[4]);
HAL_StatusTypeDef Car_Move(CarMotion motion, uint16_t rpm, uint8_t acceleration);
HAL_StatusTypeDef Car_Stop(uint8_t acceleration);
HAL_StatusTypeDef Car_PlanTranslation(float angle_deg, float distance_mm,
                                     float speed_mm_s, float wheel_diameter_mm,
                                     CarWheelTarget targets[4]);
HAL_StatusTypeDef Car_Translate(float angle_deg, float distance_mm, float speed_mm_s);
HAL_StatusTypeDef Car_Halt(void); /* Broadcast emergency stop to ALL CAN motors (chassis + crane) */

/* Shared FDCAN bus utilities (used by both chassis and tower crane) */
HAL_StatusTypeDef Car_CanSendExt(uint32_t ext_id, const uint8_t *data,
                                 uint8_t length, uint32_t timeout_ms);
HAL_StatusTypeDef Car_CanSyncTrigger(void);
void Car_CanRegisterRxCallback(CarCanRxCallback cb);
void Car_CanPollRx(void);

/* Body-frame continuous velocity control (mm/s; +vx=fwd, +vy=left, +wz=CCW) */
HAL_StatusTypeDef Car_SetVelocity(float vx_mm_s, float vy_mm_s, float wz_mm_s);
void Car_ResetSlew(void);

/* IMU Yaw PID helper (returns wz in mm/s) */
float Car_ComputeYawWz(float target_yaw_deg, float dt_s, uint8_t reset_pid);

/* Non-blocking IMU closed-loop chassis motions */
HAL_StatusTypeDef Car_StartTranslateClosedLoop(float angle_deg, float distance_mm,
                                               float speed_mm_s, float hold_yaw_deg);
HAL_StatusTypeDef Car_StartTurnToYaw(float target_yaw_deg);
HAL_StatusTypeDef Car_SetManualVelocity(float vx_mm_s, float vy_mm_s, float wz_mm_s,
                                        uint8_t lock_heading);
void Car_SetExternalControl(uint8_t enable);
void Car_AbortMotion(void);
void Car_MotionPoll(void);

CarControlMode Car_GetControlMode(void);
CarMotionResult Car_GetLastResult(void);
float Car_GetTargetYaw(void);

#endif
