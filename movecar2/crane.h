#ifndef CRANE_H
#define CRANE_H

#include "stm32h7xx_hal.h"
#include <stdint.h>

typedef enum {
    CRANE_STATE_IDLE = 0,
    CRANE_STATE_BUSY,
    CRANE_STATE_HOMING,
    CRANE_STATE_ERROR
} CraneState;

typedef enum {
    CRANE_INSPECT_COARSE = 0,
    CRANE_INSPECT_FINE = 1,
    CRANE_INSPECT_STACK = 2,
    CRANE_INSPECT_TURNTABLE = 3
} CraneInspectStage;

typedef enum {
    CRANE_AXIS_YAW = 0,
    CRANE_AXIS_R   = 1,
    CRANE_AXIS_Z   = 2
} CraneAxis;

typedef struct {
    CraneState state;
    float yaw_deg;
    float r_mm;
    float z_mm;
    uint16_t claw_us;
    uint8_t homed;
    uint8_t enc_mask;         /* bit0=Yaw(ID5), bit1=R(ID6), bit2=Z(ID7) live 0x36 valid */
    uint8_t tray_occupied[3]; /* Fixed 3 trays occupancy tracker (0=empty, 1..3=CUMT color) */
    uint8_t last_error;       /* 0=OK, 1=CAN, 2=TIMEOUT, 3=LIMIT */
} CraneStatus;

HAL_StatusTypeDef Crane_Init(void);
void Crane_Poll(void);
const CraneStatus *Crane_GetStatus(void);
uint8_t Crane_IsIdle(void);

/* Direct low-level & safety controls */
void Crane_SetClawUs(uint16_t pulse_us);
HAL_StatusTypeDef Crane_StopAll(void);
HAL_StatusTypeDef Crane_ClearStallAll(void);
HAL_StatusTypeDef Crane_SetCurrentAsZero(void);
HAL_StatusTypeDef Crane_ZeroYawOnly(void);
HAL_StatusTypeDef Crane_HomeAll(void);

/* Safe collision-free cylindrical move (lifts Z to safe height before slew) */
HAL_StatusTypeDef Crane_MoveSafe(float yaw_deg, float r_mm, float z_mm);
/* Direct move (for small R/Z adjustments during turntable tracking) */
HAL_StatusTypeDef Crane_MoveDirect(float yaw_deg, float r_mm, float z_mm);
/* Single-axis relative move (Emm 0xFD mode=0x02 relative to current real-time pos) */
HAL_StatusTypeDef Crane_MoveAxisRelative(CraneAxis axis, float delta);

/* High-level fixed 3-tray & ring operations */
HAL_StatusTypeDef Crane_GotoInspect(CraneInspectStage stage);
HAL_StatusTypeDef Crane_GotoTray(uint8_t tray_slot_0to2, uint8_t lower_to_tray);
HAL_StatusTypeDef Crane_GotoRing(uint8_t ring_1to3, uint8_t is_stack_top, uint8_t lower_to_ring);
HAL_StatusTypeDef Crane_PickRingToTray(uint8_t ring_1to3, uint8_t tray_slot_0to2, uint8_t is_stack_top);
HAL_StatusTypeDef Crane_PlaceTrayToRing(uint8_t tray_slot_0to2, uint8_t ring_1to3, uint8_t is_stack_top);
HAL_StatusTypeDef Crane_PickTurntableToTray(uint8_t tray_slot_0to2);

#endif
