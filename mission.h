#ifndef MISSION_H
#define MISSION_H

#include "stm32h7xx_hal.h"
#include <stdint.h>

/* CUMT 4-group 12-digit task code: "g1+g2+g3+g4"
 * Colors: 1=Red, 2=Blue, 3=Green; Rings: 1..3 left-to-right facing zone. */
typedef struct {
    uint8_t valid;
    uint8_t batch1_color[3];      /* Group 1: Batch 1 grab color order */
    uint8_t batch1_ring[3];       /* Group 2: Batch 1 ring # for BOTH Rough & Temp zones */
    uint8_t batch2_color[3];      /* Group 3: Batch 2 grab color order */
    uint8_t batch2_rough_ring[3]; /* Group 4: Batch 2 ring # for Rough zone only */
    uint8_t start_zone;           /* 1 = 启停区1 (top-right), 2 = 启停区2 (bottom-right) */
} CumtTaskCode;

void Mission_InitIO(void);
void Mission_Beep(uint16_t duration_ms);
void Mission_PollIO(void);
uint8_t Mission_IsStartSwitchTriggered(void);

int Mission_ParseTaskString(const char *str);
void Mission_SetTaskDigits(const uint8_t digits[12]);
const CumtTaskCode *Mission_GetTask(void);

/* Returns which ring (1..3) in 暂存区 holds the Batch 1 material of `cumt_color`,
 * so Batch 2 stacks strictly on top of the same color per CUMT rules! */
uint8_t Mission_GetTempStackRingForColor(uint8_t cumt_color);

#endif
