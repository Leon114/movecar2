#include "car_serial.h"
#include "movecar.h"

extern uint32_t bss_start, bss_end;
extern volatile uint32_t car_serial_probe[3];
void Reset_Handler(void);
void SysTick_Handler(void);

__attribute__((used, section(".vectors")))
const uintptr_t vectors[16] = {
    [0] = 0x24080000U,
    [1] = (uintptr_t)Reset_Handler,
    [15] = (uintptr_t)SysTick_Handler
};

void SysTick_Handler(void)
{
    HAL_IncTick();
}

HAL_StatusTypeDef Car_Translate(float angle_deg, float distance_mm, float speed_mm_s)
{
    (void)angle_deg;
    (void)distance_mm;
    (void)speed_mm_s;
    return HAL_ERROR;
}

HAL_StatusTypeDef Car_Halt(void)
{
    return HAL_ERROR;
}

void Reset_Handler(void)
{
    SCB->VTOR = (uint32_t)vectors;
    for (uint32_t *word = &bss_start; word < &bss_end; ++word) {
        *word = 0;
    }
    HAL_Init();
    if (CarSerial_Init() != HAL_OK) {
        for (;;) {}
    }
    for (uint32_t index = 0; index < 3U; ++index) {
        car_serial_probe[index] = 0;
    }
    uint32_t last = HAL_GetTick() - 500U;
    for (;;) {
        CarSerial_Poll();
        if (HAL_GetTick() - last >= 500U) {
            last = HAL_GetTick();
            CarSerial_ReportReady();
        }
    }
}
