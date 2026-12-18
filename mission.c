#include "mission.h"
#include "car_config.h"
#include <string.h>

static CumtTaskCode task;
static uint32_t beep_end_ms;
static uint8_t beep_active;
static uint8_t start_prev;
static uint32_t start_debounce_ms;
static uint8_t start_triggered;

void Mission_InitIO(void)
{
    GPIO_InitTypeDef gpio = {0};
    memset(&task, 0, sizeof(task));
    task.start_zone = 1U;

    /* Default sample task code (132+231+213+132) until overwritten by QR or PC */
    static const uint8_t def_digits[12] = {1, 3, 2, 2, 3, 1, 2, 1, 3, 1, 3, 2};
    Mission_SetTaskDigits(def_digits);
    task.valid = 0U; /* Mark not yet scanned */

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOE_CLK_ENABLE();

    /* PA0 = CN2 一键启动开关 */
    gpio.Pin = GPIO_PIN_0;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = START_KEY_ACTIVE_LOW ? GPIO_PULLUP : GPIO_PULLDOWN;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOA, &gpio);

    /* PE5 = BUZ1 蜂鸣器 (via Q1 NMOS, active-high) */
    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_5, GPIO_PIN_RESET);
    gpio.Pin = GPIO_PIN_5;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOE, &gpio);

    start_prev = 0U;
    start_triggered = 0U;
}

void Mission_Beep(uint16_t duration_ms)
{
    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_5, GPIO_PIN_SET);
    beep_active = 1U;
    beep_end_ms = HAL_GetTick() + duration_ms;
}

void Mission_PollIO(void)
{
    uint32_t now = HAL_GetTick();
    if (beep_active && (int32_t)(now - beep_end_ms) >= 0) {
        HAL_GPIO_WritePin(GPIOE, GPIO_PIN_5, GPIO_PIN_RESET);
        beep_active = 0U;
    }

    GPIO_PinState pin = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0);
    uint8_t pressed = START_KEY_ACTIVE_LOW ? (pin == GPIO_PIN_RESET) : (pin == GPIO_PIN_SET);
    if (pressed && !start_prev && (now - start_debounce_ms) > 50U) {
        start_triggered = 1U;
        start_debounce_ms = now;
        Mission_Beep(80U);
    }
    start_prev = pressed;
}

uint8_t Mission_IsStartSwitchTriggered(void)
{
    uint8_t t = start_triggered;
    start_triggered = 0U;
    return t;
}

static uint8_t valid_perm3(const uint8_t d[3])
{
    uint8_t mask = 0U;
    for (uint8_t i = 0; i < 3U; ++i) {
        if (d[i] < 1U || d[i] > 3U) { return 0U; }
        mask |= (uint8_t)(1U << d[i]);
    }
    return (mask == 0x0EU) ? 1U : 0U;
}

void Mission_SetTaskDigits(const uint8_t digits[12])
{
    if (digits == NULL) { return; }
    if (!valid_perm3(&digits[0]) || !valid_perm3(&digits[3]) ||
        !valid_perm3(&digits[6]) || !valid_perm3(&digits[9])) {
        return;
    }
    memcpy(task.batch1_color,      &digits[0], 3U);
    memcpy(task.batch1_ring,       &digits[3], 3U);
    memcpy(task.batch2_color,      &digits[6], 3U);
    memcpy(task.batch2_rough_ring, &digits[9], 3U);
    task.valid = 1U;
}

int Mission_ParseTaskString(const char *str)
{
    /* Expected format: "132+231+213+132" (15 chars) */
    if (str == NULL || strlen(str) != 15U) {
        return -1;
    }
    if (str[3] != '+' || str[7] != '+' || str[11] != '+') {
        return -1;
    }
    uint8_t d[12];
    const uint8_t offsets[12] = {0, 1, 2, 4, 5, 6, 8, 9, 10, 12, 13, 14};
    for (uint8_t i = 0; i < 12U; ++i) {
        char c = str[offsets[i]];
        if (c < '1' || c > '3') { return -1; }
        d[i] = (uint8_t)(c - '0');
    }
    if (!valid_perm3(&d[0]) || !valid_perm3(&d[3]) ||
        !valid_perm3(&d[6]) || !valid_perm3(&d[9])) {
        return -1;
    }
    Mission_SetTaskDigits(d);
    return 0;
}

const CumtTaskCode *Mission_GetTask(void)
{
    return &task;
}

uint8_t Mission_GetTempStackRingForColor(uint8_t cumt_color)
{
    for (uint8_t i = 0; i < 3U; ++i) {
        if (task.batch1_color[i] == cumt_color) {
            return task.batch1_ring[i];
        }
    }
    return 0U;
}
