#include "oled.h"
#include <string.h>

#define OLED_SCL GPIO_PIN_12
#define OLED_SDA GPIO_PIN_13

static uint8_t address;
static uint8_t frame[1U + OLED_WIDTH * OLED_HEIGHT / 8U];

static void bus_delay(void)
{
    uint32_t cycles = SystemCoreClock / 200000U;
    uint32_t start = DWT->CYCCNT;
    while ((DWT->CYCCNT - start) < cycles) {}
}

static HAL_StatusTypeDef release_clock(void)
{
    GPIOD->BSRR = OLED_SCL;
    uint32_t start = HAL_GetTick();
    while ((GPIOD->IDR & OLED_SCL) == 0U) {
        if ((HAL_GetTick() - start) >= 2U) {
            return HAL_TIMEOUT;
        }
    }
    bus_delay();
    return HAL_OK;
}

static HAL_StatusTypeDef write_byte(uint8_t value)
{
    for (uint8_t mask = 0x80U; mask != 0U; mask >>= 1U) {
        GPIOD->BSRR = (value & mask) ? OLED_SDA : ((uint32_t)OLED_SDA << 16U);
        bus_delay();
        if (release_clock() != HAL_OK) {
            return HAL_TIMEOUT;
        }
        GPIOD->BSRR = (uint32_t)OLED_SCL << 16U;
    }
    GPIOD->BSRR = OLED_SDA;
    bus_delay();
    if (release_clock() != HAL_OK) {
        return HAL_TIMEOUT;
    }
    uint32_t nack = GPIOD->IDR & OLED_SDA;
    GPIOD->BSRR = (uint32_t)OLED_SCL << 16U;
    return nack ? HAL_ERROR : HAL_OK;
}

static HAL_StatusTypeDef transfer(uint8_t device, const uint8_t *bytes, uint16_t count)
{
    GPIOD->BSRR = OLED_SDA;
    HAL_StatusTypeDef status = release_clock();
    if (status != HAL_OK || (GPIOD->IDR & OLED_SDA) == 0U) {
        return status != HAL_OK ? status : HAL_BUSY;
    }
    GPIOD->BSRR = (uint32_t)OLED_SDA << 16U;
    bus_delay();
    GPIOD->BSRR = (uint32_t)OLED_SCL << 16U;
    status = write_byte((uint8_t)(device << 1U));
    for (uint16_t index = 0; index < count && status == HAL_OK; ++index) {
        status = write_byte(bytes[index]);
    }
    GPIOD->BSRR = (uint32_t)(OLED_SDA | OLED_SCL) << 16U;
    bus_delay();
    HAL_StatusTypeDef stop_status = release_clock();
    GPIOD->BSRR = OLED_SDA;
    bus_delay();
    return status == HAL_OK ? stop_status : status;
}

HAL_StatusTypeDef OLED_Init(void)
{
    static const uint8_t setup[] = {
        0x00, 0xAE, 0xD5, 0x80, 0xA8, 0x3F, 0xD3, 0x00, 0x40,
        0x8D, 0x14, 0x20, 0x00, 0xA1, 0xC8, 0xDA, 0x12,
        0x81, 0x7F, 0xD9, 0xF1, 0xDB, 0x40, 0xA4, 0xA6, 0x2E
    };
    static const uint8_t display_on[] = {0x00, 0xAF};
    GPIO_InitTypeDef pins = {
        .Pin = OLED_SCL | OLED_SDA,
        .Mode = GPIO_MODE_OUTPUT_OD,
        .Pull = GPIO_PULLUP,
        .Speed = GPIO_SPEED_FREQ_LOW
    };

    address = 0;
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    uint32_t start = DWT->CYCCNT;
    __NOP();
    if (DWT->CYCCNT == start) {
        return HAL_ERROR;
    }
    __HAL_RCC_GPIOD_CLK_ENABLE();
    GPIOD->BSRR = OLED_SDA | OLED_SCL;
    HAL_GPIO_Init(GPIOD, &pins);
    HAL_Delay(50U);

    HAL_StatusTypeDef status = transfer(0x3CU, NULL, 0U);
    if (status == HAL_OK) {
        address = 0x3CU;
    } else if (status == HAL_ERROR) {
        status = transfer(0x3DU, NULL, 0U);
        if (status == HAL_OK) {
            address = 0x3DU;
        }
    }
    if (status == HAL_OK) {
        status = transfer(address, setup, sizeof(setup));
    }
    if (status == HAL_OK) {
        OLED_Clear();
        status = OLED_Refresh();
    }
    if (status == HAL_OK) {
        status = transfer(address, display_on, sizeof(display_on));
    }
    if (status != HAL_OK) {
        address = 0;
    }
    return status;
}

HAL_StatusTypeDef OLED_Refresh(void)
{
    static const uint8_t window[] = {0x00, 0x21, 0x00, OLED_WIDTH - 1U,
                                           0x22, 0x00, OLED_HEIGHT / 8U - 1U};
    if (address == 0U) {
        return HAL_ERROR;
    }
    HAL_StatusTypeDef status = transfer(address, window, sizeof(window));
    if (status != HAL_OK) {
        return status;
    }
    frame[0] = 0x40U;
    return transfer(address, frame, sizeof(frame));
}

void OLED_Clear(void)
{
    memset(&frame[1], 0, sizeof(frame) - 1U);
}

void OLED_SetPixel(uint16_t x, uint16_t y, uint8_t lit)
{
    if (x >= OLED_WIDTH || y >= OLED_HEIGHT) {
        return;
    }
    uint16_t index = 1U + x + (y / 8U) * OLED_WIDTH;
    uint8_t mask = (uint8_t)(1U << (y % 8U));
    if (lit) {
        frame[index] |= mask;
    } else {
        frame[index] &= (uint8_t)~mask;
    }
}
