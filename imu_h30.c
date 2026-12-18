#include "imu_h30.h"
#include "car_config.h"
#include "car_params.h"
#include <math.h>
#include <string.h>

static ImuData imu;
static float yaw_offset_deg;
static uint8_t yaw_offset_init;
static float prev_yaw_raw_deg;

static inline int32_t read_le_i32(const uint8_t *p)
{
    return (int32_t)((uint32_t)p[0] |
                     ((uint32_t)p[1] << 8U) |
                     ((uint32_t)p[2] << 16U) |
                     ((uint32_t)p[3] << 24U));
}

float IMU_Wrap180(float angle_deg)
{
    float wrapped = fmodf(angle_deg + 180.0f, 360.0f);
    if (wrapped < 0.0f) {
        wrapped += 360.0f;
    }
    return wrapped - 180.0f;
}

static void update_euler_and_gyro(float pitch, float roll, float yaw_h30,
                                  float gx, float gy, float gz_h30)
{
    float sign = (g_params.imu_yaw_sign < 0.0f) ? -1.0f : 1.0f;
    float yaw_signed = IMU_Wrap180(yaw_h30 * sign);
    float gz_signed = gz_h30 * sign;

    if (!yaw_offset_init) {
        yaw_offset_deg = yaw_signed;
        prev_yaw_raw_deg = yaw_signed;
        imu.yaw_unwrapped_deg = 0.0f;
        yaw_offset_init = 1U;
    } else {
        float delta = IMU_Wrap180(yaw_signed - prev_yaw_raw_deg);
        imu.yaw_unwrapped_deg += delta;
        prev_yaw_raw_deg = yaw_signed;
    }

    imu.pitch_deg = pitch;
    imu.roll_deg = roll;
    imu.yaw_raw_deg = yaw_signed;
    imu.yaw_deg = IMU_Wrap180(yaw_signed - yaw_offset_deg);
    imu.gx_deg_s = gx;
    imu.gy_deg_s = gy;
    imu.gz_deg_s = gz_signed;
    imu.last_rx_ms = HAL_GetTick();
    imu.valid = 1U;
    ++imu.rx_count;
}

#if IMU_H30_MODE == IMU_H30_MODE_I2C

static I2C_HandleTypeDef hi2c1;
static volatile uint8_t drdy_flag;
static uint32_t consec_i2c_err;

static void i2c1_bus_recover(void)
{
    GPIO_InitTypeDef gpio = {0};
    __HAL_RCC_GPIOB_CLK_ENABLE();

    /* Temporarily drive PB8 (SCL) and PB9 (SDA) as open-drain outputs to free a stuck slave */
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8 | GPIO_PIN_9, GPIO_PIN_SET);
    gpio.Pin = GPIO_PIN_8 | GPIO_PIN_9;
    gpio.Mode = GPIO_MODE_OUTPUT_OD;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &gpio);

    if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_9) == GPIO_PIN_RESET) {
        for (uint8_t i = 0; i < 9U; ++i) {
            HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_RESET);
            for (volatile uint32_t d = 0; d < 200U; ++d) {}
            HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_SET);
            for (volatile uint32_t d = 0; d < 200U; ++d) {}
        }
        /* Generate STOP: SDA low -> SCL high -> SDA high */
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_RESET);
        for (volatile uint32_t d = 0; d < 200U; ++d) {}
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8, GPIO_PIN_SET);
        for (volatile uint32_t d = 0; d < 200U; ++d) {}
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_SET);
    }
}

static HAL_StatusTypeDef i2c1_init_hw(void)
{
    GPIO_InitTypeDef gpio = {0};

    i2c1_bus_recover();

    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_I2C1_CLK_ENABLE();
    __HAL_RCC_I2C1_CONFIG(RCC_I2C1CLKSOURCE_D2PCLK1);

    /* PB8 = I2C1_SCL (AF4), PB9 = I2C1_SDA (AF4) */
    gpio.Pin = GPIO_PIN_8 | GPIO_PIN_9;
    gpio.Mode = GPIO_MODE_AF_OD;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = GPIO_AF4_I2C1;
    HAL_GPIO_Init(GPIOB, &gpio);

    /* PB7 = INT (Data Ready rising-edge pulse, 200 us high; H30 has 10k pull-down) */
    gpio.Pin = GPIO_PIN_7;
    gpio.Mode = GPIO_MODE_IT_RISING;
    gpio.Pull = GPIO_PULLDOWN;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    gpio.Alternate = 0U;
    HAL_GPIO_Init(GPIOB, &gpio);

    hi2c1.Instance = I2C1;
    /* 64 MHz D2PCLK1 -> 400 kHz Fast Mode (PRESC=7, SCLDEL=3, SDADEL=1, SCLH=6, SCLL=11) */
    hi2c1.Init.Timing = 0x7031060BU;
    hi2c1.Init.OwnAddress1 = 0U;
    hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
    hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    hi2c1.Init.OwnAddress2 = 0U;
    hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
    hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;

    if (HAL_I2C_DeInit(&hi2c1) != HAL_OK) {
        return HAL_ERROR;
    }
    if (HAL_I2C_Init(&hi2c1) != HAL_OK) {
        return HAL_ERROR;
    }
    (void)HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE);
    (void)HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0U);

    HAL_NVIC_SetPriority(EXTI9_5_IRQn, 5U, 0U);
    HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);
    return HAL_OK;
}

HAL_StatusTypeDef IMU_Init(void)
{
    memset(&imu, 0, sizeof(imu));
    yaw_offset_deg = 0.0f;
    yaw_offset_init = 0U;
    drdy_flag = 0U;
    consec_i2c_err = 0U;
    if (i2c1_init_hw() != HAL_OK) {
        return HAL_ERROR;
    }
    imu.initialized = 1U;
    return HAL_OK;
}

void IMU_ExtiCallback(void)
{
    drdy_flag = 1U;
}

void IMU_UartIrqHandler(void) {}

void IMU_Poll(void)
{
    if (!imu.initialized || !drdy_flag) {
        return;
    }
    /* Clear flag immediately before I2C transfer (fixes WHEELTEC F103 example bug) */
    drdy_flag = 0U;

    uint8_t euler_raw[12];
    uint8_t gyro_raw[12];

    /* YIS106 requires reading within 5 ms after INT rising edge */
    if (HAL_I2C_Mem_Read(&hi2c1, IMU_H30_I2C_ADDR_8BIT, 0x40U,
                         I2C_MEMADD_SIZE_8BIT, euler_raw, sizeof(euler_raw), 3U) != HAL_OK) {
        ++imu.err_count;
        if (++consec_i2c_err >= 20U) {
            consec_i2c_err = 0U;
            (void)i2c1_init_hw();
        }
        return;
    }
    if (HAL_I2C_Mem_Read(&hi2c1, IMU_H30_I2C_ADDR_8BIT, 0x20U,
                         I2C_MEMADD_SIZE_8BIT, gyro_raw, sizeof(gyro_raw), 3U) != HAL_OK) {
        ++imu.err_count;
        return;
    }
    consec_i2c_err = 0U;

    /* Note YIS106 register 0x40 order: Pitch, Roll, Yaw (each int32 * 1e-6 deg) */
    float pitch = (float)read_le_i32(&euler_raw[0]) * 1e-6f;
    float roll  = (float)read_le_i32(&euler_raw[4]) * 1e-6f;
    float yaw   = (float)read_le_i32(&euler_raw[8]) * 1e-6f;

    float gx = (float)read_le_i32(&gyro_raw[0]) * 1e-6f;
    float gy = (float)read_le_i32(&gyro_raw[4]) * 1e-6f;
    float gz = (float)read_le_i32(&gyro_raw[8]) * 1e-6f;

    update_euler_and_gyro(pitch, roll, yaw, gx, gy, gz);
}

HAL_StatusTypeDef IMU_SendStaticGyroCalib(void) { return HAL_ERROR; }
HAL_StatusTypeDef IMU_SetVruMode(void)          { return HAL_ERROR; }

#else /* IMU_H30_MODE == IMU_H30_MODE_UART (UART4 on PB8=RX, PB9=TX, AF8) */

#define IMU_RING_SIZE 512U
static volatile uint8_t ring_buf[IMU_RING_SIZE];
static volatile uint16_t ring_head;
static volatile uint16_t ring_tail;

static uint8_t frame_buf[264];
static uint16_t frame_pos;
static uint16_t frame_expected;
static uint8_t parse_state; /* 0:wait 0x59, 1:wait 0x53, 2:hdr(3B), 3:body+ck */

HAL_StatusTypeDef IMU_Init(void)
{
    GPIO_InitTypeDef gpio = {0};
    memset(&imu, 0, sizeof(imu));
    yaw_offset_deg = 0.0f;
    yaw_offset_init = 0U;
    ring_head = 0U;
    ring_tail = 0U;
    frame_pos = 0U;
    parse_state = 0U;

    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_UART4_CLK_ENABLE();
    __HAL_RCC_USART234578_CONFIG(RCC_USART234578CLKSOURCE_D2PCLK1);

    /* PB8 = UART4_RX (AF8), PB9 = UART4_TX (AF8) */
    gpio.Pin = GPIO_PIN_8 | GPIO_PIN_9;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = GPIO_AF8_UART4;
    HAL_GPIO_Init(GPIOB, &gpio);

    uint32_t clock = HAL_RCC_GetPCLK1Freq();
    UART4->CR1 = 0U;
    UART4->CR2 = 0U;
    UART4->CR3 = 0U;
    UART4->PRESC = 0U;
    UART4->BRR = (clock + IMU_H30_UART_BAUD / 2U) / IMU_H30_UART_BAUD;
    UART4->ICR = 0xFFFFFFFFU;
    UART4->CR1 = USART_CR1_RXNEIE_RXFNEIE | USART_CR1_TE | USART_CR1_RE | USART_CR1_UE;

    HAL_NVIC_SetPriority(UART4_IRQn, 5U, 0U);
    HAL_NVIC_EnableIRQ(UART4_IRQn);

    imu.initialized = 1U;
    return HAL_OK;
}

void IMU_ExtiCallback(void) {}

void IMU_UartIrqHandler(void)
{
    uint32_t isr = UART4->ISR;
    if (isr & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE | USART_ISR_PE)) {
        UART4->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_PECF;
        ++imu.err_count;
    }
    while ((UART4->ISR & USART_ISR_RXNE_RXFNE) != 0U) {
        uint8_t b = (uint8_t)UART4->RDR;
        uint16_t next = (uint16_t)((ring_head + 1U) & (IMU_RING_SIZE - 1U));
        if (next != ring_tail) {
            ring_buf[ring_head] = b;
            ring_head = next;
        } else {
            ++imu.err_count;
        }
    }
}

static void parse_yis_frame(const uint8_t *buf, uint8_t payload_len)
{
    uint8_t ck1 = 0U, ck2 = 0U;
    uint16_t ck_len = (uint16_t)payload_len + 3U;
    for (uint16_t i = 0; i < ck_len; ++i) {
        ck1 = (uint8_t)(ck1 + buf[2U + i]);
        ck2 = (uint8_t)(ck2 + ck1);
    }
    if (ck1 != buf[5U + payload_len] || ck2 != buf[6U + payload_len]) {
        ++imu.err_count;
        return;
    }

    uint8_t got_euler = 0U, got_gyro = 0U;
    float pitch = imu.pitch_deg, roll = imu.roll_deg, yaw = imu.yaw_raw_deg;
    float gx = imu.gx_deg_s, gy = imu.gy_deg_s, gz = imu.gz_deg_s;

    uint16_t pos = 5U;
    uint16_t end = (uint16_t)(5U + payload_len);
    while (pos + 2U <= end) {
        uint8_t id = buf[pos];
        uint8_t dlen = buf[pos + 1U];
        const uint8_t *d = &buf[pos + 2U];
        if ((uint16_t)(pos + 2U + dlen) > end) {
            break;
        }
        if (id == 0x40U && dlen == 12U) {
            pitch = (float)read_le_i32(&d[0]) * 1e-6f;
            roll  = (float)read_le_i32(&d[4]) * 1e-6f;
            yaw   = (float)read_le_i32(&d[8]) * 1e-6f;
            got_euler = 1U;
        } else if (id == 0x20U && dlen == 12U) {
            gx = (float)read_le_i32(&d[0]) * 1e-6f;
            gy = (float)read_le_i32(&d[4]) * 1e-6f;
            gz = (float)read_le_i32(&d[8]) * 1e-6f;
            got_gyro = 1U;
        }
        pos = (uint16_t)(pos + 2U + dlen);
    }
    if (got_euler || got_gyro) {
        update_euler_and_gyro(pitch, roll, yaw, gx, gy, gz);
    }
}

void IMU_Poll(void)
{
    while (ring_tail != ring_head) {
        uint8_t b = ring_buf[ring_tail];
        ring_tail = (uint16_t)((ring_tail + 1U) & (IMU_RING_SIZE - 1U));

        switch (parse_state) {
        case 0U:
            if (b == 0x59U) {
                frame_buf[0] = b;
                parse_state = 1U;
            }
            break;
        case 1U:
            if (b == 0x53U) {
                frame_buf[1] = b;
                frame_pos = 2U;
                parse_state = 2U;
            } else if (b != 0x59U) {
                parse_state = 0U;
            }
            break;
        case 2U:
            frame_buf[frame_pos++] = b;
            if (frame_pos == 5U) {
                frame_expected = (uint16_t)frame_buf[4] + 7U;
                if (frame_expected > sizeof(frame_buf)) {
                    parse_state = 0U;
                } else {
                    parse_state = 3U;
                }
            }
            break;
        case 3U:
            frame_buf[frame_pos++] = b;
            if (frame_pos >= frame_expected) {
                parse_yis_frame(frame_buf, frame_buf[4]);
                parse_state = 0U;
            }
            break;
        default:
            parse_state = 0U;
            break;
        }
    }
}

static HAL_StatusTypeDef uart4_send(const uint8_t *data, uint16_t len)
{
    for (uint16_t i = 0; i < len; ++i) {
        uint32_t start = HAL_GetTick();
        while ((UART4->ISR & USART_ISR_TXE_TXFNF) == 0U) {
            if (HAL_GetTick() - start >= 10U) {
                return HAL_TIMEOUT;
            }
        }
        UART4->TDR = data[i];
    }
    return HAL_OK;
}

HAL_StatusTypeDef IMU_SendStaticGyroCalib(void)
{
    static const uint8_t cmd[] = {0x59, 0x53, 0x4D, 0x12, 0x00, 0x50, 0x01, 0xB0, 0x6A};
    return uart4_send(cmd, sizeof(cmd));
}

HAL_StatusTypeDef IMU_SetVruMode(void)
{
    static const uint8_t cmd[] = {0x59, 0x53, 0x4D, 0x12, 0x00, 0x02, 0x02, 0x63, 0xCF};
    return uart4_send(cmd, sizeof(cmd));
}

#endif /* IMU_H30_MODE */

const ImuData *IMU_GetData(void)
{
    return &imu;
}

uint8_t IMU_IsHealthy(void)
{
    if (!imu.valid) {
        return 0U;
    }
    return (HAL_GetTick() - imu.last_rx_ms) <= IMU_H30_TIMEOUT_MS ? 1U : 0U;
}

void IMU_ZeroYaw(void)
{
    yaw_offset_deg = imu.yaw_raw_deg;
    imu.yaw_deg = 0.0f;
    imu.yaw_unwrapped_deg = 0.0f;
}

void IMU_AnchorYaw(float known_world_yaw_deg)
{
    yaw_offset_deg = IMU_Wrap180(imu.yaw_raw_deg - known_world_yaw_deg);
    imu.yaw_deg = IMU_Wrap180(imu.yaw_raw_deg - yaw_offset_deg);
}
