#include "movecar.h"
#include "car_config.h"
#include "car_params.h"
#include "car_serial.h"
#include "crane.h"
#include "imu_h30.h"
#include "mission.h"
#include "oled.h"
#include "vision.h"

volatile uint32_t car_status;
volatile uint32_t oled_status;
volatile uint32_t imu_status;
volatile uint32_t crane_status;
volatile uint32_t vision_status;

static FDCAN_HandleTypeDef fdcan;

void SysTick_Handler(void)
{
    HAL_IncTick();
}

void EXTI9_5_IRQHandler(void)
{
    if (__HAL_GPIO_EXTI_GET_IT(GPIO_PIN_7) != 0U) {
        __HAL_GPIO_EXTI_CLEAR_IT(GPIO_PIN_7);
        IMU_ExtiCallback();
    }
}

void UART4_IRQHandler(void)
{
    IMU_UartIrqHandler();
}

#if VISION_UART_PORT == 1
void USART1_IRQHandler(void)
{
    Vision_UartIrqHandler();
}
#elif VISION_UART_PORT == 3
void USART3_IRQHandler(void)
{
    Vision_UartIrqHandler();
}
#elif VISION_UART_PORT == 2
void USART2_IRQHandler(void)
{
    Vision_UartIrqHandler();
}
#elif VISION_UART_PORT == 8
void UART8_IRQHandler(void)
{
    Vision_UartIrqHandler();
}
#endif

#if CAR_SERIAL_PORT == 1
void USART1_IRQHandler(void)
{
    CarSerial_IrqHandler();
}
#elif CAR_SERIAL_PORT == 2
void USART2_IRQHandler(void)
{
    CarSerial_IrqHandler();
}
#elif CAR_SERIAL_PORT == 8
void UART8_IRQHandler(void)
{
    CarSerial_IrqHandler();
}
#endif

static HAL_StatusTypeDef init_can(void)
{
    RCC_PeriphCLKInitTypeDef clocks = {0};
    GPIO_InitTypeDef pins = {0};

    /* Reset HSI is 64 MHz. PLL2Q = (64 / 8) * 20 / 2 = 80 MHz. */
    clocks.PeriphClockSelection = RCC_PERIPHCLK_FDCAN;
    clocks.FdcanClockSelection = RCC_FDCANCLKSOURCE_PLL2;
    clocks.PLL2.PLL2M = 8;
    clocks.PLL2.PLL2N = 20;
    clocks.PLL2.PLL2P = 2;
    clocks.PLL2.PLL2Q = 2;
    clocks.PLL2.PLL2R = 2;
    clocks.PLL2.PLL2RGE = RCC_PLL2VCIRANGE_3;
    clocks.PLL2.PLL2VCOSEL = RCC_PLL2VCOMEDIUM;
    if (HAL_RCCEx_PeriphCLKConfig(&clocks) != HAL_OK) {
        return HAL_ERROR;
    }
    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_FDCAN_CLK_ENABLE();
    pins.Pin = GPIO_PIN_0 | GPIO_PIN_1;
    pins.Mode = GPIO_MODE_AF_PP;
    pins.Speed = GPIO_SPEED_FREQ_HIGH;
    pins.Alternate = GPIO_AF9_FDCAN1;
    HAL_GPIO_Init(GPIOD, &pins);

    fdcan.Instance = FDCAN1;
    fdcan.Init.FrameFormat = FDCAN_FRAME_CLASSIC;
    fdcan.Init.Mode = FDCAN_MODE_NORMAL;
    fdcan.Init.AutoRetransmission = ENABLE;
    fdcan.Init.NominalPrescaler = CAR_CAN_NOMINAL_PRESCALER;
    fdcan.Init.NominalSyncJumpWidth = 2;
    fdcan.Init.NominalTimeSeg1 = 13;
    fdcan.Init.NominalTimeSeg2 = 2;
    fdcan.Init.DataPrescaler = 1;
    fdcan.Init.DataSyncJumpWidth = 1;
    fdcan.Init.DataTimeSeg1 = 1;
    fdcan.Init.DataTimeSeg2 = 1;
    fdcan.Init.RxFifo0ElmtsNbr = 16;
    fdcan.Init.RxFifo0ElmtSize = FDCAN_DATA_BYTES_8;
    fdcan.Init.RxFifo1ElmtSize = FDCAN_DATA_BYTES_8;
    fdcan.Init.RxBufferSize = FDCAN_DATA_BYTES_8;
    fdcan.Init.TxFifoQueueElmtsNbr = 16;
    fdcan.Init.TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION;
    fdcan.Init.TxElmtSize = FDCAN_DATA_BYTES_8;
    return HAL_FDCAN_Init(&fdcan);
}

static void show_oled_test_pattern(void)
{
    oled_status = OLED_Init();
    if (oled_status != HAL_OK) {
        return;
    }
    for (uint16_t x = 0; x < OLED_WIDTH; ++x) {
        OLED_SetPixel(x, 0, 1);
        OLED_SetPixel(x, OLED_HEIGHT - 1U, 1);
    }
    for (uint16_t y = 0; y < OLED_HEIGHT; ++y) {
        OLED_SetPixel(0, y, 1);
        OLED_SetPixel(OLED_WIDTH - 1U, y, 1);
        OLED_SetPixel(y * 2U, y, 1);
        OLED_SetPixel(OLED_WIDTH - 1U - y * 2U, y, 1);
    }
    oled_status = OLED_Refresh();
}

int main(void)
{
    static const uint8_t directions[4] = CAR_FORWARD_DIRECTIONS;
    HAL_Init();
    CarParams_ResetDefaults();
    Mission_InitIO();
    show_oled_test_pattern();

    car_status = init_can();
    if (car_status == HAL_OK) {
        car_status = Car_Start(&fdcan, directions);
    }

    /* Non-fatal peripheral brings-ups so bench debugging still works even when
     * IMU or Vision cable is temporarily disconnected */
    imu_status = IMU_Init();
    crane_status = Crane_Init();
    vision_status = Vision_Init();

    if (car_status == HAL_OK) {
        car_status = CarSerial_Init();
    }
    if (car_status != HAL_OK) {
        for (;;) {}
    }

    Mission_Beep(80U);
    CarSerial_ReportReady();

    for (;;) {
        IMU_Poll();
        Car_CanPollRx();
        Crane_Poll();
        Vision_Poll();
        Car_MotionPoll();
        Mission_PollIO();
        CarSerial_Poll();
    }
}
