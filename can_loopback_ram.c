#include "stm32h7xx_hal.h"
#include "car_config.h"
#ifdef CAN_TEST_GROUND_TRANSLATION
#include "movecar.h"
#endif

#ifndef CAN_TEST_MOTOR_ADDRESS
#define CAN_TEST_MOTOR_ADDRESS 4U
#endif

extern uint32_t bss_start, bss_end;
void Reset_Handler(void);
void SysTick_Handler(void);

__attribute__((used, section(".vectors")))
const uintptr_t vectors[16] = {
    [0] = 0x24080000U,
    [1] = (uintptr_t)Reset_Handler,
    [15] = (uintptr_t)SysTick_Handler
};

__attribute__((used, section(".result")))
volatile struct {
    uint32_t stage;
    uint32_t sent;
    uint32_t received;
    uint32_t last_id;
    uint32_t last_data;
    uint32_t protocol_status;
    uint32_t error_counters;
    uint32_t idle_edges;
    uint32_t tx_edges;
    uint32_t rx_edges;
    uint32_t frames_with_rx_edges;
    uint32_t reply_tail;
    uint32_t reply_dlc;
    uint32_t tx_completed;
    uint32_t pulse_idle_levels;
    uint32_t pulse_dominant_levels;
    uint32_t pulse_recovery_levels;
    uint32_t motor_status;
    int32_t position_before;
    int32_t position_after;
    uint32_t motion_packets_sent;
    uint32_t motion_reply;
#ifdef CAN_TEST_TRIPLE_JOG
    struct {
        uint32_t options;
        uint32_t status;
        int32_t before;
        int32_t after;
        uint32_t packets;
        uint32_t final_status;
    } wheels[4];
#endif
} can_result;

#ifdef CAN_TEST_ACK_TRACE
__attribute__((used, section(".trace")))
static volatile uint8_t can_pin_trace[8192];

static void capture_can_pins(uint32_t next_sample)
{
    for (uint32_t sample = 1; sample < sizeof(can_pin_trace); ++sample) {
        next_sample += 256U;
        while ((int32_t)(DWT->CYCCNT - next_sample) < 0) {}
        can_pin_trace[sample] = (uint8_t)(GPIOD->IDR & 3U);
    }
}
#endif

void SysTick_Handler(void)
{
    HAL_IncTick();
}

_Noreturn static void stop(uint32_t stage)
{
    can_result.protocol_status = FDCAN1->PSR;
    can_result.error_counters = FDCAN1->ECR;
    can_result.tx_completed = FDCAN1->TXBTO;
    can_result.stage = stage;
    for (;;) {}
}

#ifdef CAN_TEST_MOTOR_JOG
static uint32_t active_motor = CAN_TEST_MOTOR_ADDRESS;

static void send_motor_frame(FDCAN_HandleTypeDef *can, uint32_t packet,
                             uint32_t dlc, uint8_t *payload)
{
    FDCAN_TxHeaderTypeDef tx = {
        .Identifier = (active_motor << 8) | packet,
        .IdType = FDCAN_EXTENDED_ID,
        .TxFrameType = FDCAN_DATA_FRAME,
        .DataLength = dlc,
        .FDFormat = FDCAN_CLASSIC_CAN
    };
    if (HAL_FDCAN_AddMessageToTxFifoQ(can, &tx, payload) != HAL_OK) {
        stop(0xE4);
    }
    ++can_result.sent;
    uint32_t request = HAL_FDCAN_GetLatestTxFifoQRequestBuffer(can);
    uint32_t start = HAL_GetTick();
    while ((FDCAN1->TXBTO & request) == 0U) {
        if (HAL_GetTick() - start >= 100U) {
            stop(0xE4);
        }
    }
}

static void read_motor_reply(FDCAN_HandleTypeDef *can, uint8_t function,
                             uint32_t length, uint8_t *reply)
{
    FDCAN_RxHeaderTypeDef header;
    uint32_t start = HAL_GetTick();
    while (HAL_GetTick() - start < 200U) {
        if (HAL_FDCAN_GetRxFifoFillLevel(can, FDCAN_RX_FIFO0) == 0) {
            continue;
        }
        if (HAL_FDCAN_GetRxMessage(can, FDCAN_RX_FIFO0, &header, reply) != HAL_OK) {
            stop(0xE6);
        }
        ++can_result.received;
        if (header.IdType != FDCAN_EXTENDED_ID || header.Identifier != (active_motor << 8)) {
            continue;
        }
        if (header.DataLength == FDCAN_DLC_BYTES_3 && reply[0] == 0xFD && reply[2] == 0x6B) {
            can_result.motion_reply = reply[1];
            if (reply[1] != 0x02 && reply[1] != 0x9F) {
                stop(0xE8);
            }
        }
        uint32_t reply_length = header.DataLength >> 16;
        if (((length == 0U && (reply_length == 3U || reply_length == 4U)) ||
             (length != 0U && reply_length == length)) &&
            reply[0] == function && reply[reply_length - 1U] == 0x6B) {
            can_result.reply_dlc = reply_length;
            return;
        }
    }
    stop(0xE5);
}

static int32_t read_position(FDCAN_HandleTypeDef *can)
{
    uint8_t query[] = {0x36, 0x6B};
    uint8_t reply[8];
    send_motor_frame(can, 0, FDCAN_DLC_BYTES_2, query);
    read_motor_reply(can, 0x36, 7, reply);
    uint32_t magnitude = ((uint32_t)reply[2] << 24) | ((uint32_t)reply[3] << 16) |
                         ((uint32_t)reply[4] << 8) | reply[5];
    if (reply[1] > 1U || magnitude > INT32_MAX) {
        stop(0xE6);
    }
    return reply[1] ? -(int32_t)magnitude : (int32_t)magnitude;
}

#ifdef CAN_TEST_TRIPLE_JOG
static void motor_jog(FDCAN_HandleTypeDef *can)
{
#if defined(CAN_TEST_GROUND_TRANSLATION)
    static const uint8_t addresses[] = {1, 2, 3, 4};
#elif defined(CAN_TEST_FORWARD_WHEELS)
    static const uint8_t addresses[] = {1, 2, 3, 4};
    static const uint8_t directions[] = CAR_FORWARD_DIRECTIONS;
#elif defined(CAN_TEST_REMAINING_DIRECTION_WHEELS)
    static const uint8_t addresses[] = {2, 3, 4};
#else
    static const uint8_t addresses[] = {1, 2, 4};
#endif
#if defined(CAN_TEST_ONLY_LAST_WHEEL)
    const uint32_t first_read = 1, first_move = 2;
#elif defined(CAN_TEST_SKIP_FIRST_WHEEL)
    const uint32_t first_read = 0, first_move = 1;
#else
    const uint32_t first_read = 0, first_move = 0;
#endif
    uint8_t options_query[] = {0x1A, 0x6B};
    uint8_t status_query[] = {0x3A, 0x6B};
    uint8_t reply[8];
#if defined(CAN_TEST_GROUND_TRANSLATION)
    const uint32_t settling_time = CAN_TEST_TRANSLATION_SETTLE_MS;
#elif defined(CAN_TEST_FORWARD_WHEELS)
    uint8_t move_start[] = {0xFD, 0x00, 0x00, 0x05, 0x64, 0x00, 0x00, 0x00};
    uint8_t move_end[] = {0xFD, 0xA0, 0x02, 0x00, 0x6B};
    const uint32_t settling_time = 1500U;
#elif defined(CAN_TEST_TEN_SECOND_JOG)
    uint8_t move_start[] = {0xFD, 0x00, 0x00, 0x05, 0x00, 0x00, 0x00, 0x0A};
    uint8_t move_end[] = {0xFD, 0x6B, 0x02, 0x00, 0x6B};
    const uint32_t settling_time = 11000U;
#else
    uint8_t move_start[] = {0xFD, 0x00, 0x00, 0x05, 0x64, 0x00, 0x00, 0x00};
    uint8_t move_end[] = {0xFD, 0x10, 0x02, 0x00, 0x6B};
    const uint32_t settling_time = 2300U;
#endif

    for (uint32_t wheel = 0; wheel < sizeof(addresses); ++wheel) {
        can_result.wheels[wheel].options = 0;
        can_result.wheels[wheel].status = 0;
        can_result.wheels[wheel].before = 0;
        can_result.wheels[wheel].after = 0;
        can_result.wheels[wheel].packets = 0;
        can_result.wheels[wheel].final_status = 0;
    }
    for (uint32_t wheel = first_read; wheel < sizeof(addresses); ++wheel) {
        can_result.last_id = active_motor = addresses[wheel];
        send_motor_frame(can, 0, FDCAN_DLC_BYTES_2, options_query);
        read_motor_reply(can, 0x1A, 0, reply);
        can_result.wheels[wheel].options = reply[can_result.reply_dlc - 2U];
        if ((can_result.wheels[wheel].options & 0x82U) != 0x02U) {
            stop(0xEB);
        }
        send_motor_frame(can, 0, FDCAN_DLC_BYTES_2, status_query);
        read_motor_reply(can, 0x3A, 3, reply);
        can_result.wheels[wheel].status = reply[1];
        if ((reply[1] & 0x0FU) != 0x03U) {
            stop(0xE7);
        }
        can_result.wheels[wheel].before = read_position(can);
    }
    HAL_Delay(75);
    for (uint32_t wheel = first_read; wheel < sizeof(addresses); ++wheel) {
        can_result.last_id = active_motor = addresses[wheel];
        int32_t second_position = read_position(can);
        int64_t drift = (int64_t)second_position - can_result.wheels[wheel].before;
        if (drift < -8 || drift > 8) {
            can_result.wheels[wheel].after = second_position;
            stop(0xE9);
        }
    }
#ifdef CAN_TEST_GROUND_TRANSLATION
    (void)first_move;
    can_result.last_id = 0;
    can_result.last_data = Car_Translate(CAN_TEST_TRANSLATION_ANGLE_DEG,
                                         CAN_TEST_TRANSLATION_DISTANCE_MM,
                                         CAN_TEST_TRANSLATION_SPEED_MM_S);
    if (can_result.last_data != HAL_OK) {
        stop(0xED);
    }
#else
    for (uint32_t wheel = first_move; wheel < sizeof(addresses); ++wheel) {
        can_result.last_id = active_motor = addresses[wheel];
#ifdef CAN_TEST_FORWARD_WHEELS
        move_start[1] = directions[wheel];
#endif
        send_motor_frame(can, 0, FDCAN_DLC_BYTES_8, move_start);
        can_result.wheels[wheel].packets = 1;
        send_motor_frame(can, 1, FDCAN_DLC_BYTES_5, move_end);
        can_result.wheels[wheel].packets = 2;
        HAL_Delay(50);
    }
#endif
    HAL_Delay(settling_time);
    for (uint32_t wheel = first_read; wheel < sizeof(addresses); ++wheel) {
        can_result.last_id = active_motor = addresses[wheel];
        can_result.wheels[wheel].after = read_position(can);
        send_motor_frame(can, 0, FDCAN_DLC_BYTES_2, status_query);
        read_motor_reply(can, 0x3A, 3, reply);
        can_result.wheels[wheel].final_status = reply[1];
    }
#ifdef CAN_TEST_GROUND_TRANSLATION
    for (uint32_t wheel = 0; wheel < sizeof(addresses); ++wheel) {
        if ((can_result.wheels[wheel].final_status & 0x0FU) != 0x03U) {
            (void)Car_Stop(100U);
            stop(0xEC);
        }
    }
#endif
    stop(0x600D);
}
#else
static void motor_jog(FDCAN_HandleTypeDef *can)
{
    uint8_t status_query[] = {0x3A, 0x6B};
    uint8_t reply[8];
#ifdef CAN_TEST_TEN_SECOND_JOG
    uint8_t options_query[] = {0x1A, 0x6B};
    uint8_t move_start[] = {0xFD, 0x00, 0x00, 0x05, 0x00, 0x00, 0x00, 0x0A};
    uint8_t move_end[] = {0xFD, 0x6B, 0x02, 0x00, 0x6B};
    uint32_t settling_time = 11000U;

    send_motor_frame(can, 0, FDCAN_DLC_BYTES_2, options_query);
    read_motor_reply(can, 0x1A, 0, reply);
    if ((reply[can_result.reply_dlc - 2U] & 0x82U) != 0x02U) {
        stop(0xEB);
    }
#else
    uint8_t move_start[] = {0xFD, 0x00, 0x00, 0x05, 0x64, 0x00, 0x00, 0x00};
    uint8_t move_end[] = {0xFD, 0x05, 0x02, 0x00, 0x6B};
    uint32_t settling_time = 900U;
#endif

    send_motor_frame(can, 0, FDCAN_DLC_BYTES_2, status_query);
    read_motor_reply(can, 0x3A, 3, reply);
    can_result.motor_status = reply[1];
    if ((can_result.motor_status & 0x0FU) != 0x03U) {
        stop(0xE7);
    }
    can_result.position_before = read_position(can);
    HAL_Delay(75);
    int64_t drift = (int64_t)read_position(can) - can_result.position_before;
    if (drift < -8 || drift > 8) {
        stop(0xE9);
    }
    send_motor_frame(can, 0, FDCAN_DLC_BYTES_8, move_start);
    can_result.motion_packets_sent = 1;
    send_motor_frame(can, 1, FDCAN_DLC_BYTES_5, move_end);
    can_result.motion_packets_sent = 2;
    HAL_Delay(settling_time);
    can_result.position_after = read_position(can);
    send_motor_frame(can, 0, FDCAN_DLC_BYTES_2, status_query);
    read_motor_reply(can, 0x3A, 3, reply);
    can_result.motor_status = reply[1];
    if ((can_result.motor_status & 0x0FU) != 0x03U) {
        stop(0xEC);
    }
    stop(0x600D);
}
#endif
#endif

#ifdef CAN_TEST_TRANSCEIVER
static void sample_pins(uint32_t *tx_edges, uint32_t *rx_edges)
{
    uint32_t previous = GPIOD->IDR;
    uint32_t start = HAL_GetTick();
    while (HAL_GetTick() - start < 3U) {
        uint32_t current = GPIOD->IDR;
        uint32_t changes = current ^ previous;
        *tx_edges += (changes >> 1) & 1U;
        *rx_edges += changes & 1U;
        previous = current;
    }
}
#endif

#ifdef CAN_TEST_EMPTY_BUS
static uint32_t settled_pin_levels(void)
{
    for (uint32_t count = 0; count < 600U; ++count) {
        __NOP();
    }
    return GPIOD->IDR & (GPIO_PIN_0 | GPIO_PIN_1);
}

static void test_transceiver_pulse(void)
{
    GPIO_InitTypeDef pins = {
        .Pin = GPIO_PIN_0 | GPIO_PIN_1,
        .Mode = GPIO_MODE_INPUT
    };
    __HAL_RCC_GPIOD_CLK_ENABLE();
    HAL_GPIO_Init(GPIOD, &pins);
    GPIOD->BSRR = GPIO_PIN_1;
    pins.Pin = GPIO_PIN_1;
    pins.Mode = GPIO_MODE_OUTPUT_PP;
    HAL_GPIO_Init(GPIOD, &pins);
    can_result.pulse_idle_levels = settled_pin_levels();
    GPIOD->BSRR = (uint32_t)GPIO_PIN_1 << 16;
    can_result.pulse_dominant_levels = settled_pin_levels();
    GPIOD->BSRR = GPIO_PIN_1;
    can_result.pulse_recovery_levels = settled_pin_levels();
}
#endif

void Reset_Handler(void)
{
    FDCAN_HandleTypeDef can = {0};
    RCC_PeriphCLKInitTypeDef clocks = {0};
#ifndef CAN_TEST_MOTOR_JOG
    FDCAN_TxHeaderTypeDef tx = {0};
    FDCAN_RxHeaderTypeDef rx;
    uint8_t payload[4] = {0xA5, 0x5A, 0x3C, 0};
    uint8_t received[8];
#endif

    SCB->VTOR = (uint32_t)vectors;
    for (uint32_t *word = &bss_start; word < &bss_end; ++word) {
        *word = 0;
    }
    can_result.stage = 1;
    can_result.sent = 0;
    can_result.received = 0;
    can_result.last_id = 0;
    can_result.last_data = 0;
    can_result.protocol_status = 0;
    can_result.error_counters = 0;
    can_result.idle_edges = 0;
    can_result.tx_edges = 0;
    can_result.rx_edges = 0;
    can_result.frames_with_rx_edges = 0;
    can_result.reply_tail = 0;
    can_result.reply_dlc = 0;
    can_result.tx_completed = 0;
    can_result.pulse_idle_levels = 0;
    can_result.pulse_dominant_levels = 0;
    can_result.pulse_recovery_levels = 0;
    can_result.motor_status = 0;
    can_result.position_before = 0;
    can_result.position_after = 0;
    can_result.motion_packets_sent = 0;
    can_result.motion_reply = 0;
    if (HAL_Init() != HAL_OK) {
        can_result.stage = 0xE1;
        for (;;) {}
    }

#ifdef CAN_TEST_EMPTY_BUS
    test_transceiver_pulse();
#endif
    clocks.PeriphClockSelection = RCC_PERIPHCLK_FDCAN;
    clocks.FdcanClockSelection = RCC_FDCANCLKSOURCE_PLL2;
    clocks.PLL2.PLL2M = 8;
    clocks.PLL2.PLL2N = 20;
    clocks.PLL2.PLL2P = 2;
    clocks.PLL2.PLL2Q = 2;
    clocks.PLL2.PLL2R = 2;
    clocks.PLL2.PLL2RGE = RCC_PLL2VCIRANGE_3;
    clocks.PLL2.PLL2VCOSEL = RCC_PLL2VCOMEDIUM;
    can_result.stage = 2;
    if (HAL_RCCEx_PeriphCLKConfig(&clocks) != HAL_OK) {
        can_result.stage = 0xE2;
        for (;;) {}
    }
    __HAL_RCC_FDCAN_CLK_ENABLE();
    can.Instance = FDCAN1;
    can.Init.FrameFormat = FDCAN_FRAME_CLASSIC;
#if defined(CAN_TEST_MOTOR_QUERY)
    can.Init.Mode = FDCAN_MODE_NORMAL;
#elif defined(CAN_TEST_TRANSCEIVER)
    can.Init.Mode = FDCAN_MODE_EXTERNAL_LOOPBACK;
#else
    can.Init.Mode = FDCAN_MODE_INTERNAL_LOOPBACK;
#endif
#if defined(CAN_TEST_FORWARD_WHEELS) || defined(CAN_TEST_GROUND_TRANSLATION)
    can.Init.NominalPrescaler = CAR_CAN_NOMINAL_PRESCALER;
#elif defined(CAN_TEST_NOMINAL_PRESCALER)
    can.Init.NominalPrescaler = CAN_TEST_NOMINAL_PRESCALER;
#elif defined(CAN_TEST_LOW_SPEED)
    can.Init.NominalPrescaler = 40;
#else
    can.Init.NominalPrescaler = 10;
#endif
    can.Init.NominalSyncJumpWidth = 2;
    can.Init.NominalTimeSeg1 = 13;
    can.Init.NominalTimeSeg2 = 2;
    can.Init.DataPrescaler = 1;
    can.Init.DataSyncJumpWidth = 1;
    can.Init.DataTimeSeg1 = 1;
    can.Init.DataTimeSeg2 = 1;
#if defined(CAN_TEST_TEN_SECOND_JOG) || defined(CAN_TEST_FORWARD_WHEELS) || defined(CAN_TEST_GROUND_TRANSLATION)
    can.Init.RxFifo0ElmtsNbr = 12;
#else
    can.Init.RxFifo0ElmtsNbr = 4;
#endif
    can.Init.RxFifo0ElmtSize = FDCAN_DATA_BYTES_8;
    can.Init.RxFifo1ElmtSize = FDCAN_DATA_BYTES_8;
    can.Init.RxBufferSize = FDCAN_DATA_BYTES_8;
    can.Init.TxFifoQueueElmtsNbr = 4;
    can.Init.TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION;
    can.Init.TxElmtSize = FDCAN_DATA_BYTES_8;
    if (HAL_FDCAN_Init(&can) != HAL_OK ||
        HAL_FDCAN_ConfigGlobalFilter(&can, FDCAN_REJECT, FDCAN_ACCEPT_IN_RX_FIFO0,
                                     FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) != HAL_OK) {
        stop(0xE3);
    }
#ifdef CAN_TEST_GROUND_TRANSLATION
    static const uint8_t directions[] = CAR_FORWARD_DIRECTIONS;
    if (Car_Start(&can, directions) != HAL_OK) {
#else
    if (HAL_FDCAN_Start(&can) != HAL_OK) {
#endif
        stop(0xE3);
    }

#if defined(CAN_TEST_TRANSCEIVER) || defined(CAN_TEST_MOTOR_QUERY)
    __HAL_RCC_GPIOD_CLK_ENABLE();
    GPIO_InitTypeDef pins = {
        .Pin = GPIO_PIN_0 | GPIO_PIN_1,
        .Mode = GPIO_MODE_AF_PP,
        .Speed = GPIO_SPEED_FREQ_HIGH,
        .Alternate = GPIO_AF9_FDCAN1
    };
    HAL_GPIO_Init(GPIOD, &pins);
#endif
#ifdef CAN_TEST_TRANSCEIVER
    uint32_t idle_tx_edges = 0, idle_rx_edges = 0;
    sample_pins(&idle_tx_edges, &idle_rx_edges);
    can_result.idle_edges = idle_rx_edges;
#endif

#ifdef CAN_TEST_MOTOR_JOG
    can_result.stage = 3;
    motor_jog(&can);
#else
    tx.Identifier = 0x1ABCDEF;
    tx.IdType = FDCAN_EXTENDED_ID;
    tx.TxFrameType = FDCAN_DATA_FRAME;
    tx.DataLength = FDCAN_DLC_BYTES_4;
    tx.FDFormat = FDCAN_CLASSIC_CAN;
    can_result.stage = 3;
#ifdef CAN_TEST_MOTOR_QUERY
    tx.Identifier = CAN_TEST_MOTOR_ADDRESS << 8;
    tx.DataLength = FDCAN_DLC_BYTES_2;
    payload[0] = 0x1F;
    payload[1] = 0x6B;
#ifdef CAN_TEST_ACK_TRACE
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    uint32_t trace_start = DWT->CYCCNT;
    for (uint32_t count = 0; count < 16U; ++count) {
        __NOP();
    }
    if (DWT->CYCCNT == trace_start) {
        stop(0xEA);
    }
    can_pin_trace[0] = (uint8_t)(GPIOD->IDR & 3U);
    trace_start = DWT->CYCCNT;
#endif
    if (HAL_FDCAN_AddMessageToTxFifoQ(&can, &tx, payload) != HAL_OK) {
        stop(0xE4);
    }
    can_result.sent = 1;
#ifdef CAN_TEST_ACK_TRACE
    capture_can_pins(trace_start);
#endif
    uint32_t query_start = HAL_GetTick();
    while (HAL_GetTick() - query_start < 200U) {
        if (HAL_FDCAN_GetRxFifoFillLevel(&can, FDCAN_RX_FIFO0) == 0) {
            continue;
        }
        for (uint32_t index = 0; index < sizeof(received); ++index) {
            received[index] = 0;
        }
        if (HAL_FDCAN_GetRxMessage(&can, FDCAN_RX_FIFO0, &rx, received) != HAL_OK) {
            stop(0xE6);
        }
        ++can_result.received;
        can_result.last_id = rx.Identifier;
        can_result.reply_dlc = rx.DataLength >> 16;
        can_result.last_data = ((uint32_t)received[0] << 24) |
                               ((uint32_t)received[1] << 16) |
                               ((uint32_t)received[2] << 8) | received[3];
        can_result.reply_tail = ((uint32_t)received[4] << 24) |
                                ((uint32_t)received[5] << 16) |
                                ((uint32_t)received[6] << 8) | received[7];
        if (rx.Identifier == tx.Identifier && rx.IdType == FDCAN_EXTENDED_ID &&
            rx.DataLength == FDCAN_DLC_BYTES_6 && received[0] == 0x1F &&
            received[5] == 0x6B) {
            stop(0x600D);
        }
    }
    stop(0xE5);
#else
    for (uint32_t frame = 0; frame < 16; ++frame) {
        payload[3] = (uint8_t)frame;
        if (HAL_FDCAN_AddMessageToTxFifoQ(&can, &tx, payload) != HAL_OK) {
            stop(0xE4);
        }
        ++can_result.sent;
#ifdef CAN_TEST_TRANSCEIVER
        uint32_t tx_edges = 0, rx_edges = 0;
        sample_pins(&tx_edges, &rx_edges);
        can_result.tx_edges += tx_edges;
        can_result.rx_edges += rx_edges;
        can_result.frames_with_rx_edges += rx_edges != 0;
#endif
        uint32_t start = HAL_GetTick();
        while (HAL_FDCAN_GetRxFifoFillLevel(&can, FDCAN_RX_FIFO0) == 0) {
            if (HAL_GetTick() - start >= 50) {
                stop(0xE5);
            }
        }
        if (HAL_FDCAN_GetRxMessage(&can, FDCAN_RX_FIFO0, &rx, received) != HAL_OK ||
            rx.Identifier != tx.Identifier || rx.IdType != tx.IdType ||
            rx.DataLength != tx.DataLength || received[0] != payload[0] ||
            received[1] != payload[1] || received[2] != payload[2] ||
            received[3] != payload[3]) {
            stop(0xE6);
        }
        can_result.last_id = rx.Identifier;
        can_result.last_data = ((uint32_t)received[0] << 24) |
                               ((uint32_t)received[1] << 16) |
                               ((uint32_t)received[2] << 8) | received[3];
        ++can_result.received;
    }
    stop(0x600D);
#endif
#endif
}
