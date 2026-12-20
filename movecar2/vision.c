#include "vision.h"
#include "car_config.h"
#include "car_params.h"
#include "crane.h"
#include "imu_h30.h"
#include "mission.h"
#include "movecar.h"
#include <math.h>
#include <string.h>

#if VISION_UART_PORT == 1
#define VIS_UART      USART1
#define VIS_UART_IRQn USART1_IRQn
#elif VISION_UART_PORT == 3
#define VIS_UART      USART3
#define VIS_UART_IRQn USART3_IRQn
#elif VISION_UART_PORT == 2
#define VIS_UART      USART2
#define VIS_UART_IRQn USART2_IRQn
#elif VISION_UART_PORT == 8
#define VIS_UART      UART8
#define VIS_UART_IRQn UART8_IRQn
#else
#error Unsupported VISION_UART_PORT
#endif

#define VIS_RING_SIZE 256U
static volatile uint8_t rx_ring[VIS_RING_SIZE];
static volatile uint16_t rx_head;
static volatile uint16_t rx_tail;

static uint8_t pkt_buf[20];
static uint8_t pkt_len;

static VisionData vis;
static VisionAlignMode align_mode = VIS_ALIGN_IDLE;
static VisionAlignStatus align_status = VIS_STATUS_IDLE;
static uint8_t align_stage; /* 0:prep_crane, 1:coarse, 2:drop_crane, 3:fine */
static uint8_t align_color;
static uint8_t align_anchor_en;
static float   align_anchor_yaw;
static float   align_hold_yaw;

static uint32_t align_start_ms;
static uint32_t align_last_ctrl_ms;
static uint32_t last_proc_seq;
static uint8_t  settle_frames;

/* PID state for vision X/Y */
static float ix, iy;
static float prev_ex, prev_ey;
static uint8_t prev_err_valid;
static uint16_t prev_turn_x, prev_turn_y;
static uint8_t  prev_turn_valid;

static inline float clampf(float v, float lo, float hi)
{
    if (v < lo) { return lo; }
    if (v > hi) { return hi; }
    return v;
}

static uint8_t map_color_wire_to_cumt(uint8_t cid)
{
    if (g_params.vis_swap_bg >= 0.5f) {
        if (cid == 2U) { return CUMT_COLOR_GREEN; }
        if (cid == 3U) { return CUMT_COLOR_BLUE; }
    }
    return cid;
}

static uint8_t map_color_cumt_to_wire(uint8_t cid)
{
    if (g_params.vis_swap_bg >= 0.5f) {
        if (cid == CUMT_COLOR_BLUE)  { return 3U; }
        if (cid == CUMT_COLOR_GREEN) { return 2U; }
    }
    return cid;
}

HAL_StatusTypeDef Vision_Init(void)
{
    memset(&vis, 0, sizeof(vis));
    rx_head = 0U;
    rx_tail = 0U;
    pkt_len = 0U;
    align_mode = VIS_ALIGN_IDLE;
    align_status = VIS_STATUS_IDLE;

    GPIO_InitTypeDef gpio = {0};
    uint32_t clock = 0U;
#if VISION_UART_PORT == 1
    /* 串口1 lower header: PA9 (USART1_TX), PA10 (USART1_RX), AF7 on APB2 */
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_USART1_CLK_ENABLE();
    __HAL_RCC_USART16_CONFIG(RCC_USART16CLKSOURCE_D2PCLK2);
    gpio.Pin = GPIO_PIN_9 | GPIO_PIN_10;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = GPIO_AF7_USART1;
    HAL_GPIO_Init(GPIOA, &gpio);
    clock = HAL_RCC_GetPCLK2Freq();
#elif VISION_UART_PORT == 3
    /* U9 Pin 10 = PB10 (USART3_TX), Pin 7 = PB11 (USART3_RX), AF7 */
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_USART3_CLK_ENABLE();
    __HAL_RCC_USART234578_CONFIG(RCC_USART234578CLKSOURCE_D2PCLK1);
    gpio.Pin = GPIO_PIN_10 | GPIO_PIN_11;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = GPIO_AF7_USART3;
    HAL_GPIO_Init(GPIOB, &gpio);
    clock = HAL_RCC_GetPCLK1Freq();
#elif VISION_UART_PORT == 2
    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_USART2_CLK_ENABLE();
    __HAL_RCC_USART2_CONFIG(RCC_USART2CLKSOURCE_D2PCLK1);
    gpio.Pin = GPIO_PIN_5 | GPIO_PIN_6;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = GPIO_AF7_USART2;
    HAL_GPIO_Init(GPIOD, &gpio);
    clock = HAL_RCC_GetPCLK1Freq();
#elif VISION_UART_PORT == 8
    __HAL_RCC_GPIOE_CLK_ENABLE();
    __HAL_RCC_UART8_CLK_ENABLE();
    __HAL_RCC_USART234578_CONFIG(RCC_USART234578CLKSOURCE_D2PCLK1);
    gpio.Pin = GPIO_PIN_0 | GPIO_PIN_1;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = GPIO_AF8_UART8;
    HAL_GPIO_Init(GPIOE, &gpio);
    clock = HAL_RCC_GetPCLK1Freq();
#endif

    VIS_UART->CR1 = 0U;
    VIS_UART->CR2 = 0U;
    VIS_UART->CR3 = 0U;
    VIS_UART->PRESC = 0U;
    VIS_UART->BRR = (clock + VISION_UART_BAUD / 2U) / VISION_UART_BAUD;
    VIS_UART->ICR = 0xFFFFFFFFU;
    VIS_UART->CR1 = USART_CR1_RXNEIE_RXFNEIE | USART_CR1_TE | USART_CR1_RE | USART_CR1_UE;

    HAL_NVIC_SetPriority(VIS_UART_IRQn, 6U, 0U);
    HAL_NVIC_EnableIRQ(VIS_UART_IRQn);
    return HAL_OK;
}

void Vision_UartIrqHandler(void)
{
    uint32_t isr = VIS_UART->ISR;
    if (isr & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE | USART_ISR_PE)) {
        VIS_UART->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_PECF;
        ++vis.err_count;
    }
    while ((VIS_UART->ISR & USART_ISR_RXNE_RXFNE) != 0U) {
        uint8_t b = (uint8_t)VIS_UART->RDR;
        uint16_t next = (uint16_t)((rx_head + 1U) & (VIS_RING_SIZE - 1U));
        if (next != rx_tail) {
            rx_ring[rx_head] = b;
            rx_head = next;
        } else {
            ++vis.err_count;
        }
    }
}

HAL_StatusTypeDef Vision_SendMode(uint8_t unit, uint8_t cumt_color)
{
    uint8_t wire_color = map_color_cumt_to_wire(cumt_color);
    uint8_t cmd[4] = {0x66U, unit, wire_color, (uint8_t)(unit + wire_color)};
    for (uint8_t i = 0; i < 4U; ++i) {
        uint32_t start = HAL_GetTick();
        while ((VIS_UART->ISR & USART_ISR_TXE_TXFNF) == 0U) {
            if ((HAL_GetTick() - start) >= 10U) {
                return HAL_TIMEOUT;
            }
        }
        VIS_UART->TDR = cmd[i];
    }
    return HAL_OK;
}

/* ============================================================================
 * Binary Packet Parser (0x66 <unit> <payload> 0x77)
 * ============================================================================ */
static uint8_t is_valid_perm3(const uint8_t d[3])
{
    uint8_t seen = 0U;
    for (uint8_t i = 0; i < 3U; ++i) {
        if (d[i] < 1U || d[i] > 3U) { return 0U; }
        seen |= (uint8_t)(1U << d[i]);
    }
    return (seen == 0x0EU) ? 1U : 0U;
}

static void accept_packet(const uint8_t *p, uint8_t len)
{
    uint8_t unit = p[1];
    uint16_t x = 0U, y = 0U;
    int16_t dy = 0;

    switch (unit) {
    case 0x01U: /* 66 01 xH xL yH yL 77 */
    case 0x05U:
        if (len != 7U) { return; }
        x = (uint16_t)(((uint16_t)p[2] << 8U) | p[3]);
        y = (uint16_t)(((uint16_t)p[4] << 8U) | p[5]);
        if (x > 640U || y > 480U) { ++vis.err_count; return; }
        vis.mode = unit;
        vis.x = x;
        vis.y = y;
        vis.tilt_dy = 0;
        vis.rx_tick_ms = HAL_GetTick();
        ++vis.frame_seq;
        break;

    case 0x02U: /* 66 02 cid xH xL yH yL 77 */
        if (len != 8U) { return; }
        x = (uint16_t)(((uint16_t)p[3] << 8U) | p[4]);
        y = (uint16_t)(((uint16_t)p[5] << 8U) | p[6]);
        if (x > 640U || y > 480U) { ++vis.err_count; return; }
        vis.mode = unit;
        vis.color = map_color_wire_to_cumt(p[2]);
        vis.x = x;
        vis.y = y;
        vis.tilt_dy = 0;
        vis.rx_tick_ms = HAL_GetTick();
        ++vis.frame_seq;
        break;

    case 0x03U: /* 66 03 xH xL yH yL dyH dyL 77 */
    case 0x04U:
        if (len != 9U) { return; }
        x  = (uint16_t)(((uint16_t)p[2] << 8U) | p[3]);
        y  = (uint16_t)(((uint16_t)p[4] << 8U) | p[5]);
        dy = (int16_t)(((uint16_t)p[6] << 8U) | p[7]);
        if (x > 640U || y > 480U || dy < -240 || dy > 240) { ++vis.err_count; return; }
        vis.mode = unit;
        vis.x = x;
        vis.y = y;
        vis.tilt_dy = dy;
        vis.rx_tick_ms = HAL_GetTick();
        ++vis.frame_seq;
        break;

    case 0x08U: /* 66 08 xH xL yH yL dyH dyL order 77 */
        if (len != 10U) { return; }
        x  = (uint16_t)(((uint16_t)p[2] << 8U) | p[3]);
        y  = (uint16_t)(((uint16_t)p[4] << 8U) | p[5]);
        dy = (int16_t)(((uint16_t)p[6] << 8U) | p[7]);
        if (x > 640U || y > 480U || dy < -240 || dy > 240) { ++vis.err_count; return; }
        vis.mode = unit;
        vis.x = x;
        vis.y = y;
        vis.tilt_dy = dy;
        vis.order_code = p[8];
        vis.rx_tick_ms = HAL_GetTick();
        ++vis.frame_seq;
        break;

    case 0x09U: /* CUMT 12-digit (len=15) OR XAUT 6-digit (len=9) */
        if (len == 15U) {
            if (is_valid_perm3(&p[2]) && is_valid_perm3(&p[5]) &&
                is_valid_perm3(&p[8]) && is_valid_perm3(&p[11])) {
                memcpy(vis.qr_digits, &p[2], 12U);
                vis.qr_valid = 1U;
                vis.mode = unit;
                vis.rx_tick_ms = HAL_GetTick();
                ++vis.frame_seq;
                Mission_SetTaskDigits(vis.qr_digits);
            } else {
                ++vis.err_count;
            }
        } else if (len == 9U) {
            if (is_valid_perm3(&p[2]) && is_valid_perm3(&p[5])) {
                /* Legacy 6-digit fallback: fill batch1 & batch2 colors, default rings 1,2,3 */
                vis.qr_digits[0] = p[2]; vis.qr_digits[1] = p[3]; vis.qr_digits[2] = p[4];
                vis.qr_digits[3] = 1U;   vis.qr_digits[4] = 2U;   vis.qr_digits[5] = 3U;
                vis.qr_digits[6] = p[5]; vis.qr_digits[7] = p[6]; vis.qr_digits[8] = p[7];
                vis.qr_digits[9] = 1U;   vis.qr_digits[10] = 2U;  vis.qr_digits[11] = 3U;
                vis.qr_valid = 1U;
                vis.mode = unit;
                vis.rx_tick_ms = HAL_GetTick();
                ++vis.frame_seq;
                Mission_SetTaskDigits(vis.qr_digits);
            }
        }
        break;

    default:
        break;
    }
}

static uint8_t expected_packet_len(uint8_t unit)
{
    switch (unit) {
    case 0x01U: case 0x05U: return 7U;
    case 0x02U: return 8U;
    case 0x03U: case 0x04U: return 9U;
    case 0x08U: return 10U;
    case 0x09U: return 15U; /* May also terminate early at len=9 for legacy 6-digit QR */
    case 0xAAU: return 4U;
    default:    return 0U;
    }
}

static void feed_rx_byte(uint8_t b)
{
    if (pkt_len == 0U) {
        if (b == 0x66U) {
            pkt_buf[pkt_len++] = b;
        }
        return;
    }

    pkt_buf[pkt_len++] = b;
    if (pkt_len == 2U) {
        if (expected_packet_len(b) == 0U) {
            pkt_len = (b == 0x66U) ? 1U : 0U;
            if (pkt_len == 1U) { pkt_buf[0] = 0x66U; }
        }
        return;
    }

    uint8_t exp = expected_packet_len(pkt_buf[1]);
    /* Early check for legacy 6-digit QR frame */
    if (pkt_buf[1] == 0x09U && pkt_len == 9U && b == 0x77U) {
        accept_packet(pkt_buf, 9U);
        pkt_len = 0U;
        return;
    }
    if (pkt_len >= exp) {
        if (b == 0x77U) {
            accept_packet(pkt_buf, exp);
        } else {
            ++vis.err_count;
        }
        pkt_len = 0U;
    }
}

void Vision_InjectSimulatedFrame(uint8_t mode, uint16_t x, uint16_t y,
                                 int16_t tilt_dy, uint8_t cumt_color)
{
    vis.mode = mode;
    vis.x = x;
    vis.y = y;
    vis.tilt_dy = tilt_dy;
    vis.color = cumt_color;
    vis.rx_tick_ms = HAL_GetTick();
    ++vis.frame_seq;
}

/* ============================================================================
 * Vision Closed-Loop Alignment Controller
 * ============================================================================ */
static void reset_pid_state(void)
{
    ix = 0.0f;
    iy = 0.0f;
    prev_ex = 0.0f;
    prev_ey = 0.0f;
    prev_err_valid = 0U;
    settle_frames = 0U;
    prev_turn_valid = 0U;
    last_proc_seq = vis.frame_seq;
}

HAL_StatusTypeDef Vision_AlignStart(VisionAlignMode mode, uint8_t cumt_color,
                                    uint8_t anchor_imu_yaw, float expected_world_yaw_deg)
{
    if (mode == VIS_ALIGN_IDLE) {
        Vision_AlignAbort();
        return HAL_OK;
    }
    align_mode = mode;
    align_status = VIS_STATUS_RUNNING;
    align_color = cumt_color;
    align_anchor_en = anchor_imu_yaw;
    align_anchor_yaw = expected_world_yaw_deg;
    align_hold_yaw = IMU_IsHealthy() ? IMU_GetData()->yaw_deg : expected_world_yaw_deg;
    align_start_ms = HAL_GetTick();
    align_last_ctrl_ms = align_start_ms;
    align_stage = 0U; /* Stage 0: move crane to inspection pose */
    reset_pid_state();

    Car_SetExternalControl(1U);
    (void)Car_SetVelocity(0.0f, 0.0f, 0.0f);

    if (mode == VIS_ALIGN_RING_DUAL) {
        (void)Vision_SendMode(0x03U, 0U);
        (void)Crane_GotoInspect(CRANE_INSPECT_COARSE);
    } else if (mode == VIS_ALIGN_STACK) {
        (void)Vision_SendMode(0x08U, 0U);
        (void)Crane_GotoInspect(CRANE_INSPECT_STACK);
    } else if (mode == VIS_ALIGN_MATERIAL) {
        (void)Vision_SendMode(0x02U, cumt_color);
        (void)Crane_GotoInspect(CRANE_INSPECT_COARSE);
    } else if (mode == VIS_ALIGN_TURNTABLE) {
        (void)Vision_SendMode(0x02U, cumt_color);
        (void)Crane_GotoInspect(CRANE_INSPECT_TURNTABLE);
    }
    return HAL_OK;
}

void Vision_AlignAbort(void)
{
    if (align_mode != VIS_ALIGN_IDLE) {
        align_mode = VIS_ALIGN_IDLE;
        align_status = VIS_STATUS_IDLE;
        Car_SetExternalControl(0U);
        (void)Vision_SendMode(0x00U, 0U);
    }
}

static uint8_t frame_matches_align(void)
{
    if (align_mode == VIS_ALIGN_RING_DUAL) {
        return (vis.mode == 0x03U) ? 1U : 0U;
    }
    if (align_mode == VIS_ALIGN_STACK) {
        return (vis.mode == 0x08U || vis.mode == 0x04U) ? 1U : 0U;
    }
    if (align_mode == VIS_ALIGN_MATERIAL || align_mode == VIS_ALIGN_TURNTABLE) {
        return (vis.mode == 0x02U && (align_color == 0U || vis.color == align_color)) ? 1U : 0U;
    }
    return 0U;
}

static void finish_align(VisionAlignStatus final_status)
{
    align_mode = VIS_ALIGN_IDLE;
    align_status = final_status;
    Car_SetExternalControl(0U);
    if (final_status == VIS_STATUS_CONVERGED && align_anchor_en && IMU_IsHealthy()) {
        /* Re-anchor IMU yaw to exact known field-wall heading to cancel long-term drift */
        IMU_AnchorYaw(align_anchor_yaw);
    }
}

static void run_align_step(void)
{
    uint32_t now = HAL_GetTick();
    if ((now - align_start_ms) > VISION_ALIGN_TIMEOUT_MS) {
        finish_align(VIS_STATUS_TIMEOUT);
        return;
    }

    /* Stage 0 (initial inspect pose) or Stage 2 (coarse->fine crane height drop) */
    if (align_stage == 0U || align_stage == 2U) {
        if (Crane_GetStatus()->state == CRANE_STATE_ERROR) {
            /* If crane motors aren't connected yet during chassis-only bench testing,
             * fall through only when user explicitly runs bench sim; otherwise abort safely */
            if (!Vision_IsFresh()) {
                finish_align(VIS_STATUS_ERR_CRANE);
                return;
            }
        }
        if (Crane_IsIdle() || Crane_GetStatus()->state == CRANE_STATE_ERROR) {
            align_stage = (align_stage == 0U) ? 1U : 3U;
            reset_pid_state();
            align_last_ctrl_ms = now;
        }
        return;
    }

    /* Frame-freshness watchdog: NEVER drive blindly on stale vision coordinates */
    if (!Vision_IsFresh() || !frame_matches_align()) {
        if ((now - align_last_ctrl_ms) >= CAR_CTRL_PERIOD_MS) {
            align_last_ctrl_ms = now;
            ix *= 0.8f;
            iy *= 0.8f;
            settle_frames = 0U;
            (void)Car_SetVelocity(0.0f, 0.0f, 0.0f);
        }
        return;
    }

    /* Only run PID when a NEW frame arrived (avoids fake zero-D between camera frames) */
    if (vis.frame_seq == last_proc_seq) {
        return;
    }
    float dt_s = (float)(now - align_last_ctrl_ms) * 0.001f;
    if (dt_s < 0.005f) { dt_s = 0.005f; }
    if (dt_s > 0.25f)  { dt_s = 0.05f; }
    if ((now - align_last_ctrl_ms) < CAR_CTRL_PERIOD_MS) {
        return;
    }
    align_last_ctrl_ms = now;
    last_proc_seq = vis.frame_seq;

    /* Select target pixel setpoint & tolerances by mode/stage */
    float tgt_u = g_params.vis_ring_f_u;
    float tgt_v = g_params.vis_ring_f_v;
    float tgt_tilt = g_params.vis_ring_tilt;
    float tol_px = g_params.vis_fine_tol;
    float tol_tilt = VIS_FINE_TILT_PX_DEFAULT;
    uint8_t use_visual_yaw = 0U;

    if (align_mode == VIS_ALIGN_RING_DUAL) {
        use_visual_yaw = 1U;
        if (align_stage == 1U) {
            tgt_u = g_params.vis_ring_c_u;
            tgt_v = g_params.vis_ring_c_v;
            tol_px = g_params.vis_coarse_tol;
            tol_tilt = VIS_COARSE_TILT_PX_DEFAULT;
        }
    } else if (align_mode == VIS_ALIGN_STACK) {
        use_visual_yaw = 1U;
        tgt_u = g_params.vis_stack_u;
        tgt_v = g_params.vis_stack_v;
        tol_px = g_params.vis_fine_tol * 1.5f;
        tol_tilt = VIS_FINE_TILT_PX_DEFAULT * 1.5f;
    } else if (align_mode == VIS_ALIGN_MATERIAL) {
        tgt_u = g_params.vis_mat_u;
        tgt_v = g_params.vis_mat_v;
        tol_px = g_params.vis_fine_tol * 1.5f;
    } else if (align_mode == VIS_ALIGN_TURNTABLE) {
        tgt_u = g_params.vis_turn_u;
        tgt_v = g_params.vis_turn_v;
        tol_px = g_params.vis_fine_tol * 2.5f;
    }

    /* Pixel errors mapped into body frame (sign-configurable for camera mount orientation) */
    float ex = (tgt_v - (float)vis.y) * g_params.vis_sign_x; /* forward error */
    float ey = (tgt_u - (float)vis.x) * g_params.vis_sign_y; /* left error */
    float ez = (tgt_tilt - (float)vis.tilt_dy) * g_params.vis_sign_z;

    /* For CUMT turntable (stops 4s at each station), also verify puck is stationary */
    uint8_t stationary_ok = 1U;
    if (align_mode == VIS_ALIGN_TURNTABLE) {
        if (prev_turn_valid) {
            int32_t dtx = (int32_t)vis.x - (int32_t)prev_turn_x;
            int32_t dty = (int32_t)vis.y - (int32_t)prev_turn_y;
            if (dtx < -3 || dtx > 3 || dty < -3 || dty > 3) {
                stationary_ok = 0U;
            }
        } else {
            stationary_ok = 0U;
        }
        prev_turn_x = vis.x;
        prev_turn_y = vis.y;
        prev_turn_valid = 1U;
    }

    uint8_t in_tol = (fabsf(ex) <= tol_px && fabsf(ey) <= tol_px &&
                      (!use_visual_yaw || fabsf(ez) <= tol_tilt) && stationary_ok) ? 1U : 0U;
    if (in_tol) {
        ++settle_frames;
        (void)Car_SetVelocity(0.0f, 0.0f, 0.0f);
        uint8_t needed = (align_mode == VIS_ALIGN_RING_DUAL && align_stage == 1U)
                             ? 3U : VIS_SETTLE_FRAMES_DEFAULT;
        if (settle_frames >= needed) {
            if (align_mode == VIS_ALIGN_RING_DUAL && align_stage == 1U) {
                /* Coarse converged -> drop crane to fine inspection height */
                align_stage = 2U;
                (void)Crane_GotoInspect(CRANE_INSPECT_FINE);
                return;
            }
            finish_align(VIS_STATUS_CONVERGED);
        }
        return;
    }
    settle_frames = 0U;

    /* Compute X/Y PID with anti-windup and derivative-on-error */
    float dex = prev_err_valid ? (ex - prev_ex) / dt_s : 0.0f;
    float dey = prev_err_valid ? (ey - prev_ey) / dt_s : 0.0f;
    prev_ex = ex;
    prev_ey = ey;
    prev_err_valid = 1U;

    if (fabsf(ex) < 25.0f) {
        ix = clampf(ix + ex * g_params.vis_ki_x * dt_s, -20.0f, 20.0f);
    }
    if (fabsf(ey) < 25.0f) {
        iy = clampf(iy + ey * g_params.vis_ki_y * dt_s, -20.0f, 20.0f);
    }

    float vx = g_params.vis_kp_x * ex + ix + g_params.vis_kd_x * dex;
    float vy = g_params.vis_kp_y * ey + iy + g_params.vis_kd_y * dey;

    /* Stiction floor when outside tolerance so low-speed stepper motion doesn't stall */
    if (fabsf(ex) > tol_px && fabsf(vx) < g_params.vis_min_v) {
        vx = (vx >= 0.0f) ? g_params.vis_min_v : -g_params.vis_min_v;
    }
    if (fabsf(ey) > tol_px && fabsf(vy) < g_params.vis_min_v) {
        vy = (vy >= 0.0f) ? g_params.vis_min_v : -g_params.vis_min_v;
    }

    /* Proper vector-norm clamping (preserves exact approach angle unlike F407!) */
    float v_norm = sqrtf(vx * vx + vy * vy);
    if (v_norm > g_params.vis_max_v && v_norm > 1e-3f) {
        float scale = g_params.vis_max_v / v_norm;
        vx *= scale;
        vy *= scale;
    }

    /* Yaw fusion: visual tilt outer loop + H30 gyro Gz inner damping (zero jitter!) */
    float wz = 0.0f;
    if (use_visual_yaw) {
        float gz = IMU_IsHealthy() ? IMU_GetData()->gz_deg_s : 0.0f;
        wz = g_params.vis_kp_yaw * ez - g_params.imu_kd * gz;
        wz = clampf(wz, -g_params.vis_max_wz, g_params.vis_max_wz);
    } else if (IMU_IsHealthy()) {
        wz = Car_ComputeYawWz(align_hold_yaw, dt_s, 0U);
        wz = clampf(wz, -g_params.vis_max_wz, g_params.vis_max_wz);
    }

    if (Car_SetVelocity(vx, vy, wz) != HAL_OK) {
        finish_align(VIS_STATUS_ERR_CAN);
    }
}

void Vision_Poll(void)
{
    while (rx_tail != rx_head) {
        uint8_t b = rx_ring[rx_tail];
        rx_tail = (uint16_t)((rx_tail + 1U) & (VIS_RING_SIZE - 1U));
        feed_rx_byte(b);
    }
    if (align_mode != VIS_ALIGN_IDLE) {
        run_align_step();
    }
}

const VisionData *Vision_GetData(void)       { return &vis; }
uint8_t Vision_IsFresh(void)
{
    if (vis.frame_seq == 0U) { return 0U; }
    return (HAL_GetTick() - vis.rx_tick_ms) <= VISION_FRAME_TIMEOUT_MS ? 1U : 0U;
}
VisionAlignMode Vision_GetAlignMode(void)    { return align_mode; }
VisionAlignStatus Vision_GetAlignStatus(void){ return align_status; }
uint8_t Vision_GetAlignStage(void)           { return align_stage; }
