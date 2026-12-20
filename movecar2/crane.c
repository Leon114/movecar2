#include "crane.h"
#include "car_config.h"
#include "car_params.h"
#include "movecar.h"
#include <math.h>
#include <string.h>

typedef enum {
    CSTEP_NONE = 0,
    CSTEP_MOVE_Z,
    CSTEP_MOVE_YR,
    CSTEP_MOVE_ALL,
    CSTEP_CLAW,
    CSTEP_HOME_AXIS,
    CSTEP_REL_AXIS
} CraneStepType;

typedef struct {
    CraneStepType type;
    float yaw_deg;
    float r_mm;
    float z_mm;
    float delta;
    uint16_t claw_us;
    uint8_t axis_id;
} CraneStep;

#define CRANE_QUEUE_CAP 16U

static CraneStatus crane;
static CraneStep queue[CRANE_QUEUE_CAP];
static uint8_t q_head;
static uint8_t q_tail;
static uint8_t q_count;

static uint8_t step_active;
static CraneStep cur_step;
static uint32_t step_start_ms;
static uint32_t last_poll_query_ms;
static uint32_t last_enc_poll_ms;
static uint8_t enc_poll_idx;
static uint8_t wait_mask; /* bit0=Yaw(ID5), bit1=R(ID6), bit2=Z(ID7) */
static volatile uint8_t axis_reached_mask;
static volatile uint8_t axis_homed_mask;
static volatile uint8_t axis_stall_mask;
static float last_yaw_cmd;
static float last_r_cmd;
static uint8_t claw_boot_zero_pending;
static uint32_t claw_boot_init_ms;

static inline float clampf(float v, float lo, float hi)
{
    if (v < lo) { return lo; }
    if (v > hi) { return hi; }
    return v;
}

/* R-zoned anti-chassis-collision Z upper bound:
 * Prevents claw base from pressing onto chassis top plate (measured contact at Z=+40 mm when R=60 mm). */
static float z_max_for_pose(float r_mm, float yaw_deg)
{
    if (r_mm < CRANE_R_CHASSIS_CLEAR_MM) {
        return CRANE_Z_OVER_CHASSIS_MAX_MM;
    }
    if ((yaw_deg > CRANE_WORK_YAW_MAX_DEG || yaw_deg < CRANE_WORK_YAW_MIN_DEG) &&
        r_mm < CRANE_R_DECK_CLEAR_MM) {
        return CRANE_Z_OVER_CHASSIS_MAX_MM;
    }
    return CRANE_Z_MAX_MM;
}

/* ============================================================================
 * ZP25S Single-Wire 115200 UART on PF9 (Core Board U23: Pin1=PF9, Pin2=5V_SERVO, Pin3=GND)
 * Verified hardware protocol: 8N1 @ 115200 bps, "#000P<us>T<ms>!" ASCII frames.
 * ============================================================================ */
static inline void pf9_tx_mode(void)
{
    GPIOF->BSRR = GPIO_PIN_9;
    GPIOF->OTYPER &= ~(1UL << 9U);
    uint32_t m = GPIOF->MODER;
    m &= ~(3UL << 18U);
    m |= (1UL << 18U);
    GPIOF->MODER = m;
}

static inline void pf9_rx_mode(void)
{
    uint32_t p = GPIOF->PUPDR;
    p &= ~(3UL << 18U);
    p |= (1UL << 18U); /* pull-up keeps line idle HIGH when ZP25S replies */
    GPIOF->PUPDR = p;
    GPIOF->MODER &= ~(3UL << 18U);
}

static void sw_uart_send_byte(uint8_t b, uint32_t bit_cycles)
{
    /* Mask interrupts only for one 87 us byte frame; pending UART/IMU IRQs run between bytes */
    __disable_irq();
    uint32_t t = DWT->CYCCNT;
    GPIOF->BSRR = (uint32_t)GPIO_PIN_9 << 16U; /* start bit */
    t += bit_cycles;
    while ((int32_t)(DWT->CYCCNT - t) < 0) {}

    for (uint8_t i = 0U; i < 8U; ++i) {
        GPIOF->BSRR = ((b >> i) & 1U) ? GPIO_PIN_9 : ((uint32_t)GPIO_PIN_9 << 16U);
        t += bit_cycles;
        while ((int32_t)(DWT->CYCCNT - t) < 0) {}
    }

    GPIOF->BSRR = GPIO_PIN_9; /* stop bit */
    t += bit_cycles;
    while ((int32_t)(DWT->CYCCNT - t) < 0) {}
    __enable_irq();
}

static void zp25s_send_pos(uint16_t pulse_us, uint16_t time_ms)
{
    char cmd[16];
    cmd[0] = '#'; cmd[1] = '0'; cmd[2] = '0'; cmd[3] = '0';
    cmd[4] = 'P';
    cmd[5] = (char)('0' + (pulse_us / 1000U) % 10U);
    cmd[6] = (char)('0' + (pulse_us / 100U) % 10U);
    cmd[7] = (char)('0' + (pulse_us / 10U) % 10U);
    cmd[8] = (char)('0' + pulse_us % 10U);
    cmd[9] = 'T';
    cmd[10] = (char)('0' + (time_ms / 1000U) % 10U);
    cmd[11] = (char)('0' + (time_ms / 100U) % 10U);
    cmd[12] = (char)('0' + (time_ms / 10U) % 10U);
    cmd[13] = (char)('0' + time_ms % 10U);
    cmd[14] = '!';
    cmd[15] = '\0';

    uint32_t bit_cycles = SystemCoreClock / 115200U;
    pf9_tx_mode();
    uint32_t idle_t = DWT->CYCCNT + bit_cycles * 2U;
    while ((int32_t)(DWT->CYCCNT - idle_t) < 0) {}
    for (uint8_t i = 0U; i < 15U; ++i) {
        sw_uart_send_byte((uint8_t)cmd[i], bit_cycles);
    }
    pf9_rx_mode();
}

static void claw_pwm_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    __HAL_RCC_GPIOF_CLK_ENABLE();

    GPIO_InitTypeDef gpio = {0};
    gpio.Pin = GPIO_PIN_9;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOF, &gpio);

    /* Defer claw zeroing by 800 ms in Crane_Poll() so ZP25S finishes power-on boot first */
    claw_boot_zero_pending = 1U;
    claw_boot_init_ms = HAL_GetTick();
    crane.claw_us = 0U;
}

void Crane_SetClawUs(uint16_t pulse_us)
{
    claw_boot_zero_pending = 0U;
    if (pulse_us < 500U)  { pulse_us = 500U; }
    if (pulse_us > 2500U) { pulse_us = 2500U; }
    uint16_t move_ms = (CRANE_CLAW_SETTLE_MS_DEFAULT > 60U)
                       ? (uint16_t)(CRANE_CLAW_SETTLE_MS_DEFAULT - 40U) : 200U;
    zp25s_send_pos(pulse_us, move_ms);
    crane.claw_us = pulse_us;
}

/* ============================================================================
 * X42S Emm_V5 CAN Motor Primitives (matching verified can_loopback_ram.c)
 * ============================================================================ */
static uint8_t axis_bit(uint8_t can_id)
{
    if (can_id == CRANE_YAW_CAN_ID) { return 0x01U; }
    if (can_id == CRANE_R_CAN_ID)   { return 0x02U; }
    if (can_id == CRANE_Z_CAN_ID)   { return 0x04U; }
    return 0U;
}

static void crane_on_can_rx(uint8_t motor_addr, uint8_t packet_idx,
                            const uint8_t *data, uint8_t length)
{
    (void)packet_idx;
    uint8_t bit = axis_bit(motor_addr);
    if (bit == 0U || length < 3U || data[length - 1U] != 0x6BU) {
        return;
    }
    /* Real-time encoder position reply: {0x36, sign, b3, b2, b1, b0, 0x6B} (65536 counts/motor_rev) */
    if (length == 7U && data[0] == 0x36U) {
        uint32_t mag = ((uint32_t)data[2] << 24U) | ((uint32_t)data[3] << 16U) |
                       ((uint32_t)data[4] << 8U) | data[5];
        int32_t cnt = (data[1] != 0U) ? -(int32_t)mag : (int32_t)mag;
        float revs = (float)cnt / 65536.0f;
        if (motor_addr == CRANE_YAW_CAN_ID) {
            float sgn = CRANE_YAW_DIR_POS_DEFAULT ? -1.0f : 1.0f;
            float ratio = (g_params.crane_yaw_ratio > 0.05f) ? g_params.crane_yaw_ratio : 1.0f;
            crane.yaw_deg = (revs * sgn / ratio) * 360.0f + g_params.crane_yaw_off;
        } else if (motor_addr == CRANE_R_CAN_ID) {
            float sgn = CRANE_R_DIR_POS_DEFAULT ? -1.0f : 1.0f;
            crane.r_mm = revs * sgn * g_params.crane_r_mm_rev;
        } else if (motor_addr == CRANE_Z_CAN_ID) {
            float sgn = CRANE_Z_DIR_POS_DEFAULT ? -1.0f : 1.0f;
            crane.z_mm = revs * sgn * g_params.crane_z_mm_rev;
        }
        crane.enc_mask |= bit;
        return;
    }
    /* Position command reached reply: {0xFD, 0x9F, 0x6B} */
    if (data[0] == 0xFDU && data[1] == 0x9FU) {
        axis_reached_mask |= bit;
        return;
    }
    /* Motor status query reply: {0x3A, status_byte, 0x6B} (bit1=reached, bit2=stall) */
    if (data[0] == 0x3AU) {
        if ((data[1] & 0x02U) != 0U) {
            axis_reached_mask |= bit;
        }
        if ((data[1] & 0x04U) != 0U) {
            axis_stall_mask |= bit;
        }
        return;
    }
    /* Homing status query reply: {0x3B, status_byte, 0x6B} (bit2=in_progress, bit3=fail) */
    if (data[0] == 0x3BU) {
        if ((data[1] & 0x0CU) == 0U) {
            axis_homed_mask |= bit;
        }
        return;
    }
    /* Homing command completion: {0x9A, 0x9F, 0x6B} */
    if (data[0] == 0x9AU && data[1] == 0x9FU) {
        axis_homed_mask |= bit;
    }
}

static HAL_StatusTypeDef emm_send_pos(uint8_t can_id, uint8_t dir_pos,
                                      float motor_revs, uint16_t rpm, uint8_t acc,
                                      uint8_t pos_mode)
{
    double pulses_d = (double)fabsf(motor_revs) * (double)CAR_EMM_PULSES_PER_MOTOR_REVOLUTION;
    if (pulses_d > (double)UINT32_MAX - 1.0) {
        return HAL_ERROR;
    }
    uint32_t steps = (uint32_t)(pulses_d + 0.5);
    uint8_t dir = dir_pos ^ (motor_revs < 0.0f ? 1U : 0U);
    if (rpm < 5U)    { rpm = 5U; }
    if (rpm > 3000U) { rpm = 3000U; }

    /* Emm_V5 13-byte position frame split into 2 extended CAN frames:
     * pos_mode: 0x00=rel to last target, 0x01=absolute, 0x02=rel to current real-time pos */
    uint8_t f0[8] = {
        0xFDU, dir, (uint8_t)(rpm >> 8U), (uint8_t)rpm, acc,
        (uint8_t)(steps >> 24U), (uint8_t)(steps >> 16U), (uint8_t)(steps >> 8U)
    };
    uint8_t f1[5] = {
        0xFDU, (uint8_t)steps, pos_mode, 0x00U /* immediate */, 0x6BU
    };

    axis_reached_mask &= (uint8_t)~axis_bit(can_id);
    HAL_StatusTypeDef st = Car_CanSendExt(((uint32_t)can_id << 8U) | 0U, f0, 8U, 40U);
    if (st != HAL_OK) { return st; }
    return Car_CanSendExt(((uint32_t)can_id << 8U) | 1U, f1, 5U, 40U);
}

static HAL_StatusTypeDef emm_send_home(uint8_t can_id)
{
    /* 0x9A mode=0x02: multi-turn sensorless stall homing (无限位碰撞回零) */
    uint8_t cmd[4] = {0x9AU, 0x02U, 0x00U, 0x6BU};
    axis_homed_mask &= (uint8_t)~axis_bit(can_id);
    return Car_CanSendExt((uint32_t)can_id << 8U, cmd, 4U, 40U);
}

static HAL_StatusTypeDef emm_send_clear_zero(uint8_t can_id)
{
    uint8_t cmd[3] = {0x0AU, 0x6DU, 0x6BU};
    return Car_CanSendExt((uint32_t)can_id << 8U, cmd, 3U, 40U);
}

static HAL_StatusTypeDef emm_send_stop_axis(uint8_t can_id)
{
    uint8_t cmd[4] = {0xFEU, 0x98U, 0x00U, 0x6BU};
    return Car_CanSendExt((uint32_t)can_id << 8U, cmd, 4U, 40U);
}

static HAL_StatusTypeDef emm_send_clear_stall(uint8_t can_id)
{
    /* Emm_V5 release stall protection (解除堵转保护): {0x0E, 0x52, 0x6B} */
    uint8_t cmd[3] = {0x0EU, 0x52U, 0x6BU};
    return Car_CanSendExt((uint32_t)can_id << 8U, cmd, 3U, 40U);
}

static void emm_query_status(uint8_t can_id, uint8_t homing_query)
{
    uint8_t cmd[2] = {homing_query ? 0x3BU : 0x3AU, 0x6BU};
    (void)Car_CanSendExt((uint32_t)can_id << 8U, cmd, 2U, 20U);
}

static void emm_query_pos(uint8_t can_id)
{
    uint8_t cmd[2] = {0x36U, 0x6BU};
    (void)Car_CanSendExt((uint32_t)can_id << 8U, cmd, 2U, 10U);
}

static HAL_StatusTypeDef command_yaw(float yaw_deg)
{
    yaw_deg = clampf(yaw_deg, CRANE_YAW_MIN_DEG, CRANE_YAW_MAX_DEG);
    /* Apply visual self-calibration zero offset + empirical CW/CCW approach backlash trim */
    float cmd_deg = yaw_deg - g_params.crane_yaw_off;
    if (yaw_deg < last_yaw_cmd - 0.5f) {
        cmd_deg -= g_params.crane_backlash;
    } else if (yaw_deg > last_yaw_cmd + 0.5f) {
        cmd_deg += g_params.crane_backlash;
    }
    last_yaw_cmd = yaw_deg;
    if ((crane.enc_mask & axis_bit(CRANE_YAW_CAN_ID)) == 0U) {
        crane.yaw_deg = yaw_deg;
    }

    float revs = (cmd_deg / 360.0f) * g_params.crane_yaw_ratio;
    uint16_t rpm = (uint16_t)clampf(g_params.crane_yaw_rpm, 10.0f, 1500.0f);
    uint8_t acc = (uint8_t)clampf(g_params.crane_acc, 0.0f, 255.0f);
    return emm_send_pos(CRANE_YAW_CAN_ID, CRANE_YAW_DIR_POS_DEFAULT, revs, rpm, acc, 0x01U);
}

static HAL_StatusTypeDef command_z(float z_mm, float ref_r_mm, float ref_yaw_deg)
{
    float z_hi = z_max_for_pose(ref_r_mm, ref_yaw_deg);
    z_mm = clampf(z_mm, CRANE_Z_MIN_MM, z_hi);
    if ((crane.enc_mask & axis_bit(CRANE_Z_CAN_ID)) == 0U) {
        crane.z_mm = z_mm;
    }
    float revs = z_mm / g_params.crane_z_mm_rev;
    uint16_t rpm = (uint16_t)clampf(g_params.crane_z_rpm, 10.0f, 2000.0f);
    uint8_t acc = (uint8_t)clampf(g_params.crane_acc, 0.0f, 255.0f);
    return emm_send_pos(CRANE_Z_CAN_ID, CRANE_Z_DIR_POS_DEFAULT, revs, rpm, acc, 0x01U);
}

static HAL_StatusTypeDef command_r(float r_mm)
{
#if CRANE_HAS_R_AXIS
    r_mm = clampf(r_mm, CRANE_R_MIN_MM, CRANE_R_MAX_MM);
    last_r_cmd = r_mm;
    if ((crane.enc_mask & axis_bit(CRANE_R_CAN_ID)) == 0U) {
        crane.r_mm = r_mm;
    }
    float revs = r_mm / g_params.crane_r_mm_rev;
    uint16_t rpm = (uint16_t)clampf(g_params.crane_r_rpm, 10.0f, 1500.0f);
    uint8_t acc = (uint8_t)clampf(g_params.crane_acc, 0.0f, 255.0f);
    return emm_send_pos(CRANE_R_CAN_ID, CRANE_R_DIR_POS_DEFAULT, revs, rpm, acc, 0x01U);
#else
    last_r_cmd = r_mm;
    crane.r_mm = r_mm;
    return HAL_OK;
#endif
}

static HAL_StatusTypeDef command_axis_rel(CraneAxis axis, float delta)
{
    uint8_t acc = (uint8_t)clampf(g_params.crane_acc, 0.0f, 255.0f);
    if (axis == CRANE_AXIS_YAW) {
        float revs = (delta / 360.0f) * g_params.crane_yaw_ratio;
        uint16_t rpm = (uint16_t)clampf(g_params.crane_yaw_rpm, 10.0f, 1500.0f);
        return emm_send_pos(CRANE_YAW_CAN_ID, CRANE_YAW_DIR_POS_DEFAULT, revs, rpm, acc, 0x02U);
    } else if (axis == CRANE_AXIS_R) {
#if CRANE_HAS_R_AXIS
        float revs = delta / g_params.crane_r_mm_rev;
        uint16_t rpm = (uint16_t)clampf(g_params.crane_r_rpm, 10.0f, 1500.0f);
        return emm_send_pos(CRANE_R_CAN_ID, CRANE_R_DIR_POS_DEFAULT, revs, rpm, acc, 0x02U);
#else
        return HAL_OK;
#endif
    } else if (axis == CRANE_AXIS_Z) {
        /* Anti-chassis-collision guard on downward relative jog when live Z & R encoders are online */
        if (delta > 0.0f && (crane.enc_mask & 0x06U) == 0x06U) {
            float ref_yaw = (crane.enc_mask & 0x01U) ? crane.yaw_deg : last_yaw_cmd;
            float z_hi = z_max_for_pose(crane.r_mm, ref_yaw);
            if (crane.z_mm >= z_hi - 0.1f) {
                axis_reached_mask |= axis_bit(CRANE_Z_CAN_ID);
                return HAL_OK;
            }
            if (crane.z_mm + delta > z_hi) {
                delta = z_hi - crane.z_mm;
            }
        }
        float revs = delta / g_params.crane_z_mm_rev;
        uint16_t rpm = (uint16_t)clampf(g_params.crane_z_rpm, 10.0f, 2000.0f);
        return emm_send_pos(CRANE_Z_CAN_ID, CRANE_Z_DIR_POS_DEFAULT, revs, rpm, acc, 0x02U);
    }
    return HAL_ERROR;
}

/* ============================================================================
 * Step Queue Helpers
 * ============================================================================ */
static void queue_clear(void)
{
    q_head = 0U;
    q_tail = 0U;
    q_count = 0U;
    step_active = 0U;
    wait_mask = 0U;
}

static HAL_StatusTypeDef queue_push(const CraneStep *step)
{
    if (q_count >= CRANE_QUEUE_CAP) {
        return HAL_ERROR;
    }
    queue[q_tail] = *step;
    q_tail = (uint8_t)((q_tail + 1U) % CRANE_QUEUE_CAP);
    ++q_count;
    return HAL_OK;
}

static HAL_StatusTypeDef push_z(float z_mm)
{
    CraneStep s = {.type = CSTEP_MOVE_Z, .z_mm = z_mm};
    return queue_push(&s);
}

static HAL_StatusTypeDef push_yr(float yaw_deg, float r_mm)
{
    CraneStep s = {.type = CSTEP_MOVE_YR, .yaw_deg = yaw_deg, .r_mm = r_mm};
    return queue_push(&s);
}

static HAL_StatusTypeDef push_claw(uint16_t us)
{
    CraneStep s = {.type = CSTEP_CLAW, .claw_us = us};
    return queue_push(&s);
}

static HAL_StatusTypeDef push_home(uint8_t axis_id)
{
    CraneStep s = {.type = CSTEP_HOME_AXIS, .axis_id = axis_id};
    return queue_push(&s);
}

/* ============================================================================
 * Public API
 * ============================================================================ */
HAL_StatusTypeDef Crane_Init(void)
{
    memset(&crane, 0, sizeof(crane));
    queue_clear();
    last_yaw_cmd = 0.0f;
    last_r_cmd = 0.0f;
    claw_pwm_init();
    Car_CanRegisterRxCallback(crane_on_can_rx);
    crane.state = CRANE_STATE_IDLE;
    return HAL_OK;
}

const CraneStatus *Crane_GetStatus(void)
{
    return &crane;
}

uint8_t Crane_IsIdle(void)
{
    return (crane.state == CRANE_STATE_IDLE && !step_active && q_count == 0U) ? 1U : 0U;
}

HAL_StatusTypeDef Crane_StopAll(void)
{
    queue_clear();
    crane.state = CRANE_STATE_IDLE;
    HAL_StatusTypeDef s1 = emm_send_stop_axis(CRANE_YAW_CAN_ID);
    HAL_StatusTypeDef s2 = emm_send_stop_axis(CRANE_Z_CAN_ID);
#if CRANE_HAS_R_AXIS
    HAL_StatusTypeDef s3 = emm_send_stop_axis(CRANE_R_CAN_ID);
#else
    HAL_StatusTypeDef s3 = HAL_OK;
#endif
    return (s1 == HAL_OK && s2 == HAL_OK && s3 == HAL_OK) ? HAL_OK : HAL_ERROR;
}

HAL_StatusTypeDef Crane_ClearStallAll(void)
{
    queue_clear();
    axis_stall_mask = 0U;
    crane.last_error = 0U;
    crane.state = CRANE_STATE_IDLE;
    HAL_StatusTypeDef s1 = emm_send_clear_stall(CRANE_YAW_CAN_ID);
    HAL_StatusTypeDef s2 = emm_send_clear_stall(CRANE_Z_CAN_ID);
#if CRANE_HAS_R_AXIS
    HAL_StatusTypeDef s3 = emm_send_clear_stall(CRANE_R_CAN_ID);
#else
    HAL_StatusTypeDef s3 = HAL_OK;
#endif
    return (s1 == HAL_OK && s2 == HAL_OK && s3 == HAL_OK) ? HAL_OK : HAL_ERROR;
}

HAL_StatusTypeDef Crane_SetCurrentAsZero(void)
{
    queue_clear();
    HAL_StatusTypeDef s1 = emm_send_clear_zero(CRANE_YAW_CAN_ID);
    HAL_StatusTypeDef s2 = emm_send_clear_zero(CRANE_Z_CAN_ID);
#if CRANE_HAS_R_AXIS
    HAL_StatusTypeDef s3 = emm_send_clear_zero(CRANE_R_CAN_ID);
#else
    HAL_StatusTypeDef s3 = HAL_OK;
#endif
    crane.yaw_deg = 0.0f;
    crane.r_mm = 0.0f;
    crane.z_mm = 0.0f;
    last_yaw_cmd = 0.0f;
    last_r_cmd = 0.0f;
    g_params.crane_yaw_off = 0.0f;
    crane.homed = 1U;
    crane.state = CRANE_STATE_IDLE;
    crane.last_error = 0U;
    return (s1 == HAL_OK && s2 == HAL_OK && s3 == HAL_OK) ? HAL_OK : HAL_ERROR;
}

HAL_StatusTypeDef Crane_ZeroYawOnly(void)
{
    /* Zero ONLY ID 5 (Yaw) encoder while preserving Z & R zeros (for visual re-zero after微调回正) */
    HAL_StatusTypeDef s1 = emm_send_clear_zero(CRANE_YAW_CAN_ID);
    crane.yaw_deg = 0.0f;
    last_yaw_cmd = 0.0f;
    g_params.crane_yaw_off = 0.0f;
    crane.last_error = 0U;
    return s1;
}

HAL_StatusTypeDef Crane_HomeAll(void)
{
    queue_clear();
    crane.homed = 0U;
    crane.last_error = 0U;
    /* Safe homing order: open claw -> lift Z to top -> retract R -> home Yaw */
    if (push_claw((uint16_t)g_params.claw_open_wide) != HAL_OK) { return HAL_ERROR; }
    if (push_home(CRANE_Z_CAN_ID) != HAL_OK) { return HAL_ERROR; }
#if CRANE_HAS_R_AXIS
    if (push_home(CRANE_R_CAN_ID) != HAL_OK) { return HAL_ERROR; }
#endif
    if (push_home(CRANE_YAW_CAN_ID) != HAL_OK) { return HAL_ERROR; }
    crane.state = CRANE_STATE_HOMING;
    return HAL_OK;
}

HAL_StatusTypeDef Crane_MoveSafe(float yaw_deg, float r_mm, float z_mm)
{
    if (q_count > CRANE_QUEUE_CAP - 3U) { return HAL_ERROR; }
    uint8_t need_lift = (fabsf(yaw_deg - crane.yaw_deg) > 2.0f ||
                         fabsf(r_mm - crane.r_mm) > 5.0f) &&
                        (crane.z_mm > g_params.crane_z_safe + 2.0f);
    if (need_lift) {
        (void)push_z(g_params.crane_z_safe);
    }
    (void)push_yr(yaw_deg, r_mm);
    (void)push_z(z_mm);
    crane.last_error = 0U;
    crane.state = CRANE_STATE_BUSY;
    return HAL_OK;
}

HAL_StatusTypeDef Crane_MoveDirect(float yaw_deg, float r_mm, float z_mm)
{
    CraneStep s = {.type = CSTEP_MOVE_ALL, .yaw_deg = yaw_deg, .r_mm = r_mm, .z_mm = z_mm};
    if (queue_push(&s) != HAL_OK) { return HAL_ERROR; }
    crane.last_error = 0U;
    crane.state = CRANE_STATE_BUSY;
    return HAL_OK;
}

HAL_StatusTypeDef Crane_MoveAxisRelative(CraneAxis axis, float delta)
{
    if ((unsigned int)axis > (unsigned int)CRANE_AXIS_Z || !isfinite(delta)) {
        return HAL_ERROR;
    }
    float max_step = (axis == CRANE_AXIS_YAW) ? 360.0f : 200.0f;
    if (fabsf(delta) > max_step) {
        return HAL_ERROR;
    }
    if (fabsf(delta) < 1e-4f) {
        return HAL_OK;
    }
    if (crane.state == CRANE_STATE_HOMING) {
        return HAL_ERROR;
    }
    if (crane.state == CRANE_STATE_IDLE || crane.state == CRANE_STATE_ERROR) {
        queue_clear();
    } else if (cur_step.type != CSTEP_REL_AXIS) {
        return HAL_ERROR;
    }
    uint8_t id = (axis == CRANE_AXIS_YAW) ? CRANE_YAW_CAN_ID
               : (axis == CRANE_AXIS_R)   ? CRANE_R_CAN_ID : CRANE_Z_CAN_ID;
    CraneStep s = {.type = CSTEP_REL_AXIS, .delta = delta, .axis_id = id};
    if (queue_push(&s) != HAL_OK) { return HAL_ERROR; }
    crane.last_error = 0U;
    crane.state = CRANE_STATE_BUSY;
    return HAL_OK;
}

HAL_StatusTypeDef Crane_GotoInspect(CraneInspectStage stage)
{
    float r = g_params.insp_c_r;
    float z = g_params.insp_c_z;
    if (stage == CRANE_INSPECT_FINE) {
        r = g_params.insp_f_r;
        z = g_params.insp_f_z;
    } else if (stage == CRANE_INSPECT_STACK) {
        r = g_params.insp_c_r;
        z = g_params.insp_s_z;
    } else if (stage == CRANE_INSPECT_TURNTABLE) {
        r = g_params.insp_t_r;
        z = g_params.insp_t_z;
    }
    if (push_claw((uint16_t)g_params.claw_open_wide) != HAL_OK) { return HAL_ERROR; }
    return Crane_MoveSafe(g_params.insp_yaw, r, z);
}

HAL_StatusTypeDef Crane_GotoTray(uint8_t tray_slot_0to2, uint8_t lower_to_tray)
{
    if (tray_slot_0to2 > 2U) { return HAL_ERROR; }
    float ty = g_params.tray_yaw[tray_slot_0to2];
    float tr = g_params.tray_r;
    float z = lower_to_tray ? g_params.crane_z_tray : g_params.crane_z_safe;
    if (q_count > CRANE_QUEUE_CAP - 4U) { return HAL_ERROR; }
    if (crane.z_mm > g_params.crane_z_safe + 2.0f) {
        (void)push_z(g_params.crane_z_safe);
    }
    /* Unidirectional CCW (+Yaw) anti-backlash approach for belt-driven Yaw axis */
    if (crane.yaw_deg > ty - 3.0f) {
        (void)push_yr(ty - 15.0f, tr);
    }
    (void)push_yr(ty, tr);
    (void)push_z(z);
    crane.last_error = 0U;
    crane.state = CRANE_STATE_BUSY;
    return HAL_OK;
}

HAL_StatusTypeDef Crane_GotoRing(uint8_t ring_1to3, uint8_t is_stack_top, uint8_t lower_to_ring)
{
    if (ring_1to3 < 1U || ring_1to3 > 3U) { return HAL_ERROR; }
    uint8_t idx = (uint8_t)(ring_1to3 - 1U);
    float z = g_params.crane_z_safe;
    if (lower_to_ring) {
        z = g_params.crane_z_ground - (is_stack_top ? g_params.crane_z_stack_off : 0.0f);
        if (z < CRANE_Z_MIN_MM) { z = CRANE_Z_MIN_MM; }
    }
    return Crane_MoveSafe(g_params.ring_yaw[idx], g_params.ring_r[idx], z);
}

HAL_StatusTypeDef Crane_PickRingToTray(uint8_t ring_1to3, uint8_t tray_slot_0to2, uint8_t is_stack_top)
{
    if (ring_1to3 < 1U || ring_1to3 > 3U || tray_slot_0to2 > 2U) {
        return HAL_ERROR;
    }
    uint8_t r_idx = (uint8_t)(ring_1to3 - 1U);
    float z_pick = g_params.crane_z_ground - (is_stack_top ? g_params.crane_z_stack_off : 0.0f);
    if (z_pick < CRANE_Z_MIN_MM) { z_pick = CRANE_Z_MIN_MM; }

    queue_clear();
    (void)push_z(g_params.crane_z_safe);
    (void)push_claw((uint16_t)g_params.claw_open_gnd);
    (void)push_yr(g_params.ring_yaw[r_idx], g_params.ring_r[r_idx]);
    (void)push_z(z_pick);
    (void)push_claw((uint16_t)g_params.claw_close);
    (void)push_z(g_params.crane_z_safe);
    (void)push_yr(g_params.tray_yaw[tray_slot_0to2], g_params.tray_r);
    (void)push_z(g_params.crane_z_tray);
    (void)push_claw((uint16_t)g_params.claw_open_tray);
    (void)push_z(g_params.crane_z_safe);

    crane.last_error = 0U;
    crane.state = CRANE_STATE_BUSY;
    return HAL_OK;
}

HAL_StatusTypeDef Crane_PlaceTrayToRing(uint8_t tray_slot_0to2, uint8_t ring_1to3, uint8_t is_stack_top)
{
    if (ring_1to3 < 1U || ring_1to3 > 3U || tray_slot_0to2 > 2U) {
        return HAL_ERROR;
    }
    uint8_t r_idx = (uint8_t)(ring_1to3 - 1U);
    float z_place = g_params.crane_z_ground - (is_stack_top ? g_params.crane_z_stack_off : 0.0f);
    if (z_place < CRANE_Z_MIN_MM) { z_place = CRANE_Z_MIN_MM; }
    uint16_t open_release = is_stack_top ? (uint16_t)g_params.claw_open_wide
                                         : (uint16_t)g_params.claw_open_gnd;

    queue_clear();
    (void)push_z(g_params.crane_z_safe);
    (void)push_claw((uint16_t)g_params.claw_open_tray);
    if (crane.yaw_deg > g_params.tray_yaw[tray_slot_0to2] - 3.0f) {
        (void)push_yr(g_params.tray_yaw[tray_slot_0to2] - 15.0f, g_params.tray_r);
    }
    (void)push_yr(g_params.tray_yaw[tray_slot_0to2], g_params.tray_r);
    (void)push_z(g_params.crane_z_tray);
    (void)push_claw((uint16_t)g_params.claw_close);
    (void)push_z(g_params.crane_z_safe);
    (void)push_yr(g_params.ring_yaw[r_idx], g_params.ring_r[r_idx]);
    (void)push_z(z_place);
    (void)push_claw(open_release);
    (void)push_z(g_params.crane_z_safe);

    crane.last_error = 0U;
    crane.state = CRANE_STATE_BUSY;
    return HAL_OK;
}

HAL_StatusTypeDef Crane_PickTurntableToTray(uint8_t tray_slot_0to2)
{
    if (tray_slot_0to2 > 2U) { return HAL_ERROR; }
    queue_clear();
    (void)push_claw((uint16_t)g_params.claw_open_turn);
    (void)push_z(g_params.crane_z_turn);
    (void)push_claw((uint16_t)g_params.claw_close);
    (void)push_z(g_params.crane_z_safe);
    (void)push_yr(g_params.tray_yaw[tray_slot_0to2], g_params.tray_r);
    (void)push_z(g_params.crane_z_tray);
    (void)push_claw((uint16_t)g_params.claw_open_tray);
    (void)push_z(g_params.crane_z_safe);

    crane.last_error = 0U;
    crane.state = CRANE_STATE_BUSY;
    return HAL_OK;
}

/* ============================================================================
 * Non-Blocking State Machine Poll
 * ============================================================================ */
static void start_next_step(void)
{
    if (q_count == 0U) {
        step_active = 0U;
        if (crane.state == CRANE_STATE_HOMING) {
            crane.homed = 1U;
            crane.yaw_deg = 0.0f;
            crane.r_mm = 0.0f;
            crane.z_mm = 0.0f;
            last_yaw_cmd = 0.0f;
            last_r_cmd = 0.0f;
        }
        crane.state = CRANE_STATE_IDLE;
        return;
    }

    cur_step = queue[q_head];
    q_head = (uint8_t)((q_head + 1U) % CRANE_QUEUE_CAP);
    --q_count;

    step_active = 1U;
    step_start_ms = HAL_GetTick();
    last_poll_query_ms = step_start_ms;
    wait_mask = 0U;
    HAL_StatusTypeDef st = HAL_OK;

    switch (cur_step.type) {
    case CSTEP_CLAW:
        Crane_SetClawUs(cur_step.claw_us);
        break;
    case CSTEP_MOVE_Z: {
        float ref_r = (crane.enc_mask & axis_bit(CRANE_R_CAN_ID)) ? crane.r_mm : last_r_cmd;
        float ref_y = (crane.enc_mask & axis_bit(CRANE_YAW_CAN_ID)) ? crane.yaw_deg : last_yaw_cmd;
        /* If previous step in queue just positioned R/Yaw, prefer commanded pose when live 0x36 lags */
        if (fabsf(last_r_cmd - ref_r) > 5.0f && last_r_cmd >= CRANE_R_CHASSIS_CLEAR_MM) {
            ref_r = last_r_cmd;
        }
        if (fabsf(last_yaw_cmd - ref_y) > 3.0f) {
            ref_y = last_yaw_cmd;
        }
        st = command_z(cur_step.z_mm, ref_r, ref_y);
        wait_mask = axis_bit(CRANE_Z_CAN_ID);
        break;
    }
    case CSTEP_MOVE_YR:
        st = command_yaw(cur_step.yaw_deg);
        wait_mask = axis_bit(CRANE_YAW_CAN_ID);
#if CRANE_HAS_R_AXIS
        if (st == HAL_OK) {
            st = command_r(cur_step.r_mm);
            wait_mask |= axis_bit(CRANE_R_CAN_ID);
        }
#endif
        break;
    case CSTEP_MOVE_ALL: {
        float tgt_y = clampf(cur_step.yaw_deg, CRANE_YAW_MIN_DEG, CRANE_YAW_MAX_DEG);
        float tgt_r = clampf(cur_step.r_mm, CRANE_R_MIN_MM, CRANE_R_MAX_MM);
        st = command_yaw(tgt_y);
        wait_mask = axis_bit(CRANE_YAW_CAN_ID);
        if (st == HAL_OK) {
            st = command_z(cur_step.z_mm, tgt_r, tgt_y);
            wait_mask |= axis_bit(CRANE_Z_CAN_ID);
        }
#if CRANE_HAS_R_AXIS
        if (st == HAL_OK) {
            st = command_r(tgt_r);
            wait_mask |= axis_bit(CRANE_R_CAN_ID);
        }
#endif
        break;
    }
    case CSTEP_HOME_AXIS:
        st = emm_send_home(cur_step.axis_id);
        wait_mask = axis_bit(cur_step.axis_id);
        break;
    case CSTEP_REL_AXIS: {
        CraneAxis ax = (cur_step.axis_id == CRANE_YAW_CAN_ID) ? CRANE_AXIS_YAW
                     : (cur_step.axis_id == CRANE_R_CAN_ID)   ? CRANE_AXIS_R : CRANE_AXIS_Z;
        st = command_axis_rel(ax, cur_step.delta);
        wait_mask = axis_bit(cur_step.axis_id);
        break;
    }
    default:
        step_active = 0U;
        break;
    }

    if (st != HAL_OK) {
        queue_clear();
        crane.last_error = 1U; /* CAN TX error */
        crane.state = CRANE_STATE_ERROR;
    }
}

void Crane_Poll(void)
{
    uint32_t now = HAL_GetTick();

    /* Power-on delayed claw zeroing: wait 800 ms for ZP25S boot, then close smoothly to claw_close (1480 us) */
    if (claw_boot_zero_pending && (now - claw_boot_init_ms) >= 800U) {
        claw_boot_zero_pending = 0U;
        uint16_t zero_us = (uint16_t)clampf(g_params.claw_close,
                                            (float)CRANE_CLAW_MIN_US,
                                            (float)CRANE_CLAW_MAX_US);
        zp25s_send_pos(zero_us, 350U);
        crane.claw_us = zero_us;
    }

    /* Live 0x36 encoder readback for IDs 5/6/7 (skip during homing & closed-loop chassis moves) */
    if (crane.state != CRANE_STATE_HOMING &&
        Car_GetControlMode() != CAR_MODE_TRANSLATE_CL &&
        Car_GetControlMode() != CAR_MODE_TURN_YAW &&
        (now - last_enc_poll_ms) >= 50U) {
        static const uint8_t ids[3] = {CRANE_YAW_CAN_ID, CRANE_R_CAN_ID, CRANE_Z_CAN_ID};
        last_enc_poll_ms = now;
        emm_query_pos(ids[enc_poll_idx]);
        enc_poll_idx = (uint8_t)((enc_poll_idx + 1U) % 3U);
    }

    if (crane.state == CRANE_STATE_IDLE || crane.state == CRANE_STATE_ERROR) {
        return;
    }
    if (!step_active) {
        start_next_step();
        return;
    }

    if (cur_step.type == CSTEP_CLAW) {
        if ((now - step_start_ms) >= CRANE_CLAW_SETTLE_MS_DEFAULT) {
            step_active = 0U;
            start_next_step();
        }
        return;
    }

    uint8_t is_homing = (cur_step.type == CSTEP_HOME_AXIS) ? 1U : 0U;
    uint32_t timeout = is_homing ? CRANE_HOME_TIMEOUT_MS : CRANE_MOVE_TIMEOUT_MS;
    uint8_t done_mask = is_homing ? axis_homed_mask : axis_reached_mask;

    if ((done_mask & wait_mask) == wait_mask) {
        step_active = 0U;
        start_next_step();
        return;
    }

    if ((now - step_start_ms) >= timeout) {
        queue_clear();
        crane.last_error = 2U; /* Timeout */
        crane.state = CRANE_STATE_ERROR;
        return;
    }

    /* Periodically query 0x3A (position reached) or 0x3B (homing done) every 250 ms
     * so we never miss completion even if an async 0x9F reply was dropped or motor was already at target */
    if ((now - last_poll_query_ms) >= 250U) {
        last_poll_query_ms = now;
        uint8_t pending = (uint8_t)(wait_mask & (uint8_t)~done_mask);
        if (pending & axis_bit(CRANE_YAW_CAN_ID)) { emm_query_status(CRANE_YAW_CAN_ID, is_homing); }
        if (pending & axis_bit(CRANE_Z_CAN_ID))   { emm_query_status(CRANE_Z_CAN_ID, is_homing); }
        if (pending & axis_bit(CRANE_R_CAN_ID))   { emm_query_status(CRANE_R_CAN_ID, is_homing); }
    }
}
