/* X42S Emm: CAN node IDs 1-4 map to LF, RF, LR, RR. */
#include "movecar.h"
#include "car_config.h"
#include "car_params.h"
#include "imu_h30.h"
#include <float.h>
#include <math.h>
#include <string.h>

static FDCAN_HandleTypeDef *car_can;
static uint8_t wheel_forward_dir[4];
static CarCanRxCallback ext_rx_cb;

static float last_wheel_v[4];
static CarControlMode ctrl_mode = CAR_MODE_IDLE;
static CarMotionResult last_result = CAR_RESULT_OK;
static uint32_t last_ctrl_tick;
static uint32_t motion_start_tick;
static uint32_t motion_timeout_ms;

/* Yaw PID state */
static float yaw_integral;
static float target_yaw_deg;

/* Closed-loop translation state (4-wheel 0x36 encoder odometry + IMU yaw lock) */
static float cl_angle_rad;
static float cl_dist_target_mm;
static float cl_dist_done_mm;
static float cl_speed_mm_s;
static float cl_curr_v_mm_s;
static uint32_t cl_settle_start;

static volatile int32_t wheel_pos[4];
static volatile uint8_t wheel_pos_valid[4];
static int32_t cl_start_pos[4];
static uint8_t cl_enc_active;
static uint8_t cl_poll_phase;
static uint8_t cl_rx_batch_mask;

/* Manual velocity deadman state */
static float man_vx, man_vy, man_wz;
static uint8_t man_lock_heading;
static uint32_t man_last_cmd_ms;

static inline float clampf(float v, float lo, float hi)
{
    if (v < lo) { return lo; }
    if (v > hi) { return hi; }
    return v;
}

static uint32_t length_to_dlc(uint8_t len)
{
    if (len > 8U) { len = 8U; }
    return ((uint32_t)len) << 16U;
}

static void can_check_bus_off(void)
{
    if (car_can == NULL) {
        return;
    }
    if ((car_can->Instance->PSR & FDCAN_PSR_BO) != 0U) {
        /* Clear INIT bit to trigger STM32 FDCAN Bus-Off recovery sequence */
        car_can->Instance->CCCR &= ~FDCAN_CCCR_INIT;
    }
}

HAL_StatusTypeDef Car_CanSendExt(uint32_t ext_id, const uint8_t *data,
                                 uint8_t length, uint32_t timeout_ms)
{
    if (car_can == NULL || (data == NULL && length > 0U) || length > 8U) {
        return HAL_ERROR;
    }
    can_check_bus_off();

    uint8_t buf[8] = {0};
    if (length > 0U) {
        memcpy(buf, data, length);
    }

    FDCAN_TxHeaderTypeDef header = {
        .Identifier = ext_id,
        .IdType = FDCAN_EXTENDED_ID,
        .TxFrameType = FDCAN_DATA_FRAME,
        .DataLength = length_to_dlc(length),
        .ErrorStateIndicator = FDCAN_ESI_ACTIVE,
        .BitRateSwitch = FDCAN_BRS_OFF,
        .FDFormat = FDCAN_CLASSIC_CAN,
        .TxEventFifoControl = FDCAN_NO_TX_EVENTS,
        .MessageMarker = 0U
    };

    uint32_t start = HAL_GetTick();
    while (HAL_FDCAN_GetTxFifoFreeLevel(car_can) == 0U) {
        if ((HAL_GetTick() - start) >= timeout_ms) {
            return HAL_TIMEOUT;
        }
    }
    HAL_StatusTypeDef status = HAL_FDCAN_AddMessageToTxFifoQ(car_can, &header, buf);
    if (status != HAL_OK) {
        return status;
    }
    if (timeout_ms == 0U) {
        return HAL_OK;
    }
    uint32_t request = HAL_FDCAN_GetLatestTxFifoQRequestBuffer(car_can);
    start = HAL_GetTick();
    while ((car_can->Instance->TXBTO & request) == 0U) {
        if ((HAL_GetTick() - start) >= timeout_ms) {
            (void)HAL_FDCAN_AbortTxRequest(car_can, request);
            return HAL_TIMEOUT;
        }
    }
    return HAL_OK;
}

HAL_StatusTypeDef Car_CanSyncTrigger(void)
{
    uint8_t cmd[] = {0xFFU, 0x66U, 0x6BU};
    return Car_CanSendExt(0x0000U, cmd, (uint8_t)sizeof(cmd), 40U);
}

void Car_CanRegisterRxCallback(CarCanRxCallback cb)
{
    ext_rx_cb = cb;
}

void Car_CanPollRx(void)
{
    if (car_can == NULL) {
        return;
    }
    FDCAN_RxHeaderTypeDef rx_hdr;
    uint8_t rx_data[8];
    uint8_t budget = 16U;

    while (budget-- > 0U && HAL_FDCAN_GetRxFifoFillLevel(car_can, FDCAN_RX_FIFO0) > 0U) {
        if (HAL_FDCAN_GetRxMessage(car_can, FDCAN_RX_FIFO0, &rx_hdr, rx_data) != HAL_OK) {
            break;
        }
        if (rx_hdr.IdType != FDCAN_EXTENDED_ID) {
            continue;
        }
        uint8_t addr = (uint8_t)((rx_hdr.Identifier >> 8U) & 0xFFU);
        uint8_t pkt  = (uint8_t)(rx_hdr.Identifier & 0xFFU);
        uint8_t len  = (uint8_t)((rx_hdr.DataLength >> 16U) & 0x0FU);
        if (len > 8U) { len = 8U; }
        if (addr >= 1U && addr <= 4U && len == 7U &&
            rx_data[0] == 0x36U && rx_data[6] == 0x6BU) {
            uint32_t mag = ((uint32_t)rx_data[2] << 24U) | ((uint32_t)rx_data[3] << 16U) |
                           ((uint32_t)rx_data[4] << 8U) | rx_data[5];
            uint8_t idx = (uint8_t)(addr - 1U);
            wheel_pos[idx] = (rx_data[1] != 0U) ? -(int32_t)mag : (int32_t)mag;
            wheel_pos_valid[idx] = 1U;
            cl_rx_batch_mask |= (uint8_t)(1U << idx);
        } else if (ext_rx_cb != NULL) {
            ext_rx_cb(addr, pkt, rx_data, len);
        }
    }
}

HAL_StatusTypeDef Car_PlanTranslation(float angle_deg, float distance_mm,
                                     float speed_mm_s, float wheel_diameter_mm,
                                     CarWheelTarget targets[4])
{
    if (targets == NULL || !isfinite(angle_deg) || !isfinite(distance_mm) ||
        !isfinite(speed_mm_s) || !isfinite(wheel_diameter_mm) ||
        distance_mm < 0.0f || speed_mm_s <= 0.0f || wheel_diameter_mm <= 0.0f) {
        return HAL_ERROR;
    }

    float angle_rad = fmodf(angle_deg, 360.0f) * 0.01745329252f;
    float forward = cosf(angle_rad);
    float left = sinf(angle_rad) * g_params.strafe_scale;
    float circumference = 3.141592654f * wheel_diameter_mm;
    float turns = distance_mm / circumference;
    float base_rpm = (speed_mm_s / circumference) * 60.0f;
    if (!isfinite(circumference) || !isfinite(turns) || !isfinite(base_rpm) ||
        turns > FLT_MAX / 2.0f || base_rpm > FLT_MAX / 2.0f) {
        return HAL_ERROR;
    }

    float left_front = forward - left;
    float right_front = forward + left;
    if (fabsf(left_front) < 0.000001f) {
        left_front = 0.0f;
    }
    if (fabsf(right_front) < 0.000001f) {
        right_front = 0.0f;
    }
    const float factors[4] = {left_front, right_front, right_front, left_front}; /* LF, RF, LR, RR */
    for (uint8_t wheel = 0; wheel < 4U; ++wheel) {
        targets[wheel].revolutions = factors[wheel] * turns;
        targets[wheel].rpm = distance_mm == 0.0f ? 0.0f : factors[wheel] * base_rpm;
    }
    return HAL_OK;
}

static HAL_StatusTypeDef send_speed(uint8_t wheel, uint8_t direction,
                                   uint16_t rpm, uint8_t acceleration, uint8_t sync)
{
    uint8_t data[7] = {
        0xF6U, direction, (uint8_t)(rpm >> 8U), (uint8_t)rpm,
        acceleration, sync, 0x6BU
    };
    return Car_CanSendExt(((uint32_t)wheel + 1U) << 8U, data, 7U, 40U);
}

HAL_StatusTypeDef Car_Start(FDCAN_HandleTypeDef *can,
                            const uint8_t forward_dir[4])
{
    uint8_t wheel;
    HAL_StatusTypeDef status;

    if (can == NULL || forward_dir == NULL || car_can != NULL) {
        return HAL_ERROR;
    }
    for (wheel = 0; wheel < 4U; ++wheel) {
        if (forward_dir[wheel] > 1U) {
            return HAL_ERROR;
        }
    }
    status = HAL_FDCAN_Start(can);
    if (status != HAL_OK) {
        return status;
    }
    for (wheel = 0; wheel < 4U; ++wheel) {
        wheel_forward_dir[wheel] = forward_dir[wheel];
        last_wheel_v[wheel] = 0.0f;
    }
    car_can = can;
    ctrl_mode = CAR_MODE_IDLE;
    last_result = CAR_RESULT_OK;
    return HAL_OK;
}

void Car_ResetSlew(void)
{
    for (uint8_t i = 0; i < 4U; ++i) {
        last_wheel_v[i] = 0.0f;
    }
}

/* Stops ONLY chassis motors (IDs 1..4) without disturbing tower crane motors */
HAL_StatusTypeDef Car_Stop(uint8_t acceleration)
{
    HAL_StatusTypeDef result = HAL_OK;
    if (car_can == NULL) {
        return HAL_ERROR;
    }
    uint8_t sync = CAR_CAN_USE_SYNC ? 1U : 0U;
    for (uint8_t wheel = 0; wheel < 4U; ++wheel) {
        HAL_StatusTypeDef status = send_speed(wheel, wheel_forward_dir[wheel],
                                              0U, acceleration, sync);
        if (status != HAL_OK && result == HAL_OK) {
            result = status;
        }
        last_wheel_v[wheel] = 0.0f;
    }
    if (sync && result == HAL_OK) {
        result = Car_CanSyncTrigger();
    }
    return result;
}

HAL_StatusTypeDef Car_Move(CarMotion motion, uint16_t rpm, uint8_t acceleration)
{
    /* One marks a wheel that rolls toward the rear of the car (IDs 1..4 = LF, RF, LR, RR). */
    static const uint8_t reverse[4][4] = {
        {0, 0, 0, 0}, /* forward */
        {1, 1, 1, 1}, /* backward */
        {1, 0, 1, 0}, /* counterclockwise viewed from above */
        {0, 1, 0, 1}  /* clockwise viewed from above */
    };
    if (car_can == NULL || (unsigned int)motion >= 4U || rpm > 3000U) {
        return HAL_ERROR;
    }
    if (rpm == 0U) {
        return Car_Stop(acceleration);
    }
    uint8_t sync = CAR_CAN_USE_SYNC ? 1U : 0U;
    for (uint8_t wheel = 0; wheel < 4U; ++wheel) {
        uint8_t direction = wheel_forward_dir[wheel] ^ reverse[motion][wheel];
        HAL_StatusTypeDef status = send_speed(wheel, direction, rpm, acceleration, sync);
        if (status != HAL_OK) {
            (void)Car_Stop(acceleration);
            return status;
        }
    }
    if (sync) {
        return Car_CanSyncTrigger();
    }
    return HAL_OK;
}

/* Broadcast emergency stop to ALL motors on the CAN bus (chassis + tower crane) */
HAL_StatusTypeDef Car_Halt(void)
{
    uint8_t command[] = {0xFEU, 0x98U, 0x00U, 0x6BU};
    ctrl_mode = CAR_MODE_IDLE;
    Car_ResetSlew();
    if (car_can == NULL) {
        return HAL_ERROR;
    }
    return Car_CanSendExt(0U, command, (uint8_t)sizeof(command), 40U);
}

HAL_StatusTypeDef Car_Translate(float angle_deg, float distance_mm, float speed_mm_s)
{
    CarWheelTarget targets[4];
    uint8_t command[4U + 4U * 13U + 1U] = {0, 0xAA, 0, 0};
    uint32_t size = 4U;
    if (car_can == NULL ||
        Car_PlanTranslation(angle_deg, distance_mm, speed_mm_s,
                            CAR_WHEEL_DIAMETER_MM, targets) != HAL_OK) {
        return HAL_ERROR;
    }
    uint8_t acc = (uint8_t)clampf(g_params.chassis_acc, 0.0f, 255.0f);
    for (uint8_t wheel = 0; wheel < 4U; ++wheel) {
        double pulses = fabsf(targets[wheel].revolutions) *
                        (double)CAR_MOTOR_REVOLUTIONS_PER_WHEEL_REVOLUTION *
                        CAR_EMM_PULSES_PER_MOTOR_REVOLUTION;
        float rpm = fabsf(targets[wheel].rpm) * CAR_MOTOR_REVOLUTIONS_PER_WHEEL_REVOLUTION;
        if (pulses < 0.5) {
            continue;
        }
        if (pulses > (double)UINT32_MAX - 0.5 || rpm < 0.5f || rpm > 3000.0f) {
            return HAL_ERROR;
        }
        uint32_t steps = (uint32_t)(pulses + 0.5);
        uint16_t speed = (uint16_t)(rpm + 0.5f);
        command[size++] = wheel + 1U;
        command[size++] = 0xFDU;
        command[size++] = wheel_forward_dir[wheel] ^ (targets[wheel].revolutions < 0.0f);
        command[size++] = (uint8_t)(speed >> 8U);
        command[size++] = (uint8_t)speed;
        command[size++] = acc;
        command[size++] = (uint8_t)(steps >> 24U);
        command[size++] = (uint8_t)(steps >> 16U);
        command[size++] = (uint8_t)(steps >> 8U);
        command[size++] = (uint8_t)steps;
        command[size++] = 0x02U;
        command[size++] = 0x00U;
        command[size++] = 0x6BU;
    }
    if (size == 4U) {
        return HAL_OK;
    }
    command[size++] = 0x6BU;
    command[2] = (uint8_t)(size >> 8U);
    command[3] = (uint8_t)size;
    uint32_t offset = 2U;
    for (uint32_t packet = 0; offset < size; ++packet) {
        uint8_t frame[8] = {0xAAU};
        uint8_t length = 1U;
        while (offset < size && length < sizeof(frame)) {
            frame[length++] = command[offset++];
        }
        HAL_StatusTypeDef status = Car_CanSendExt(packet, frame, length, 40U);
        if (status != HAL_OK) {
            return status;
        }
    }
    return HAL_OK;
}

HAL_StatusTypeDef Car_SetVelocity(float vx_mm_s, float vy_mm_s, float wz_mm_s)
{
    if (car_can == NULL || !isfinite(vx_mm_s) || !isfinite(vy_mm_s) || !isfinite(wz_mm_s)) {
        return HAL_ERROR;
    }

    float vy_c = vy_mm_s * g_params.strafe_scale;
    float raw[4] = {
        vx_mm_s - vy_c - wz_mm_s, /* ID 1: LF */
        vx_mm_s + vy_c + wz_mm_s, /* ID 2: RF */
        vx_mm_s + vy_c - wz_mm_s, /* ID 3: LR */
        vx_mm_s - vy_c + wz_mm_s  /* ID 4: RR */
    };

    /* Proportional vector scaling preserves exact translation/rotation ratio */
    float max_abs = 0.0f;
    for (uint8_t i = 0; i < 4U; ++i) {
        float a = fabsf(raw[i]);
        if (a > max_abs) { max_abs = a; }
    }
    if (max_abs > g_params.chassis_max_v && max_abs > 1e-3f) {
        float scale = g_params.chassis_max_v / max_abs;
        for (uint8_t i = 0; i < 4U; ++i) {
            raw[i] *= scale;
        }
    }

    /* Symmetric slew-rate limiter (fixes F407 overshoot bug on small velocities) */
    float slew = g_params.chassis_slew;
    float circumference = 3.141592654f * CAR_WHEEL_DIAMETER_MM;
    float mm_s_to_rpm = (60.0f / circumference) * CAR_MOTOR_REVOLUTIONS_PER_WHEEL_REVOLUTION;
    uint8_t acc = (uint8_t)clampf(g_params.chassis_acc, 0.0f, 255.0f);
    uint8_t sync = CAR_CAN_USE_SYNC ? 1U : 0U;

    for (uint8_t i = 0; i < 4U; ++i) {
        float cmd_v;
        if (fabsf(raw[i]) < 0.5f && fabsf(last_wheel_v[i]) <= slew) {
            cmd_v = 0.0f;
        } else {
            float dv = clampf(raw[i] - last_wheel_v[i], -slew, slew);
            cmd_v = last_wheel_v[i] + dv;
        }
        last_wheel_v[i] = cmd_v;

        uint8_t dir = wheel_forward_dir[i] ^ (cmd_v < 0.0f ? 1U : 0U);
        float rpm_f = fabsf(cmd_v) * mm_s_to_rpm;
        if (rpm_f > 3000.0f) { rpm_f = 3000.0f; }
        uint16_t rpm = (uint16_t)(rpm_f + 0.5f);

        HAL_StatusTypeDef status = send_speed(i, dir, rpm, acc, sync);
        if (status != HAL_OK) {
            return status;
        }
    }
    if (sync) {
        return Car_CanSyncTrigger();
    }
    return HAL_OK;
}

float Car_ComputeYawWz(float target_deg, float dt_s, uint8_t reset_pid)
{
    if (reset_pid) {
        yaw_integral = 0.0f;
    }
    if (!IMU_IsHealthy()) {
        return 0.0f;
    }
    const ImuData *imu = IMU_GetData();
    float err = IMU_Wrap180(target_deg - imu->yaw_deg);

    if (fabsf(err) < g_params.imu_deadband) {
        err = 0.0f;
        yaw_integral *= 0.9f;
    } else if (dt_s > 0.0f && g_params.imu_ki > 0.0f) {
        yaw_integral += err * g_params.imu_ki * dt_s;
        yaw_integral = clampf(yaw_integral, -IMU_YAW_I_LIMIT_DEFAULT, IMU_YAW_I_LIMIT_DEFAULT);
    }

    /* Gyro-rate derivative feedback (-Kd * Gz): zero derivative kick, low noise */
    float wz = g_params.imu_kp * err + yaw_integral - g_params.imu_kd * imu->gz_deg_s;
    return clampf(wz, -g_params.imu_max_wz, g_params.imu_max_wz);
}

static void request_wheel_pair(uint8_t pair_idx)
{
    uint8_t q[2] = {0x36U, 0x6BU};
    uint8_t a = (pair_idx == 0U) ? 1U : 3U;
    uint8_t b = (pair_idx == 0U) ? 2U : 4U;
    (void)Car_CanSendExt(((uint32_t)a) << 8U, q, 2U, 15U);
    (void)Car_CanSendExt(((uint32_t)b) << 8U, q, 2U, 15U);
}

static float compute_encoder_dist_mm(void)
{
    /* Emm 0x36 reports 65536 counts/rev; dir=0 increases counts, dir=1 decreases counts */
    float mm_per_cnt = (3.141592654f * CAR_WHEEL_DIAMETER_MM) /
                       (65536.0f * CAR_MOTOR_REVOLUTIONS_PER_WHEEL_REVOLUTION);
    float d[4];
    for (uint8_t i = 0U; i < 4U; ++i) {
        int32_t dc = wheel_pos[i] - cl_start_pos[i];
        float sgn = (wheel_forward_dir[i] != 0U) ? -1.0f : 1.0f;
        d[i] = (float)dc * sgn * mm_per_cnt;
    }
    /* Mecanum FK for ID1=LF, ID2=RF, ID3=LR, ID4=RR */
    float dx = 0.25f * (d[0] + d[1] + d[2] + d[3]);
    float dy = 0.25f * (-d[0] + d[1] + d[2] - d[3]);
    float strafe = (g_params.strafe_scale > 0.1f) ? g_params.strafe_scale : 1.0f;
    dy /= strafe;
    return dx * cosf(cl_angle_rad) + dy * sinf(cl_angle_rad);
}

HAL_StatusTypeDef Car_StartTranslateClosedLoop(float angle_deg, float distance_mm,
                                               float speed_mm_s, float hold_yaw_deg)
{
    if (car_can == NULL || !IMU_IsHealthy() || distance_mm <= 0.0f || speed_mm_s <= 0.0f) {
        last_result = IMU_IsHealthy() ? CAR_RESULT_ERR_CAN : CAR_RESULT_ERR_IMU;
        return HAL_ERROR;
    }
    cl_angle_rad = fmodf(angle_deg, 360.0f) * 0.01745329252f;
    cl_dist_target_mm = distance_mm;
    cl_dist_done_mm = 0.0f;
    cl_speed_mm_s = speed_mm_s;
    cl_curr_v_mm_s = 0.0f;
    target_yaw_deg = IMU_Wrap180(hold_yaw_deg);
    yaw_integral = 0.0f;
    cl_settle_start = 0U;

    /* Snapshot starting 0x36 encoder positions across all 4 chassis wheels */
    cl_enc_active = 0U;
    cl_poll_phase = 0U;
    cl_rx_batch_mask = 0U;
    for (uint8_t i = 0U; i < 4U; ++i) { wheel_pos_valid[i] = 0U; }
    request_wheel_pair(0U);
    request_wheel_pair(1U);
    uint32_t t0 = HAL_GetTick();
    while ((HAL_GetTick() - t0) < 35U) {
        Car_CanPollRx();
        if (wheel_pos_valid[0] && wheel_pos_valid[1] &&
            wheel_pos_valid[2] && wheel_pos_valid[3]) {
            for (uint8_t i = 0U; i < 4U; ++i) { cl_start_pos[i] = wheel_pos[i]; }
            cl_enc_active = 1U;
            cl_rx_batch_mask = 0U;
            break;
        }
    }

    motion_start_tick = HAL_GetTick();
    motion_timeout_ms = (uint32_t)(distance_mm / speed_mm_s * 1800.0f) + 3000U;
    last_ctrl_tick = motion_start_tick - CAR_CTRL_PERIOD_MS;
    ctrl_mode = CAR_MODE_TRANSLATE_CL;
    last_result = CAR_RESULT_RUNNING;
    return HAL_OK;
}

HAL_StatusTypeDef Car_StartTurnToYaw(float target_deg)
{
    if (car_can == NULL || !IMU_IsHealthy()) {
        last_result = IMU_IsHealthy() ? CAR_RESULT_ERR_CAN : CAR_RESULT_ERR_IMU;
        return HAL_ERROR;
    }
    target_yaw_deg = IMU_Wrap180(target_deg);
    yaw_integral = 0.0f;
    cl_settle_start = 0U;
    motion_start_tick = HAL_GetTick();
    motion_timeout_ms = 6000U;
    last_ctrl_tick = motion_start_tick - CAR_CTRL_PERIOD_MS;
    ctrl_mode = CAR_MODE_TURN_YAW;
    last_result = CAR_RESULT_RUNNING;
    return HAL_OK;
}

HAL_StatusTypeDef Car_SetManualVelocity(float vx_mm_s, float vy_mm_s, float wz_mm_s,
                                        uint8_t lock_heading)
{
    if (car_can == NULL) {
        return HAL_ERROR;
    }
    if (ctrl_mode != CAR_MODE_MANUAL_VEL && lock_heading && IMU_IsHealthy()) {
        target_yaw_deg = IMU_GetData()->yaw_deg;
        yaw_integral = 0.0f;
    }
    man_vx = vx_mm_s;
    man_vy = vy_mm_s;
    man_wz = wz_mm_s;
    man_lock_heading = lock_heading;
    man_last_cmd_ms = HAL_GetTick();
    if (ctrl_mode != CAR_MODE_MANUAL_VEL) {
        last_ctrl_tick = man_last_cmd_ms - CAR_CTRL_PERIOD_MS;
    }
    ctrl_mode = CAR_MODE_MANUAL_VEL;
    last_result = CAR_RESULT_RUNNING;
    return HAL_OK;
}

void Car_SetExternalControl(uint8_t enable)
{
    if (enable) {
        ctrl_mode = CAR_MODE_EXTERNAL;
        last_result = CAR_RESULT_RUNNING;
    } else if (ctrl_mode == CAR_MODE_EXTERNAL) {
        ctrl_mode = CAR_MODE_IDLE;
        (void)Car_Stop((uint8_t)clampf(g_params.chassis_acc, 0.0f, 255.0f));
    }
}

void Car_AbortMotion(void)
{
    ctrl_mode = CAR_MODE_IDLE;
    (void)Car_Stop((uint8_t)clampf(g_params.chassis_acc, 0.0f, 255.0f));
}

void Car_MotionPoll(void)
{
    if (ctrl_mode == CAR_MODE_IDLE || ctrl_mode == CAR_MODE_EXTERNAL) {
        return;
    }

    uint32_t now = HAL_GetTick();
    if ((now - last_ctrl_tick) < CAR_CTRL_PERIOD_MS) {
        return;
    }
    float dt_s = (float)(now - last_ctrl_tick) * 0.001f;
    if (dt_s > 0.2f) { dt_s = (float)CAR_CTRL_PERIOD_MS * 0.001f; }
    last_ctrl_tick = now;

    if (ctrl_mode == CAR_MODE_MANUAL_VEL) {
        if ((now - man_last_cmd_ms) > CAR_VELOCITY_DEADMAN_MS) {
            ctrl_mode = CAR_MODE_IDLE;
            last_result = CAR_RESULT_OK;
            (void)Car_Stop((uint8_t)clampf(g_params.chassis_acc, 0.0f, 255.0f));
            return;
        }
        float wz = man_wz;
        if (man_lock_heading && fabsf(man_wz) < 0.5f && IMU_IsHealthy()) {
            wz = Car_ComputeYawWz(target_yaw_deg, dt_s, 0U);
        } else if (IMU_IsHealthy()) {
            target_yaw_deg = IMU_GetData()->yaw_deg;
        }
        if (Car_SetVelocity(man_vx, man_vy, wz) != HAL_OK) {
            ctrl_mode = CAR_MODE_IDLE;
            last_result = CAR_RESULT_ERR_CAN;
        }
        return;
    }

    if (!IMU_IsHealthy()) {
        ctrl_mode = CAR_MODE_IDLE;
        last_result = CAR_RESULT_ERR_IMU;
        (void)Car_Stop((uint8_t)clampf(g_params.chassis_acc, 0.0f, 255.0f));
        return;
    }

    if ((now - motion_start_tick) > motion_timeout_ms) {
        ctrl_mode = CAR_MODE_IDLE;
        last_result = CAR_RESULT_ERR_TIMEOUT;
        (void)Car_Stop((uint8_t)clampf(g_params.chassis_acc, 0.0f, 255.0f));
        return;
    }

    if (ctrl_mode == CAR_MODE_TURN_YAW) {
        float err = IMU_Wrap180(target_yaw_deg - IMU_GetData()->yaw_deg);
        if (fabsf(err) <= g_params.imu_tol_deg) {
            if (cl_settle_start == 0U) {
                cl_settle_start = now;
            }
            (void)Car_SetVelocity(0.0f, 0.0f, 0.0f);
            if ((now - cl_settle_start) >= (uint32_t)g_params.imu_settle_ms) {
                ctrl_mode = CAR_MODE_IDLE;
                last_result = CAR_RESULT_OK;
                (void)Car_Stop((uint8_t)clampf(g_params.chassis_acc, 0.0f, 255.0f));
            }
            return;
        }
        cl_settle_start = 0U;
        float wz = Car_ComputeYawWz(target_yaw_deg, dt_s, 0U);
        /* Stiction floor when outside tolerance */
        if (fabsf(wz) < 12.0f) {
            wz = (err > 0.0f) ? 12.0f : -12.0f;
        }
        if (Car_SetVelocity(0.0f, 0.0f, wz) != HAL_OK) {
            ctrl_mode = CAR_MODE_IDLE;
            last_result = CAR_RESULT_ERR_CAN;
        }
        return;
    }

    if (ctrl_mode == CAR_MODE_TRANSLATE_CL) {
        float remaining = cl_dist_target_mm - cl_dist_done_mm;
        float err_yaw = IMU_Wrap180(target_yaw_deg - IMU_GetData()->yaw_deg);

        if (remaining <= 1.0f) {
            if (fabsf(err_yaw) <= g_params.imu_tol_deg) {
                if (cl_settle_start == 0U) { cl_settle_start = now; }
                (void)Car_SetVelocity(0.0f, 0.0f, 0.0f);
                if ((now - cl_settle_start) >= 120U) {
                    ctrl_mode = CAR_MODE_IDLE;
                    last_result = CAR_RESULT_OK;
                    (void)Car_Stop((uint8_t)clampf(g_params.chassis_acc, 0.0f, 255.0f));
                }
            } else {
                cl_settle_start = 0U;
                float wz = Car_ComputeYawWz(target_yaw_deg, dt_s, 0U);
                (void)Car_SetVelocity(0.0f, 0.0f, wz);
            }
            return;
        }

        /* Trapezoidal velocity profile (accel 180 mm/s^2, decel 140 mm/s^2) */
        float v_brake = sqrtf(2.0f * 140.0f * remaining);
        float v_target = cl_speed_mm_s;
        if (v_brake < v_target) { v_target = v_brake; }
        if (v_target < 12.0f)   { v_target = 12.0f; }

        float dv = clampf(v_target - cl_curr_v_mm_s, -180.0f * dt_s, 180.0f * dt_s);
        cl_curr_v_mm_s += dv;
        if (cl_curr_v_mm_s > remaining / dt_s) {
            cl_curr_v_mm_s = remaining / dt_s;
        }

        /* Field-centric heading compensation: keep motion along world-frame angle */
        float yaw_err_rad = -err_yaw * 0.01745329252f;
        float eff_angle = cl_angle_rad - yaw_err_rad;
        float vx = cl_curr_v_mm_s * cosf(eff_angle);
        float vy = cl_curr_v_mm_s * sinf(eff_angle);
        float wz = Car_ComputeYawWz(target_yaw_deg, dt_s, 0U);

        if (Car_SetVelocity(vx, vy, wz) != HAL_OK) {
            ctrl_mode = CAR_MODE_IDLE;
            last_result = CAR_RESULT_ERR_CAN;
            return;
        }
        cl_dist_done_mm += cl_curr_v_mm_s * dt_s;
        if (cl_enc_active) {
            /* Refresh 2 wheels/tick (2*CAR_CTRL_PERIOD_MS full update) with half-tick latency compensation */
            if (cl_rx_batch_mask == 0x0FU) {
                float enc_mm = compute_encoder_dist_mm() + (0.0005f * (float)CAR_CTRL_PERIOD_MS) * cl_curr_v_mm_s;
                cl_dist_done_mm = 0.4f * cl_dist_done_mm + 0.6f * enc_mm;
                cl_rx_batch_mask = 0U;
            }
            request_wheel_pair(cl_poll_phase);
            cl_poll_phase ^= 1U;
        }
    }
}

CarControlMode Car_GetControlMode(void)
{
    return ctrl_mode;
}

CarMotionResult Car_GetLastResult(void)
{
    return last_result;
}

float Car_GetTargetYaw(void)
{
    return target_yaw_deg;
}
