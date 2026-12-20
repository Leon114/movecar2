#include "car_serial.h"
#include "car_config.h"
#include "movecar.h"
#ifndef CAR_SERIAL_PROBE
#include "car_params.h"
#include "crane.h"
#include "imu_h30.h"
#include "mission.h"
#include "vision.h"
#endif
#include <stdio.h>
#include <string.h>

#if CAR_SERIAL_PORT == 2
#define CAR_UART USART2
#define CAR_UART_IRQn USART2_IRQn
#elif CAR_SERIAL_PORT == 8
#define CAR_UART UART8
#define CAR_UART_IRQn UART8_IRQn
#elif CAR_SERIAL_PORT == 1
#define CAR_UART USART1
#define CAR_UART_IRQn USART1_IRQn
#else
#error Unsupported CAR_SERIAL_PORT
#endif

#define CAR_RX_RING_SIZE 256U
static volatile uint8_t rx_ring[CAR_RX_RING_SIZE];
static volatile uint16_t rx_head, rx_tail;
static volatile uint8_t rx_err_flag;

static char line[96];
static uint8_t used, discard, armed, busy, stop_fault;
static uint32_t started, hold_ms;

#ifndef CAR_SERIAL_PROBE
static uint8_t telem_en;
static uint32_t telem_period_ms = 100U;
static uint32_t telem_last_ms;
#endif

#ifdef CAR_SERIAL_PROBE
__attribute__((used, section(".result")))
volatile uint32_t car_serial_probe[3];
#endif

static void reply(const char *message)
{
    while (*message) {
        uint32_t start = HAL_GetTick();
        while ((CAR_UART->ISR & USART_ISR_TXE_TXFNF) == 0U) {
            if (HAL_GetTick() - start >= 10U) {
                return;
            }
        }
        CAR_UART->TDR = (uint8_t)*message++;
    }
}

#ifndef CAR_SERIAL_PROBE
/* Compact integer-scaled float formatter (works with newlib-nano without _printf_float) */
static char *fmt_f2(char *dst, float v)
{
    int32_t scaled = (v >= 0.0f) ? (int32_t)(v * 100.0f + 0.5f)
                                 : (int32_t)(v * 100.0f - 0.5f);
    if (scaled < 0) {
        *dst++ = '-';
        scaled = -scaled;
    }
    int32_t whole = scaled / 100;
    int32_t frac = scaled % 100;
    int n = sprintf(dst, "%ld.%02ld", (long)whole, (long)frac);
    return dst + (n > 0 ? n : 0);
}

static int parse_float(const char *s, float *out)
{
    if (s == NULL || *s == '\0' || out == NULL) {
        return -1;
    }
    int sign = 1;
    if (*s == '-') { sign = -1; ++s; }
    else if (*s == '+') { ++s; }
    if (*s == '\0') { return -1; }

    float val = 0.0f;
    uint8_t has_digit = 0U;
    while (*s >= '0' && *s <= '9') {
        val = val * 10.0f + (float)(*s++ - '0');
        has_digit = 1U;
    }
    if (*s == '.') {
        ++s;
        float scale = 0.1f;
        while (*s >= '0' && *s <= '9') {
            val += (float)(*s++ - '0') * scale;
            scale *= 0.1f;
            has_digit = 1U;
        }
    }
    if (!has_digit || *s != '\0') {
        return -1;
    }
    *out = val * (float)sign;
    return 0;
}

static int parse_int(const char *s, int32_t *out)
{
    if (s == NULL || *s == '\0' || out == NULL) {
        return -1;
    }
    int32_t sign = 1;
    if (*s == '-') { sign = -1; ++s; }
    else if (*s == '+') { ++s; }
    if (*s < '0' || *s > '9') { return -1; }
    int32_t val = 0;
    while (*s >= '0' && *s <= '9') {
        val = val * 10 + (*s++ - '0');
    }
    if (*s != '\0') { return -1; }
    *out = val * sign;
    return 0;
}
#endif

HAL_StatusTypeDef CarSerial_Init(void)
{
#if CAR_SERIAL_PORT == 2
    GPIO_InitTypeDef pins = {
        .Pin = GPIO_PIN_5 | GPIO_PIN_6,
        .Mode = GPIO_MODE_AF_PP,
        .Pull = GPIO_PULLUP,
        .Speed = GPIO_SPEED_FREQ_LOW,
        .Alternate = GPIO_AF7_USART2
    };
    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_USART2_CLK_ENABLE();
    __HAL_RCC_USART2_CONFIG(RCC_USART2CLKSOURCE_D2PCLK1);
    HAL_GPIO_Init(GPIOD, &pins);
    uint32_t clock = HAL_RCC_GetPCLK1Freq();
#elif CAR_SERIAL_PORT == 8
    GPIO_InitTypeDef pins = {
        .Pin = GPIO_PIN_0 | GPIO_PIN_1,
        .Mode = GPIO_MODE_AF_PP,
        .Pull = GPIO_PULLUP,
        .Speed = GPIO_SPEED_FREQ_LOW,
        .Alternate = GPIO_AF8_UART8
    };
    __HAL_RCC_GPIOE_CLK_ENABLE();
    __HAL_RCC_UART8_CLK_ENABLE();
    __HAL_RCC_USART234578_CONFIG(RCC_USART234578CLKSOURCE_D2PCLK1);
    HAL_GPIO_Init(GPIOE, &pins);
    uint32_t clock = HAL_RCC_GetPCLK1Freq();
#else
    GPIO_InitTypeDef pins = {
        .Pin = GPIO_PIN_9 | GPIO_PIN_10,
        .Mode = GPIO_MODE_AF_PP,
        .Pull = GPIO_PULLUP,
        .Speed = GPIO_SPEED_FREQ_LOW,
        .Alternate = GPIO_AF7_USART1
    };
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_USART1_CLK_ENABLE();
    __HAL_RCC_USART16_CONFIG(RCC_USART16CLKSOURCE_D2PCLK2);
    HAL_GPIO_Init(GPIOA, &pins);
    uint32_t clock = HAL_RCC_GetPCLK2Freq();
#endif
    CAR_UART->CR1 = 0;
    CAR_UART->CR2 = 0;
    CAR_UART->CR3 = 0;
    CAR_UART->PRESC = 0;
    CAR_UART->BRR = (clock + 57600U) / 115200U;
    rx_head = 0U;
    rx_tail = 0U;
    rx_err_flag = 0U;
#ifndef CAR_SERIAL_PROBE
    CAR_UART->CR1 = USART_CR1_FIFOEN | USART_CR1_RXNEIE_RXFNEIE | USART_CR1_TE | USART_CR1_RE | USART_CR1_UE;
    HAL_NVIC_SetPriority(CAR_UART_IRQn, 2U, 0U);
    HAL_NVIC_EnableIRQ(CAR_UART_IRQn);
#else
    CAR_UART->CR1 = USART_CR1_FIFOEN | USART_CR1_TE | USART_CR1_RE | USART_CR1_UE;
#endif
    return HAL_OK;
}

void CarSerial_IrqHandler(void)
{
    uint32_t flags = CAR_UART->ISR;
    if (flags & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE | USART_ISR_PE)) {
        CAR_UART->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_PECF;
        rx_err_flag = 1U;
    }
    while ((CAR_UART->ISR & USART_ISR_RXNE_RXFNE) != 0U) {
        uint8_t byte = (uint8_t)CAR_UART->RDR;
        uint16_t next = (uint16_t)((rx_head + 1U) & (CAR_RX_RING_SIZE - 1U));
        if (next != rx_tail) {
            rx_ring[rx_head] = byte;
            rx_head = next;
        } else {
            rx_err_flag = 1U;
        }
    }
}

void CarSerial_ReportReady(void)
{
#ifdef CAR_SERIAL_PROBE
    ++car_serial_probe[0];
#endif
    reply("BOOT DISARMED\n");
}

static uint8_t is_any_busy(void)
{
    if (busy) { return 1U; }
#ifndef CAR_SERIAL_PROBE
    if (Car_GetControlMode() != CAR_MODE_IDLE &&
        Car_GetControlMode() != CAR_MODE_MANUAL_VEL) {
        return 1U;
    }
    if (Vision_GetAlignMode() != VIS_ALIGN_IDLE) {
        return 1U;
    }
#endif
    return 0U;
}

static void halt(void)
{
    armed = 0;
#ifndef CAR_SERIAL_PROBE
    Vision_AlignAbort();
    (void)Crane_StopAll();
#endif
    HAL_StatusTypeDef status = Car_Halt();
    if (status == HAL_OK) {
        stop_fault = 0;
        started = HAL_GetTick();
        hold_ms = 300U;
        busy = 1;
        reply("OK STOP_SENT DISARMED\n");
    } else {
        stop_fault = 1;
        reply("ERR STOP_CAN CUT_POWER\n");
    }
}

static uint32_t number(const char *value)
{
    uint32_t result = 0;
    if (value == NULL || *value == '\0') {
        return 0;
    }
    while (*value) {
        if (*value < '0' || *value > '9' || result > 5000U) {
            return 0;
        }
        result = result * 10U + (uint32_t)(*value++ - '0');
    }
    return result;
}

static int direction(const char *keys)
{
    static const char *const names[] = {"W", "WA", "A", "SA", "S", "SD", "D", "WD"};
    if (keys != NULL) {
        for (int index = 0; index < 8; ++index) {
            if (strcmp(keys, names[index]) == 0) {
                return index * 45;
            }
        }
    }
    return -1;
}

#ifndef CAR_SERIAL_PROBE
static void send_telemetry(void)
{
    const ImuData *im = IMU_GetData();
    const VisionData *vs = Vision_GetData();
    const CraneStatus *cr = Crane_GetStatus();

    char buf[240];
    char s_yaw[16], s_gz[16], s_cy[16], s_cr[16], s_cz[16];
    *fmt_f2(s_yaw, im->yaw_deg) = '\0';
    *fmt_f2(s_gz,  im->gz_deg_s) = '\0';
    *fmt_f2(s_cy,  cr->yaw_deg) = '\0';
    *fmt_f2(s_cr,  cr->r_mm) = '\0';
    *fmt_f2(s_cz,  cr->z_mm) = '\0';

    const char *st = stop_fault ? "FAULT" :
                     (is_any_busy() ? "BUSY" : (armed ? "ARMED" : "DISARMED"));
    (void)snprintf(buf, sizeof(buf),
                   "TEL ms=%lu st=%s yaw=%s gz=%s imu=%u vis=%u vm=%u vx=%u vy=%u vdy=%d vc=%u al=%u:%u:%u cr=%u cy=%s cr_r=%s cz=%s cl=%u ce=%u\n",
                   (unsigned long)HAL_GetTick(), st,
                   s_yaw, s_gz, (unsigned)IMU_IsHealthy(),
                   (unsigned)Vision_IsFresh(), (unsigned)vs->mode,
                   (unsigned)vs->x, (unsigned)vs->y, (int)vs->tilt_dy, (unsigned)vs->color,
                   (unsigned)Vision_GetAlignMode(), (unsigned)Vision_GetAlignStage(),
                   (unsigned)Vision_GetAlignStatus(),
                   (unsigned)cr->state, s_cy, s_cr, s_cz, (unsigned)cr->claw_us, (unsigned)cr->enc_mask);
    reply(buf);
}

static void handle_extended_command(char *verb)
{
    /* -------- Telemetry -------- */
    if (strcmp(verb, "TELEM") == 0) {
        char *sub = strtok(NULL, " ");
        if (sub == NULL) {
            send_telemetry();
        } else if (strcmp(sub, "ON") == 0) {
            int32_t ms = 100;
            char *arg = strtok(NULL, " ");
            if (arg != NULL && parse_int(arg, &ms) == 0 && ms >= 50 && ms <= 2000) {
                telem_period_ms = (uint32_t)ms;
            }
            telem_en = 1U;
            telem_last_ms = HAL_GetTick();
            reply("OK TELEM_ON\n");
        } else if (strcmp(sub, "OFF") == 0) {
            telem_en = 0U;
            reply("OK TELEM_OFF\n");
        } else {
            reply("ERR ARGS\n");
        }
        return;
    }

    /* -------- IMU commands -------- */
    if (strcmp(verb, "IMU") == 0) {
        char *sub = strtok(NULL, " ");
        if (sub == NULL || strcmp(sub, "INFO") == 0) {
            const ImuData *im = IMU_GetData();
            char buf[128], sy[16], sp[16], sr[16], sg[16];
            *fmt_f2(sy, im->yaw_deg) = '\0';
            *fmt_f2(sp, im->pitch_deg) = '\0';
            *fmt_f2(sr, im->roll_deg) = '\0';
            *fmt_f2(sg, im->gz_deg_s) = '\0';
            (void)snprintf(buf, sizeof(buf), "OK IMU ok=%u yaw=%s pitch=%s roll=%s gz=%s rx=%lu err=%lu\n",
                           (unsigned)IMU_IsHealthy(), sy, sp, sr, sg,
                           (unsigned long)im->rx_count, (unsigned long)im->err_count);
            reply(buf);
        } else if (strcmp(sub, "ZERO") == 0) {
            IMU_ZeroYaw();
            reply("OK IMU_ZEROED\n");
        } else if (strcmp(sub, "ANCHOR") == 0) {
            float deg = 0.0f;
            if (parse_float(strtok(NULL, " "), &deg) == 0) {
                IMU_AnchorYaw(deg);
                reply("OK IMU_ANCHORED\n");
            } else {
                reply("ERR ARGS\n");
            }
        } else if (strcmp(sub, "CALIB") == 0) {
            reply(IMU_SendStaticGyroCalib() == HAL_OK ? "OK IMU_CALIB_SENT\n" : "ERR IMU_I2C_READONLY\n");
        } else {
            reply("ERR ARGS\n");
        }
        return;
    }

    /* -------- IMU Closed-Loop Turn -------- */
    if (strcmp(verb, "TURN") == 0) {
        float deg = 0.0f;
        if (parse_float(strtok(NULL, " "), &deg) != 0) {
            reply("ERR ARGS\n");
            return;
        }
        if (!armed) { reply("ERR DISARMED\n"); return; }
        if (is_any_busy()) { reply("ERR BUSY\n"); return; }
        if (Car_StartTurnToYaw(deg) != HAL_OK) {
            reply(IMU_IsHealthy() ? "ERR TURN_CAN\n" : "ERR IMU_OFFLINE\n");
            return;
        }
        reply("OK TURN_STARTED\n");
        return;
    }

    /* -------- IMU Heading-Locked Closed-Loop Translation -------- */
    if (strcmp(verb, "MOVEC") == 0) {
        int angle = direction(strtok(NULL, " "));
        uint32_t speed = number(strtok(NULL, " "));
        uint32_t distance = number(strtok(NULL, " "));
        if (angle < 0 || speed < 20U || speed > 300U || distance < 10U || distance > 3000U) {
            reply("ERR MOVE_ARGS\n");
            return;
        }
        if (!armed) { reply("ERR DISARMED\n"); return; }
        if (is_any_busy()) { reply("ERR BUSY\n"); return; }
        float hold_yaw = IMU_GetData()->yaw_deg;
        if (Car_StartTranslateClosedLoop((float)angle, (float)distance, (float)speed, hold_yaw) != HAL_OK) {
            reply(IMU_IsHealthy() ? "ERR MOVE_CAN\n" : "ERR IMU_OFFLINE\n");
            return;
        }
        reply("OK MOVEC_STARTED\n");
        return;
    }

    /* -------- Direct Velocity Jog (500 ms deadman) -------- */
    if (strcmp(verb, "VEL") == 0) {
        float vx = 0.0f, vy = 0.0f, wz = 0.0f;
        int32_t lock = 1;
        if (parse_float(strtok(NULL, " "), &vx) != 0 ||
            parse_float(strtok(NULL, " "), &vy) != 0 ||
            parse_float(strtok(NULL, " "), &wz) != 0) {
            reply("ERR ARGS\n");
            return;
        }
        char *lk = strtok(NULL, " ");
        if (lk != NULL) { (void)parse_int(lk, &lock); }
        if (!armed) { reply("ERR DISARMED\n"); return; }
        if (Car_SetManualVelocity(vx, vy, wz, lock ? 1U : 0U) != HAL_OK) {
            reply("ERR VEL_CAN\n");
            return;
        }
        reply("OK VEL\n");
        return;
    }

    /* -------- Tower Crane & Fixed 3-Tray Control -------- */
    if (strcmp(verb, "CRANE") == 0) {
        char *sub = strtok(NULL, " ");
        if (sub == NULL) { reply("ERR ARGS\n"); return; }
        if (strcmp(sub, "STOP") == 0) {
            reply(Crane_StopAll() == HAL_OK ? "OK CRANE_STOP\n" : "ERR CRANE_CAN\n");
            return;
        }
        if (strcmp(sub, "UNSTALL") == 0 || strcmp(sub, "CLEARSTALL") == 0) {
            reply(Crane_ClearStallAll() == HAL_OK ? "OK CRANE_UNSTALLED\n" : "ERR CRANE_CAN\n");
            return;
        }
        if (strcmp(sub, "ZERO") == 0) {
            reply(Crane_SetCurrentAsZero() == HAL_OK ? "OK CRANE_ZEROED\n" : "ERR CRANE_CAN\n");
            return;
        }
        if (strcmp(sub, "ZEROY") == 0) {
            reply(Crane_ZeroYawOnly() == HAL_OK ? "OK CRANE_YAW_ZEROED\n" : "ERR CRANE_CAN\n");
            return;
        }
        if (strcmp(sub, "CLAW") == 0) {
            int32_t us = 0;
            if (parse_int(strtok(NULL, " "), &us) != 0 || us < 500 || us > 2500) {
                reply("ERR ARGS\n");
                return;
            }
            Crane_SetClawUs((uint16_t)us);
            reply("OK CLAW\n");
            return;
        }
        if (!armed) { reply("ERR DISARMED\n"); return; }
        if (strcmp(sub, "HOME") == 0) {
            reply(Crane_HomeAll() == HAL_OK ? "OK CRANE_HOMING\n" : "ERR CRANE_CAN\n");
        } else if (strcmp(sub, "GOTO") == 0 || strcmp(sub, "DIRECT") == 0) {
            float y = 0.0f, r = 0.0f, z = 0.0f;
            if (parse_float(strtok(NULL, " "), &y) != 0 ||
                parse_float(strtok(NULL, " "), &r) != 0 ||
                parse_float(strtok(NULL, " "), &z) != 0) {
                reply("ERR ARGS\n");
                return;
            }
            HAL_StatusTypeDef st = (sub[0] == 'G') ? Crane_MoveSafe(y, r, z) : Crane_MoveDirect(y, r, z);
            reply(st == HAL_OK ? "OK CRANE_MOVING\n" : "ERR CRANE_CMD\n");
        } else if (strcmp(sub, "REL") == 0) {
            char *ax_tok = strtok(NULL, " ");
            float delta = 0.0f;
            if (ax_tok == NULL || parse_float(strtok(NULL, " "), &delta) != 0 || ax_tok[1] != '\0') {
                reply("ERR ARGS\n");
                return;
            }
            CraneAxis ax;
            if (ax_tok[0] == 'Y' || ax_tok[0] == 'y')      { ax = CRANE_AXIS_YAW; }
            else if (ax_tok[0] == 'R' || ax_tok[0] == 'r') { ax = CRANE_AXIS_R; }
            else if (ax_tok[0] == 'Z' || ax_tok[0] == 'z') { ax = CRANE_AXIS_Z; }
            else { reply("ERR ARGS\n"); return; }
            reply(Crane_MoveAxisRelative(ax, delta) == HAL_OK ? "OK CRANE_REL\n" : "ERR CRANE_CMD\n");
        } else if (strcmp(sub, "TRAY") == 0) {
            int32_t slot = 0, low = 1;
            if (parse_int(strtok(NULL, " "), &slot) != 0 || slot < 1 || slot > 3) {
                reply("ERR ARGS\n"); return;
            }
            char *l = strtok(NULL, " ");
            if (l != NULL) { (void)parse_int(l, &low); }
            reply(Crane_GotoTray((uint8_t)(slot - 1), low ? 1U : 0U) == HAL_OK ? "OK CRANE_TRAY\n" : "ERR CRANE\n");
        } else if (strcmp(sub, "RING") == 0) {
            int32_t ring = 0, stk = 0, low = 1;
            if (parse_int(strtok(NULL, " "), &ring) != 0 || ring < 1 || ring > 3) {
                reply("ERR ARGS\n"); return;
            }
            char *a2 = strtok(NULL, " ");
            char *a3 = strtok(NULL, " ");
            if (a2 != NULL) { (void)parse_int(a2, &stk); }
            if (a3 != NULL) { (void)parse_int(a3, &low); }
            reply(Crane_GotoRing((uint8_t)ring, stk ? 1U : 0U, low ? 1U : 0U) == HAL_OK ? "OK CRANE_RING\n" : "ERR CRANE\n");
        } else if (strcmp(sub, "INSPECT") == 0) {
            int32_t stg = 0;
            if (parse_int(strtok(NULL, " "), &stg) != 0 || stg < 0 || stg > 3) {
                reply("ERR ARGS\n"); return;
            }
            reply(Crane_GotoInspect((CraneInspectStage)stg) == HAL_OK ? "OK CRANE_INSPECT\n" : "ERR CRANE\n");
        } else if (strcmp(sub, "PICK") == 0) {
            int32_t ring = 0, tray = 0, stk = 0;
            if (parse_int(strtok(NULL, " "), &ring) != 0 || parse_int(strtok(NULL, " "), &tray) != 0 ||
                ring < 1 || ring > 3 || tray < 1 || tray > 3) {
                reply("ERR ARGS\n"); return;
            }
            char *a3 = strtok(NULL, " ");
            if (a3 != NULL) { (void)parse_int(a3, &stk); }
            reply(Crane_PickRingToTray((uint8_t)ring, (uint8_t)(tray - 1), stk ? 1U : 0U) == HAL_OK ? "OK CRANE_PICK\n" : "ERR CRANE\n");
        } else if (strcmp(sub, "PLACE") == 0) {
            int32_t tray = 0, ring = 0, stk = 0;
            if (parse_int(strtok(NULL, " "), &tray) != 0 || parse_int(strtok(NULL, " "), &ring) != 0 ||
                ring < 1 || ring > 3 || tray < 1 || tray > 3) {
                reply("ERR ARGS\n"); return;
            }
            char *a3 = strtok(NULL, " ");
            if (a3 != NULL) { (void)parse_int(a3, &stk); }
            reply(Crane_PlaceTrayToRing((uint8_t)(tray - 1), (uint8_t)ring, stk ? 1U : 0U) == HAL_OK ? "OK CRANE_PLACE\n" : "ERR CRANE\n");
        } else if (strcmp(sub, "PICKT") == 0) {
            int32_t tray = 0;
            if (parse_int(strtok(NULL, " "), &tray) != 0 || tray < 1 || tray > 3) {
                reply("ERR ARGS\n"); return;
            }
            reply(Crane_PickTurntableToTray((uint8_t)(tray - 1)) == HAL_OK ? "OK CRANE_PICKT\n" : "ERR CRANE\n");
        } else {
            reply("ERR ARGS\n");
        }
        return;
    }

    /* -------- Vision Protocol & Closed-Loop Alignment -------- */
    if (strcmp(verb, "VIS") == 0) {
        char *sub = strtok(NULL, " ");
        if (sub == NULL) { reply("ERR ARGS\n"); return; }
        if (strcmp(sub, "STOP") == 0) {
            Vision_AlignAbort();
            reply("OK VIS_STOP\n");
        } else if (strcmp(sub, "MODE") == 0) {
            int32_t u = 0, c = 0;
            if (parse_int(strtok(NULL, " "), &u) != 0 || u < 0 || u > 255) {
                reply("ERR ARGS\n"); return;
            }
            char *cs = strtok(NULL, " ");
            if (cs != NULL) { (void)parse_int(cs, &c); }
            reply(Vision_SendMode((uint8_t)u, (uint8_t)c) == HAL_OK ? "OK VIS_MODE\n" : "ERR VIS_TX\n");
        } else if (strcmp(sub, "SIM") == 0) {
            int32_t m = 0, x = 0, y = 0, dy = 0, c = 0;
            if (parse_int(strtok(NULL, " "), &m) != 0 ||
                parse_int(strtok(NULL, " "), &x) != 0 ||
                parse_int(strtok(NULL, " "), &y) != 0 ||
                parse_int(strtok(NULL, " "), &dy) != 0) {
                reply("ERR ARGS\n"); return;
            }
            char *cs = strtok(NULL, " ");
            if (cs != NULL) { (void)parse_int(cs, &c); }
            Vision_InjectSimulatedFrame((uint8_t)m, (uint16_t)x, (uint16_t)y, (int16_t)dy, (uint8_t)c);
            reply("OK VIS_SIM\n");
        } else if (strcmp(sub, "ALIGN") == 0) {
            if (!armed) { reply("ERR DISARMED\n"); return; }
            char *kind = strtok(NULL, " ");
            if (kind == NULL) { reply("ERR ARGS\n"); return; }
            VisionAlignMode am = VIS_ALIGN_IDLE;
            if (strcmp(kind, "RING") == 0)       { am = VIS_ALIGN_RING_DUAL; }
            else if (strcmp(kind, "STACK") == 0) { am = VIS_ALIGN_STACK; }
            else if (strcmp(kind, "MAT") == 0)   { am = VIS_ALIGN_MATERIAL; }
            else if (strcmp(kind, "TURN") == 0)  { am = VIS_ALIGN_TURNTABLE; }
            else { reply("ERR ARGS\n"); return; }

            int32_t col = 0;
            float anchor = 0.0f;
            uint8_t has_anchor = 0U;
            char *a1 = strtok(NULL, " ");
            char *a2 = strtok(NULL, " ");
            if (a1 != NULL) { (void)parse_int(a1, &col); }
            if (a2 != NULL && parse_float(a2, &anchor) == 0) { has_anchor = 1U; }
            (void)Vision_AlignStart(am, (uint8_t)col, has_anchor, anchor);
            reply("OK VIS_ALIGN_STARTED\n");
        } else {
            reply("ERR ARGS\n");
        }
        return;
    }

    /* -------- Live Parameter Tuning -------- */
    if (strcmp(verb, "PARAM") == 0) {
        char *sub = strtok(NULL, " ");
        if (sub == NULL) { reply("ERR ARGS\n"); return; }
        if (strcmp(sub, "LIST") == 0) {
            char buf[64], sv[16];
            for (uint32_t i = 0; i < CarParams_Count(); ++i) {
                const CarParamEntry *e = CarParams_At(i);
                *fmt_f2(sv, *(e->ptr)) = '\0';
                (void)snprintf(buf, sizeof(buf), "P %s=%s\n", e->name, sv);
                reply(buf);
            }
            reply("OK PARAM_END\n");
        } else if (strcmp(sub, "GET") == 0) {
            const CarParamEntry *e = CarParams_Find(strtok(NULL, " "));
            if (e == NULL) { reply("ERR PARAM_NAME\n"); return; }
            char buf[64], sv[16];
            *fmt_f2(sv, *(e->ptr)) = '\0';
            (void)snprintf(buf, sizeof(buf), "OK %s=%s\n", e->name, sv);
            reply(buf);
        } else if (strcmp(sub, "SET") == 0) {
            char *name = strtok(NULL, " ");
            float val = 0.0f;
            if (name == NULL || parse_float(strtok(NULL, " "), &val) != 0) {
                reply("ERR ARGS\n"); return;
            }
            int rc = CarParams_Set(name, val);
            if (rc == 0)       { reply("OK PARAM_SET\n"); }
            else if (rc == -2) { reply("ERR PARAM_RANGE\n"); }
            else               { reply("ERR PARAM_NAME\n"); }
        } else if (strcmp(sub, "RESET") == 0) {
            CarParams_ResetDefaults();
            reply("OK PARAM_RESET\n");
        } else {
            reply("ERR ARGS\n");
        }
        return;
    }

    /* -------- CUMT Task Code & Beeper -------- */
    if (strcmp(verb, "TASK") == 0) {
        char *sub = strtok(NULL, " ");
        if (sub != NULL && strcmp(sub, "SET") == 0) {
            reply(Mission_ParseTaskString(strtok(NULL, " ")) == 0 ? "OK TASK_SET\n" : "ERR TASK_FMT\n");
        } else {
            const CumtTaskCode *t = Mission_GetTask();
            char buf[64];
            (void)snprintf(buf, sizeof(buf), "OK TASK v=%u %u%u%u+%u%u%u+%u%u%u+%u%u%u\n",
                           (unsigned)t->valid,
                           t->batch1_color[0], t->batch1_color[1], t->batch1_color[2],
                           t->batch1_ring[0],  t->batch1_ring[1],  t->batch1_ring[2],
                           t->batch2_color[0], t->batch2_color[1], t->batch2_color[2],
                           t->batch2_rough_ring[0], t->batch2_rough_ring[1], t->batch2_rough_ring[2]);
            reply(buf);
        }
        return;
    }

    if (strcmp(verb, "BEEP") == 0) {
        int32_t ms = 100;
        char *a = strtok(NULL, " ");
        if (a != NULL) { (void)parse_int(a, &ms); }
        if (ms < 10) { ms = 10; }
        if (ms > 1000) { ms = 1000; }
        Mission_Beep((uint16_t)ms);
        reply("OK BEEP\n");
        return;
    }

    reply("ERR SYNTAX\n");
}
#endif

static void command(void)
{
    if (strcmp(line, "PING") == 0) {
        reply(stop_fault ? "OK CAR STOP_FAULT\n" :
              is_any_busy() ? "OK CAR BUSY\n" : (armed ? "OK CAR ARMED\n" : "OK CAR DISARMED\n"));
        return;
    }
    if (strcmp(line, "STOP") == 0) {
        halt();
        return;
    }
    if (strcmp(line, "ARM") == 0) {
        if (stop_fault) {
            reply("ERR STOP_CAN CUT_POWER\n");
        } else if (is_any_busy()) {
            reply("ERR BUSY\n");
        } else {
            armed = 1;
            reply("OK ARMED\n");
        }
        return;
    }
    char *verb = strtok(line, " ");
    if (verb == NULL) {
        reply("ERR SYNTAX\n");
        return;
    }
    if (strcmp(verb, "MOVE") == 0) {
        int angle = direction(strtok(NULL, " "));
        uint32_t speed = number(strtok(NULL, " "));
        uint32_t distance = number(strtok(NULL, " "));
        if (angle < 0 || speed < 20U || speed > 100U ||
            distance < 10U || distance > 500U || strtok(NULL, " ") != NULL) {
            reply("ERR MOVE_ARGS\n");
            return;
        }
        if (is_any_busy() || !armed) {
            reply(is_any_busy() ? "ERR BUSY\n" : "ERR DISARMED\n");
            return;
        }
        if (Car_Translate((float)angle, (float)distance, (float)speed) != HAL_OK) {
            reply("ERR MOVE_CAN\n");
            halt();
            return;
        }
        started = HAL_GetTick();
        hold_ms = 1300U * distance / speed + 1000U;
        busy = 1;
        reply("OK MOVE_SENT\n");
        return;
    }
#ifndef CAR_SERIAL_PROBE
    handle_extended_command(verb);
#else
    reply("ERR SYNTAX\n");
#endif
}

void CarSerial_Poll(void)
{
    uint32_t now = HAL_GetTick();
    if (busy && now - started >= hold_ms) {
        busy = 0;
    }
#ifndef CAR_SERIAL_PROBE
    if (telem_en && (now - telem_last_ms) >= telem_period_ms) {
        telem_last_ms = now;
        send_telemetry();
    }
#endif
#ifndef CAR_SERIAL_PROBE
    if (rx_err_flag) {
        rx_err_flag = 0U;
        discard = 1U;
        used = 0U;
    }
    while (rx_tail != rx_head) {
        uint8_t byte = rx_ring[rx_tail];
        rx_tail = (uint16_t)((rx_tail + 1U) & (CAR_RX_RING_SIZE - 1U));
#else
    uint32_t flags = CAR_UART->ISR;
    if (flags & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE | USART_ISR_PE)) {
        ++car_serial_probe[2];
        CAR_UART->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_PECF;
        discard = 1;
        used = 0;
    }
    while ((CAR_UART->ISR & USART_ISR_RXNE_RXFNE) != 0U) {
        uint8_t byte = (uint8_t)CAR_UART->RDR;
        ++car_serial_probe[1];
#endif
        if (byte == '!') {
            used = 0;
            discard = 0;
            halt();
        } else if (byte == '\n') {
            if (discard) {
                reply("ERR LINE\n");
            } else if (used != 0U) {
                line[used] = '\0';
                command();
            }
            used = 0;
            discard = 0;
        } else if (byte != '\r' && !discard) {
            if (used >= sizeof(line) - 1U || byte < ' ' || byte > '~') {
                discard = 1;
            } else {
                line[used++] = (char)byte;
            }
        }
    }
}
