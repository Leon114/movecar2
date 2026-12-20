#ifndef CAR_CONFIG_H
#define CAR_CONFIG_H

/* ============================================================================
 * 1. Chassis Mechanics & CAN Bus (FDCAN1: PD1=TX, PD0=RX via U7 ISO1042)
 *    Physical motor layout (verified by IMU polarity tests):
 *      ID 1 = LF (Left-Front),  ID 2 = RF (Right-Front),
 *      ID 3 = LR (Left-Rear),   ID 4 = RR (Right-Rear)
 * ============================================================================ */
#define CAR_FORWARD_DIRECTIONS {0U, 1U, 0U, 1U}

/* PLL2Q = 80 MHz, bit time = 1 + 13 + 2 = 16 TQ:
 *   500U -> 10 kbit/s
 *   100U -> 50 kbit/s
 *    10U -> 500 kbit/s  (current tested & persisted 1-7 motor setting)
 *     5U -> 1 Mbit/s    (maximum bus bandwidth) */
#define CAR_CAN_NOMINAL_PRESCALER 10U

/* 1 = use Emm multi-motor sync (sync=1 + 0x00 0xFF 0x66 0x6B) for simultaneous
 * 4-wheel velocity updates; 0 = immediate per-motor update. */
#define CAR_CAN_USE_SYNC 1U

/* Control loop period (ms). At 10 kbit/s, 5 frames take ~55 ms -> 50 ms (20 Hz);
 * at 50 kbit/s, 5 frames take ~12 ms -> 25 ms (40 Hz) leaves crane headroom;
 * at >= 83 kbit/s, 20 ms (50 Hz) is ideal. */
#if CAR_CAN_NOMINAL_PRESCALER >= 250U
#define CAR_CTRL_PERIOD_MS 50U
#elif CAR_CAN_NOMINAL_PRESCALER >= 100U
#define CAR_CTRL_PERIOD_MS 25U
#else
#define CAR_CTRL_PERIOD_MS 20U
#endif

#define CAR_WHEEL_DIAMETER_MM 80.0f
#define CAR_MOTOR_REVOLUTIONS_PER_WHEEL_REVOLUTION 1.0f
#define CAR_EMM_PULSES_PER_MOTOR_REVOLUTION 3200U
#define CAR_STRAFE_SCALE_DEFAULT 0.996f      /* Lateral slip compensation (calibrated: 0.996->100.2cm @ 1m) */
#define CAR_CHASSIS_ACC_DEFAULT 60U          /* Emm speed-mode acceleration (0..255; softer reduces slip) */
#define CAR_CHASSIS_MAX_WHEEL_MM_S 400.0f    /* Maximum single-wheel tangential speed */
#define CAR_CHASSIS_SLEW_MM_S_STEP 45.0f     /* Symmetric slew limit per control tick */
#define CAR_VELOCITY_DEADMAN_MS 500U         /* Manual VEL command timeout */

/* ============================================================================
 * 2. Debug / PC Control Serial Port
 *    8 = UART8  (PE1=TX, PE0=RX, wireless DAP COM3)
 *    1 = USART1 (PA9=TX, PA10=RX, "串口1" 2x2 header, jump caps removed)
 *    2 = USART2 (PD5=TX, PD6=RX, U22)
 * ============================================================================ */
#ifndef CAR_SERIAL_PORT
#define CAR_SERIAL_PORT 8
#endif

/* ============================================================================
 * 3. WHEELTEC H30 IMU (Core Board U3: Pin1=5V, Pin2=GND, Pin3=PB9, Pin4=PB8, Pin5=PB7)
 *    IMU_H30_MODE_I2C  (1): Standard H30 (2x7P H2) -> I2C1 (PB8=SCL, PB9=SDA, AF4, 400kHz)
 *                           + PB7=INT (EXTI7 rising edge). Read-only, zero framing overhead.
 *    IMU_H30_MODE_UART (2): Standard H30 or H30 Mini -> UART4 (PB8=RX, PB9=TX, AF8, 460800 bps)
 *                           Binary 0x59 0x53 TLV protocol with Fletcher-16 checksum.
 * ============================================================================ */
#define IMU_H30_MODE_I2C  1
#define IMU_H30_MODE_UART 2
#ifndef IMU_H30_MODE
#define IMU_H30_MODE IMU_H30_MODE_I2C
#endif
#define IMU_H30_UART_BAUD 460800U
#define IMU_H30_I2C_ADDR_8BIT 0x6AU          /* 7-bit 0x35 << 1 */
#define IMU_H30_TIMEOUT_MS 150U
#define IMU_YAW_SIGN_DEFAULT 1.0f            /* +1.0f if CCW is positive yaw; -1.0f if inverted */

/* IMU Yaw Closed-Loop PID defaults (output: tangential wheel speed wz in mm/s) */
#define IMU_YAW_KP_DEFAULT 6.5f              /* mm/s per deg */
#define IMU_YAW_KI_DEFAULT 0.25f             /* mm/s per (deg*s) */
#define IMU_YAW_KD_DEFAULT 0.65f             /* mm/s per (deg/s) using H30 gyro Gz directly! */
#define IMU_YAW_MAX_WZ_DEFAULT 160.0f        /* mm/s cap for yaw correction */
#define IMU_YAW_I_LIMIT_DEFAULT 30.0f        /* mm/s integral clamp */
#define IMU_YAW_DEADBAND_DEG_DEFAULT 0.10f   /* deg deadband */
#define IMU_YAW_TOL_DEG_DEFAULT 0.8f         /* deg arrival threshold for TURN */
#define IMU_YAW_SETTLE_MS_DEFAULT 180U       /* ms stable inside tol */

/* ============================================================================
 * 4. Tower Crane (Same X42S Emm CAN Steppers on FDCAN1 + Claw PWM on U23/PF9)
 *    - Yaw axis (ID 5): rotates crane between ground/turntable and 3 FIXED trays
 *    - R axis   (ID 6): radial arm extension (0 mm = retracted home; positive = extend)
 *    - Z axis   (ID 7): vertical lift (0 mm = top home; positive = downward stroke)
 *    - Claw     (U23):  PF9 = ZP25S 115200 single-wire UART (#000P<us>T<ms>!), 500..2500 us
 * ============================================================================ */
#define CRANE_YAW_CAN_ID 5U
#define CRANE_R_CAN_ID   6U
#define CRANE_Z_CAN_ID   7U
#define CRANE_HAS_R_AXIS 1U                  /* Set 0 if using fixed-radius arm (Yaw + Z only) */

/* Mechanical transmission & direction (R11 real-hardware calibrated) */
#define CRANE_YAW_GEAR_RATIO_DEFAULT 3.0f    /* Calibrated 3:1 (180 deg = 539.80 deg motor) */
#define CRANE_YAW_DIR_POS_DEFAULT 1U         /* 0 or 1: direction for positive yaw_deg */
#define CRANE_Z_MM_PER_REV_DEFAULT 40.5f     /* Ruler-calibrated 2-point fit: 40.5 mm/rev (err < 0.2 mm) */
#define CRANE_Z_DIR_POS_DEFAULT 0U           /* 0 or 1: direction for positive z_mm (downward) */
#define CRANE_R_MM_PER_REV_DEFAULT 94.25f    /* Calibrated M1.5 20T pinion = 94.25 mm/rev */
#define CRANE_R_DIR_POS_DEFAULT 1U           /* 0 or 1: direction for positive r_mm (extend) */

/* Soft safety limits (R11 tray-rest zero: Yaw=0 deg left-front diag, R=0 front 2nd valley/2.5T, Z=0 tray rims) */
#define CRANE_YAW_MIN_DEG -280.0f            /* Measured physical limit -285.0 deg */
#define CRANE_YAW_MAX_DEG  115.0f            /* Measured harness limit +120.3 deg (5 deg safety margin) */
#define CRANE_Z_MIN_MM     -64.0f            /* Soft top limit (4 mm below -68 mm near-stop; never hits top!) */
#define CRANE_Z_MAX_MM      95.0f            /* Work-side bottom travel limit (R extended past chassis) */
#define CRANE_R_MIN_MM       0.0f
#define CRANE_R_MAX_MM     142.0f            /* Measured mechanical limit 0.0 ~ 142.0 mm */

/* R-zoned anti-chassis-collision Z guard:
 * At R=60 mm / Yaw=-240 deg, claw base contacts chassis top plate at Z=+40.0 mm.
 * Restrict Z <= +38.0 mm whenever R is inside chassis projection (or non-work-side deck). */
#define CRANE_R_CHASSIS_CLEAR_MM      68.0f  /* R >= 68 mm on work side clears chassis edge (Ring 2=71.6 mm) */
#define CRANE_R_DECK_CLEAR_MM        110.0f  /* R threshold outside work-side Yaw arc */
#define CRANE_WORK_YAW_MIN_DEG      -215.0f  /* Work-side Yaw window where R>=68 mm clears chassis */
#define CRANE_WORK_YAW_MAX_DEG      -105.0f
#define CRANE_Z_OVER_CHASSIS_MAX_MM   38.0f  /* 2 mm safety margin above +40.0 mm chassis top contact */

/* Default crane motion speeds (motor RPM) and acceleration */
#define CRANE_YAW_RPM_DEFAULT 120U
#define CRANE_Z_RPM_DEFAULT   300U
#define CRANE_R_RPM_DEFAULT   240U
#define CRANE_ACC_DEFAULT     120U
#define CRANE_MOVE_TIMEOUT_MS 6000U
#define CRANE_HOME_TIMEOUT_MS 10000U

/* Safe transit & pick/place heights (mm relative to Z=0 tray-rest zero; negative=UP, positive=DOWN)
 * Calibrated Z_min = -64.0 mm (4 mm margin off -68 mm near-stop), Z_safe = -60.0 mm (8 mm off near-stop, +5 mm over tray pieces!).
 * Default = sphere-frustum junction grip (55 mm waist: 2x tighter accuracy 0.59mm & faster 3.8 rad/s yaw!). */
#define CRANE_Z_SAFE_MM_DEFAULT      -60.0f  /* Safe transit top (8 mm below -68 mm near-stop, +9.5 mm tray rim clr) */
#define CRANE_Z_TRAY_MM_DEFAULT      -35.6f  /* Sphere-frustum 55mm junction at tray (35mm center = -15.6mm) */
#define CRANE_Z_GROUND_MM_DEFAULT     52.2f  /* Sphere-frustum 55mm junction at ground (35mm center = +72.2mm) */
#define CRANE_Z_STACK_OFFSET_DEFAULT  70.0f  /* CUMT material height = 70 mm (stack = 52.2 - 70 = -17.8 mm) */
#define CRANE_Z_TURNTABLE_MM_DEFAULT -37.8f  /* Sphere-frustum 55mm junction at turntable (35mm center = -17.8mm) */

/* Fixed 3-Tray Cylindrical Poses on Chassis (Slot 0, 1, 2 = Trays 1, 2, 3)
 * Note: Trays are FIXED on the chassis; crane Yaw rotates to each tray. */
#define CRANE_TRAY0_YAW_DEFAULT   51.2f      /* Tray 1 (rear-left) */
#define CRANE_TRAY1_YAW_DEFAULT   19.3f      /* Tray 2 (mid-left) */
#define CRANE_TRAY2_YAW_DEFAULT  -13.9f      /* Tray 3 (front-left, CCW-calibrated vs T1/T2) */
#define CRANE_TRAY_R_DEFAULT       0.0f      /* Real-hardware calibrated at 2.5T R-zero (closed-claw concentric) */
#define CRANE_YAW_BACKLASH_DEG_DEFAULT 0.0f  /* Empirical CW/CCW approach backlash trim */
#define CRANE_YAW_OFFSET_DEG_DEFAULT   0.0f  /* Startup Yaw zero bias compensation (Scheme 2 visual auto-cal) */

/* Ground 3-Ring Cylindrical Poses (strictly inside Yaw [-280, +115] deg, R [0, 142] mm) */
#define CRANE_RING1_YAW_DEFAULT -124.2f      /* Ring 1 */
#define CRANE_RING1_R_DEFAULT    104.0f
#define CRANE_RING2_YAW_DEFAULT -159.7f      /* Ring 2 (center) */
#define CRANE_RING2_R_DEFAULT     71.6f
#define CRANE_RING3_YAW_DEFAULT -188.4f      /* Ring 3 */
#define CRANE_RING3_R_DEFAULT    128.1f

/* Vision Inspection Arm Poses (camera mounted behind claw, claw wide open) */
#define CRANE_INSPECT_YAW_DEFAULT       -159.7f
#define CRANE_INSPECT_COARSE_R_DEFAULT    71.6f
#define CRANE_INSPECT_COARSE_Z_DEFAULT   -60.0f  /* High FOV for coarse capture */
#define CRANE_INSPECT_FINE_R_DEFAULT      71.6f
#define CRANE_INSPECT_FINE_Z_DEFAULT     -20.0f  /* Lower height for fine px/mm precision */
#define CRANE_INSPECT_STACK_Z_DEFAULT    -60.0f  /* High enough for stacked 70 mm pucks */
#define CRANE_INSPECT_TURN_R_DEFAULT     110.0f
#define CRANE_INSPECT_TURN_Z_DEFAULT     -60.0f

/* Gripper Claw Servo PWM pulse widths (us, ZP25S on U23 / PF9; reassembled 1479..2100 us) */
#define CRANE_CLAW_MIN_US               1479U    /* Measured fully closed (~1 mm tip gap) */
#define CRANE_CLAW_MAX_US               2100U    /* Measured fully open (180 deg) */
#define CRANE_CLAW_CLOSE_US_DEFAULT     1480U    /* Firmly clamped on sphere-frustum junction */
#define CRANE_CLAW_OPEN_TRAY_US_DEFAULT 1690U    /* Compact tray release (~34% open) */
#define CRANE_CLAW_OPEN_GND_US_DEFAULT  1800U    /* Ground ring release (~52% open) */
#define CRANE_CLAW_OPEN_TURN_US_DEFAULT 1940U    /* Turntable pickup / IBVS (~74% open) */
#define CRANE_CLAW_OPEN_WIDE_US_DEFAULT 2080U    /* Wide vision inspection (~97% open, 20 us margin) */
#define CRANE_CLAW_SETTLE_MS_DEFAULT     260U

/* ============================================================================
 * 5. Vision Interface & Closed-Loop Alignment
 *    Default: USART1 (PA9=TX, PA10=RX, 115200 8N1) -> Jetson Nano /dev/ttyTHS1
 *    (Alt: 3=USART3 on U9 PB10/PB11, 2=USART2 on U22 PD5/PD6, 8=UART8 PE0/PE1)
 *    Image space: 320 x 240 (MaixCAM + Jetson NV21 pipeline)
 *    CUMT Color Codes: 1 = Red, 2 = Blue, 3 = Green
 * ============================================================================ */
#ifndef VISION_UART_PORT
#define VISION_UART_PORT 1
#endif
#if CAR_SERIAL_PORT == VISION_UART_PORT
#error CAR_SERIAL_PORT and VISION_UART_PORT cannot use the same UART peripheral
#endif
#define VISION_UART_BAUD 115200U

/* 1 = incoming 0x66 0x02 packets use XAUT IDs (1=R,2=G,3=B) and are remapped
 *     internally to CUMT IDs (1=R,2=B,3=G);
 * 0 = incoming packets already use CUMT IDs (1=R,2=B,3=G). */
#define VISION_INPUT_SWAP_BG_DEFAULT 1U

#define VISION_FRAME_TIMEOUT_MS 350U         /* Stop chassis immediately if vision stalls */
#define VISION_ALIGN_TIMEOUT_MS 12000U       /* Max alignment duration before timeout */

/* Pixel-to-body-velocity PID defaults (320x240 image: +u=right, +v=down) */
#define VIS_KP_X_DEFAULT        0.95f        /* mm/s per px (image dy -> chassis forward vx) */
#define VIS_KI_X_DEFAULT        0.08f
#define VIS_KD_X_DEFAULT        0.06f
#define VIS_KP_Y_DEFAULT        1.05f        /* mm/s per px (image dx -> chassis left vy) */
#define VIS_KI_Y_DEFAULT        0.08f
#define VIS_KD_Y_DEFAULT        0.06f
#define VIS_KP_YAW_DEFAULT      1.80f        /* mm/s per px tilt (left_y - right_y -> wz) */
#define VIS_MAX_V_DEFAULT      90.0f         /* mm/s max translation during alignment */
#define VIS_MAX_WZ_DEFAULT     55.0f         /* mm/s max rotation during alignment */
#define VIS_MIN_V_DEFAULT       8.0f         /* mm/s stiction floor when outside deadband */
#define VIS_AXIS_SIGN_X_DEFAULT 1.0f         /* +1 or -1: sign mapping (target_v - vis_y) -> vx */
#define VIS_AXIS_SIGN_Y_DEFAULT 1.0f         /* +1 or -1: sign mapping (target_u - vis_x) -> vy */
#define VIS_AXIS_SIGN_Z_DEFAULT 1.0f         /* +1 or -1: sign mapping (target_dy - vis_dy) -> wz */

/* Calibrated target pixel setpoints (320x240 coordinate system) */
#define VIS_RING_COARSE_U_DEFAULT 160.0f
#define VIS_RING_COARSE_V_DEFAULT 120.0f
#define VIS_RING_FINE_U_DEFAULT   160.0f
#define VIS_RING_FINE_V_DEFAULT   120.0f
#define VIS_RING_TILT_DEFAULT       0.0f
#define VIS_STACK_U_DEFAULT       160.0f
#define VIS_STACK_V_DEFAULT       120.0f
#define VIS_MAT_U_DEFAULT         160.0f
#define VIS_MAT_V_DEFAULT         120.0f
#define VIS_TURN_U_DEFAULT        160.0f
#define VIS_TURN_V_DEFAULT        120.0f
/* Printed camera mount physical offset relative to claw center (top-down view, mm):
 * +vis_cam_off_r = camera shifted RIGHT of arm axis (real bracket measured +3..4 mm -> default 3.5 mm);
 * +vis_cam_off_f = camera shifted FORWARD along +R arm axis. */
#define VIS_CAM_OFF_RIGHT_MM_DEFAULT 3.5f
#define VIS_CAM_OFF_FWD_MM_DEFAULT   5.0f    /* Closed-claw pixel calibration: claw center at v=125.5 px (+5 mm) */

#define VIS_COARSE_TOL_PX_DEFAULT   8.0f
#define VIS_COARSE_TILT_PX_DEFAULT  6.0f
#define VIS_FINE_TOL_PX_DEFAULT     2.0f
#define VIS_FINE_TILT_PX_DEFAULT    2.0f
#define VIS_SETTLE_FRAMES_DEFAULT   6U       /* Consecutive valid frames inside tolerance */

/* ============================================================================
 * 6. Onboard Aux IO (from SCH_核心板_2026-11-25.pdf)
 *    - One-button start switch: CN2 -> PA0 (active low/high configurable)
 *    - User keys: PA1, PA2, PA3, PF11 (active low, 10k pull-up)
 *    - Buzzer: PE5 (via Q1 NMOS, active high)
 * ============================================================================ */
#define START_KEY_ACTIVE_LOW 1U

#endif
