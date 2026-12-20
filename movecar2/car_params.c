#include "car_params.h"
#include "car_config.h"
#include <string.h>

CarParams g_params;

static const CarParamEntry param_table[] = {
    {"strafe_scale",   &g_params.strafe_scale,    0.5f,    2.0f},
    {"chassis_acc",    &g_params.chassis_acc,     0.0f,  255.0f},
    {"chassis_max_v",  &g_params.chassis_max_v,  30.0f,  800.0f},
    {"chassis_slew",   &g_params.chassis_slew,    5.0f,  400.0f},

    {"imu_yaw_sign",   &g_params.imu_yaw_sign,   -1.0f,    1.0f},
    {"imu_kp",         &g_params.imu_kp,          0.0f,   40.0f},
    {"imu_ki",         &g_params.imu_ki,          0.0f,   10.0f},
    {"imu_kd",         &g_params.imu_kd,          0.0f,   10.0f},
    {"imu_max_wz",     &g_params.imu_max_wz,     10.0f,  400.0f},
    {"imu_deadband",   &g_params.imu_deadband,    0.0f,    5.0f},
    {"imu_tol_deg",    &g_params.imu_tol_deg,     0.1f,   10.0f},
    {"imu_settle_ms",  &g_params.imu_settle_ms,  20.0f, 2000.0f},

    {"vis_swap_bg",    &g_params.vis_swap_bg,     0.0f,    1.0f},
    {"vis_kp_x",       &g_params.vis_kp_x,        0.0f,   10.0f},
    {"vis_ki_x",       &g_params.vis_ki_x,        0.0f,    5.0f},
    {"vis_kd_x",       &g_params.vis_kd_x,        0.0f,    5.0f},
    {"vis_kp_y",       &g_params.vis_kp_y,        0.0f,   10.0f},
    {"vis_ki_y",       &g_params.vis_ki_y,        0.0f,    5.0f},
    {"vis_kd_y",       &g_params.vis_kd_y,        0.0f,    5.0f},
    {"vis_kp_yaw",     &g_params.vis_kp_yaw,      0.0f,   20.0f},
    {"vis_max_v",      &g_params.vis_max_v,      10.0f,  300.0f},
    {"vis_max_wz",     &g_params.vis_max_wz,     10.0f,  200.0f},
    {"vis_min_v",      &g_params.vis_min_v,       0.0f,   40.0f},
    {"vis_sign_x",     &g_params.vis_sign_x,     -1.0f,    1.0f},
    {"vis_sign_y",     &g_params.vis_sign_y,     -1.0f,    1.0f},
    {"vis_sign_z",     &g_params.vis_sign_z,     -1.0f,    1.0f},
    {"vis_ring_c_u",   &g_params.vis_ring_c_u,    0.0f,  640.0f},
    {"vis_ring_c_v",   &g_params.vis_ring_c_v,    0.0f,  480.0f},
    {"vis_ring_f_u",   &g_params.vis_ring_f_u,    0.0f,  640.0f},
    {"vis_ring_f_v",   &g_params.vis_ring_f_v,    0.0f,  480.0f},
    {"vis_ring_tilt",  &g_params.vis_ring_tilt, -80.0f,   80.0f},
    {"vis_stack_u",    &g_params.vis_stack_u,     0.0f,  640.0f},
    {"vis_stack_v",    &g_params.vis_stack_v,     0.0f,  480.0f},
    {"vis_mat_u",      &g_params.vis_mat_u,       0.0f,  640.0f},
    {"vis_mat_v",      &g_params.vis_mat_v,       0.0f,  480.0f},
    {"vis_turn_u",     &g_params.vis_turn_u,      0.0f,  640.0f},
    {"vis_turn_v",     &g_params.vis_turn_v,      0.0f,  480.0f},
    {"vis_cam_off_r",  &g_params.vis_cam_off_r, -25.0f,   25.0f},
    {"vis_cam_off_f",  &g_params.vis_cam_off_f, -25.0f,   25.0f},
    {"vis_coarse_tol", &g_params.vis_coarse_tol,  1.0f,   40.0f},
    {"vis_fine_tol",   &g_params.vis_fine_tol,    0.5f,   20.0f},

    {"crane_yaw_ratio",&g_params.crane_yaw_ratio, 0.1f,   50.0f},
    {"crane_z_mm_rev", &g_params.crane_z_mm_rev,  1.0f,  200.0f},
    {"crane_r_mm_rev", &g_params.crane_r_mm_rev,  1.0f,  300.0f},
    {"crane_yaw_rpm",  &g_params.crane_yaw_rpm,  10.0f, 1500.0f},
    {"crane_z_rpm",    &g_params.crane_z_rpm,    10.0f, 2000.0f},
    {"crane_r_rpm",    &g_params.crane_r_rpm,    10.0f, 1500.0f},
    {"crane_acc",      &g_params.crane_acc,       0.0f,  255.0f},
    {"crane_backlash", &g_params.crane_backlash,-15.0f,   15.0f},
    {"crane_yaw_off",  &g_params.crane_yaw_off, -15.0f,   15.0f},

    {"crane_z_safe",   &g_params.crane_z_safe,   CRANE_Z_MIN_MM,  CRANE_Z_MAX_MM},
    {"crane_z_tray",   &g_params.crane_z_tray,   CRANE_Z_MIN_MM,  CRANE_Z_MAX_MM},
    {"crane_z_ground", &g_params.crane_z_ground, CRANE_Z_MIN_MM,  CRANE_Z_MAX_MM},
    {"crane_z_stack",  &g_params.crane_z_stack_off, 0.0f, 120.0f},
    {"crane_z_turn",   &g_params.crane_z_turn,   CRANE_Z_MIN_MM,  CRANE_Z_MAX_MM},
    {"tray1_yaw",      &g_params.tray_yaw[0],  CRANE_YAW_MIN_DEG, CRANE_YAW_MAX_DEG},
    {"tray2_yaw",      &g_params.tray_yaw[1],  CRANE_YAW_MIN_DEG, CRANE_YAW_MAX_DEG},
    {"tray3_yaw",      &g_params.tray_yaw[2],  CRANE_YAW_MIN_DEG, CRANE_YAW_MAX_DEG},
    {"tray_r",         &g_params.tray_r,       CRANE_R_MIN_MM,    CRANE_R_MAX_MM},

    {"ring1_yaw",      &g_params.ring_yaw[0],  CRANE_YAW_MIN_DEG, CRANE_YAW_MAX_DEG},
    {"ring1_r",        &g_params.ring_r[0],    CRANE_R_MIN_MM,    CRANE_R_MAX_MM},
    {"ring2_yaw",      &g_params.ring_yaw[1],  CRANE_YAW_MIN_DEG, CRANE_YAW_MAX_DEG},
    {"ring2_r",        &g_params.ring_r[1],    CRANE_R_MIN_MM,    CRANE_R_MAX_MM},
    {"ring3_yaw",      &g_params.ring_yaw[2],  CRANE_YAW_MIN_DEG, CRANE_YAW_MAX_DEG},
    {"ring3_r",        &g_params.ring_r[2],    CRANE_R_MIN_MM,    CRANE_R_MAX_MM},

    {"insp_yaw",       &g_params.insp_yaw,     CRANE_YAW_MIN_DEG, CRANE_YAW_MAX_DEG},
    {"insp_c_r",       &g_params.insp_c_r,     CRANE_R_MIN_MM,    CRANE_R_MAX_MM},
    {"insp_c_z",       &g_params.insp_c_z,     CRANE_Z_MIN_MM,    CRANE_Z_MAX_MM},
    {"insp_f_r",       &g_params.insp_f_r,     CRANE_R_MIN_MM,    CRANE_R_MAX_MM},
    {"insp_f_z",       &g_params.insp_f_z,     CRANE_Z_MIN_MM,    CRANE_Z_MAX_MM},
    {"insp_s_z",       &g_params.insp_s_z,     CRANE_Z_MIN_MM,    CRANE_Z_MAX_MM},
    {"insp_t_r",       &g_params.insp_t_r,     CRANE_R_MIN_MM,    CRANE_R_MAX_MM},
    {"insp_t_z",       &g_params.insp_t_z,     CRANE_Z_MIN_MM,    CRANE_Z_MAX_MM},

    {"claw_close",     &g_params.claw_close,    1400.0f, 2300.0f},
    {"claw_open_tray", &g_params.claw_open_tray,1400.0f, 2300.0f},
    {"claw_open_gnd",  &g_params.claw_open_gnd, 1400.0f, 2300.0f},
    {"claw_open_turn", &g_params.claw_open_turn,1400.0f, 2300.0f},
    {"claw_open_wide", &g_params.claw_open_wide,1400.0f, 2300.0f},
};

void CarParams_ResetDefaults(void)
{
    g_params.strafe_scale   = CAR_STRAFE_SCALE_DEFAULT;
    g_params.chassis_acc    = (float)CAR_CHASSIS_ACC_DEFAULT;
    g_params.chassis_max_v  = CAR_CHASSIS_MAX_WHEEL_MM_S;
    g_params.chassis_slew   = CAR_CHASSIS_SLEW_MM_S_STEP;

    g_params.imu_yaw_sign   = IMU_YAW_SIGN_DEFAULT;
    g_params.imu_kp         = IMU_YAW_KP_DEFAULT;
    g_params.imu_ki         = IMU_YAW_KI_DEFAULT;
    g_params.imu_kd         = IMU_YAW_KD_DEFAULT;
    g_params.imu_max_wz     = IMU_YAW_MAX_WZ_DEFAULT;
    g_params.imu_deadband   = IMU_YAW_DEADBAND_DEG_DEFAULT;
    g_params.imu_tol_deg    = IMU_YAW_TOL_DEG_DEFAULT;
    g_params.imu_settle_ms  = (float)IMU_YAW_SETTLE_MS_DEFAULT;

    g_params.vis_swap_bg    = (float)VISION_INPUT_SWAP_BG_DEFAULT;
    g_params.vis_kp_x       = VIS_KP_X_DEFAULT;
    g_params.vis_ki_x       = VIS_KI_X_DEFAULT;
    g_params.vis_kd_x       = VIS_KD_X_DEFAULT;
    g_params.vis_kp_y       = VIS_KP_Y_DEFAULT;
    g_params.vis_ki_y       = VIS_KI_Y_DEFAULT;
    g_params.vis_kd_y       = VIS_KD_Y_DEFAULT;
    g_params.vis_kp_yaw     = VIS_KP_YAW_DEFAULT;
    g_params.vis_max_v      = VIS_MAX_V_DEFAULT;
    g_params.vis_max_wz     = VIS_MAX_WZ_DEFAULT;
    g_params.vis_min_v      = VIS_MIN_V_DEFAULT;
    g_params.vis_sign_x     = VIS_AXIS_SIGN_X_DEFAULT;
    g_params.vis_sign_y     = VIS_AXIS_SIGN_Y_DEFAULT;
    g_params.vis_sign_z     = VIS_AXIS_SIGN_Z_DEFAULT;
    g_params.vis_ring_c_u   = VIS_RING_COARSE_U_DEFAULT;
    g_params.vis_ring_c_v   = VIS_RING_COARSE_V_DEFAULT;
    g_params.vis_ring_f_u   = VIS_RING_FINE_U_DEFAULT;
    g_params.vis_ring_f_v   = VIS_RING_FINE_V_DEFAULT;
    g_params.vis_ring_tilt  = VIS_RING_TILT_DEFAULT;
    g_params.vis_stack_u    = VIS_STACK_U_DEFAULT;
    g_params.vis_stack_v    = VIS_STACK_V_DEFAULT;
    g_params.vis_mat_u      = VIS_MAT_U_DEFAULT;
    g_params.vis_mat_v      = VIS_MAT_V_DEFAULT;
    g_params.vis_turn_u     = VIS_TURN_U_DEFAULT;
    g_params.vis_turn_v     = VIS_TURN_V_DEFAULT;
    g_params.vis_cam_off_r  = VIS_CAM_OFF_RIGHT_MM_DEFAULT;
    g_params.vis_cam_off_f  = VIS_CAM_OFF_FWD_MM_DEFAULT;
    g_params.vis_coarse_tol = VIS_COARSE_TOL_PX_DEFAULT;
    g_params.vis_fine_tol   = VIS_FINE_TOL_PX_DEFAULT;

    g_params.crane_yaw_ratio   = CRANE_YAW_GEAR_RATIO_DEFAULT;
    g_params.crane_z_mm_rev    = CRANE_Z_MM_PER_REV_DEFAULT;
    g_params.crane_r_mm_rev    = CRANE_R_MM_PER_REV_DEFAULT;
    g_params.crane_yaw_rpm     = (float)CRANE_YAW_RPM_DEFAULT;
    g_params.crane_z_rpm       = (float)CRANE_Z_RPM_DEFAULT;
    g_params.crane_r_rpm       = (float)CRANE_R_RPM_DEFAULT;
    g_params.crane_acc         = (float)CRANE_ACC_DEFAULT;
    g_params.crane_backlash    = CRANE_YAW_BACKLASH_DEG_DEFAULT;
    g_params.crane_yaw_off     = CRANE_YAW_OFFSET_DEG_DEFAULT;

    g_params.crane_z_safe      = CRANE_Z_SAFE_MM_DEFAULT;
    g_params.crane_z_tray      = CRANE_Z_TRAY_MM_DEFAULT;
    g_params.crane_z_ground    = CRANE_Z_GROUND_MM_DEFAULT;
    g_params.crane_z_stack_off = CRANE_Z_STACK_OFFSET_DEFAULT;
    g_params.crane_z_turn      = CRANE_Z_TURNTABLE_MM_DEFAULT;
    g_params.tray_yaw[0]       = CRANE_TRAY0_YAW_DEFAULT;
    g_params.tray_yaw[1]       = CRANE_TRAY1_YAW_DEFAULT;
    g_params.tray_yaw[2]       = CRANE_TRAY2_YAW_DEFAULT;
    g_params.tray_r            = CRANE_TRAY_R_DEFAULT;

    g_params.ring_yaw[0]       = CRANE_RING1_YAW_DEFAULT;
    g_params.ring_r[0]         = CRANE_RING1_R_DEFAULT;
    g_params.ring_yaw[1]       = CRANE_RING2_YAW_DEFAULT;
    g_params.ring_r[1]         = CRANE_RING2_R_DEFAULT;
    g_params.ring_yaw[2]       = CRANE_RING3_YAW_DEFAULT;
    g_params.ring_r[2]         = CRANE_RING3_R_DEFAULT;

    g_params.insp_yaw          = CRANE_INSPECT_YAW_DEFAULT;
    g_params.insp_c_r          = CRANE_INSPECT_COARSE_R_DEFAULT;
    g_params.insp_c_z          = CRANE_INSPECT_COARSE_Z_DEFAULT;
    g_params.insp_f_r          = CRANE_INSPECT_FINE_R_DEFAULT;
    g_params.insp_f_z          = CRANE_INSPECT_FINE_Z_DEFAULT;
    g_params.insp_s_z          = CRANE_INSPECT_STACK_Z_DEFAULT;
    g_params.insp_t_r          = CRANE_INSPECT_TURN_R_DEFAULT;
    g_params.insp_t_z          = CRANE_INSPECT_TURN_Z_DEFAULT;

    g_params.claw_close        = (float)CRANE_CLAW_CLOSE_US_DEFAULT;
    g_params.claw_open_tray    = (float)CRANE_CLAW_OPEN_TRAY_US_DEFAULT;
    g_params.claw_open_gnd     = (float)CRANE_CLAW_OPEN_GND_US_DEFAULT;
    g_params.claw_open_turn    = (float)CRANE_CLAW_OPEN_TURN_US_DEFAULT;
    g_params.claw_open_wide    = (float)CRANE_CLAW_OPEN_WIDE_US_DEFAULT;
}

uint32_t CarParams_Count(void)
{
    return (uint32_t)(sizeof(param_table) / sizeof(param_table[0]));
}

const CarParamEntry *CarParams_At(uint32_t index)
{
    if (index >= CarParams_Count()) {
        return NULL;
    }
    return &param_table[index];
}

const CarParamEntry *CarParams_Find(const char *name)
{
    if (name == NULL) {
        return NULL;
    }
    for (uint32_t i = 0; i < CarParams_Count(); ++i) {
        if (strcmp(param_table[i].name, name) == 0) {
            return &param_table[i];
        }
    }
    return NULL;
}

int CarParams_Set(const char *name, float value)
{
    const CarParamEntry *entry = CarParams_Find(name);
    if (entry == NULL) {
        return -1;
    }
    if (value < entry->min_val || value > entry->max_val) {
        return -2;
    }
    *(entry->ptr) = value;
    return 0;
}
