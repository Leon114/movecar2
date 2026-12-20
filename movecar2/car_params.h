#ifndef CAR_PARAMS_H
#define CAR_PARAMS_H

#include <stdint.h>

typedef struct {
    /* Chassis */
    float strafe_scale;
    float chassis_acc;
    float chassis_max_v;
    float chassis_slew;

    /* IMU Yaw PID */
    float imu_yaw_sign;
    float imu_kp;
    float imu_ki;
    float imu_kd;
    float imu_max_wz;
    float imu_deadband;
    float imu_tol_deg;
    float imu_settle_ms;

    /* Vision PID & Setpoints (320x240) */
    float vis_swap_bg;
    float vis_kp_x;
    float vis_ki_x;
    float vis_kd_x;
    float vis_kp_y;
    float vis_ki_y;
    float vis_kd_y;
    float vis_kp_yaw;
    float vis_max_v;
    float vis_max_wz;
    float vis_min_v;
    float vis_sign_x;
    float vis_sign_y;
    float vis_sign_z;
    float vis_ring_c_u;
    float vis_ring_c_v;
    float vis_ring_f_u;
    float vis_ring_f_v;
    float vis_ring_tilt;
    float vis_stack_u;
    float vis_stack_v;
    float vis_mat_u;
    float vis_mat_v;
    float vis_turn_u;
    float vis_turn_v;
    float vis_cam_off_r;  /* Camera bracket right offset in top-down view (mm, +=right) */
    float vis_cam_off_f;  /* Camera bracket forward offset along arm +R (mm, +=outward) */
    float vis_coarse_tol;
    float vis_fine_tol;

    /* Crane transmission & speeds */
    float crane_yaw_ratio;
    float crane_z_mm_rev;
    float crane_r_mm_rev;
    float crane_yaw_rpm;
    float crane_z_rpm;
    float crane_r_rpm;
    float crane_acc;
    float crane_backlash;
    float crane_yaw_off;  /* Startup Yaw zero offset deg (visual self-calibration compensation) */

    /* Crane heights & fixed 3 trays */
    float crane_z_safe;
    float crane_z_tray;
    float crane_z_ground;
    float crane_z_stack_off;
    float crane_z_turn;
    float tray_yaw[3];
    float tray_r;

    /* Ground 3 rings (Ring 1, 2, 3 left->right) */
    float ring_yaw[3];
    float ring_r[3];

    /* Vision inspect poses */
    float insp_yaw;
    float insp_c_r;
    float insp_c_z;
    float insp_f_r;
    float insp_f_z;
    float insp_s_z;
    float insp_t_r;
    float insp_t_z;

    /* Claw PWM presets (us) */
    float claw_close;
    float claw_open_tray;
    float claw_open_gnd;
    float claw_open_turn;
    float claw_open_wide;
} CarParams;

extern CarParams g_params;

typedef struct {
    const char *name;
    float *ptr;
    float min_val;
    float max_val;
} CarParamEntry;

void CarParams_ResetDefaults(void);
uint32_t CarParams_Count(void);
const CarParamEntry *CarParams_At(uint32_t index);
const CarParamEntry *CarParams_Find(const char *name);
int CarParams_Set(const char *name, float value);

#endif
