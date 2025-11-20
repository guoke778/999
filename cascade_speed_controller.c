/******************************************************************************
 * @file:    cascade_speed_controller.c
 * @brief:   串级PID速度控制器实现
 * @author:  LicYe123
 * @date:    2025-01-10
 ******************************************************************************/

#include "cascade_speed_controller.h"
#include "control_params.h"
#include "common_macros.h"
#include "config.h"

//========================================================================
// 串级PID参数
//========================================================================
typedef struct {
    float Kp_outer;
    float Ki_outer;
    float integral_outer;
    float max_pitch_cmd;
} CascadeSpeedPID;

static CascadeSpeedPID cascade_pid = {
    .Kp_outer = CASCADE_PID_KP_OUTER,      // ⭐ 从config.h读取
    .Ki_outer = CASCADE_PID_KI_OUTER,      // ⭐ 从config.h读取
    .integral_outer = 0.0f,
    .max_pitch_cmd = CASCADE_PID_MAX_PITCH // ⭐ 从config.h读取
};

//========================================================================
// 串级速度控制器
//========================================================================
float cascade_speed_control(float speed_current, float speed_desired) {
    // 1. 外环：速度误差 → 目标俯仰角
    float speed_error = speed_desired - speed_current;

    // 积分项（带限幅）
    cascade_pid.integral_outer += speed_error * physics.dt;
    cascade_pid.integral_outer = LIMIT(cascade_pid.integral_outer, -2.0f, 2.0f);

    // PI控制器
    float pitch_cmd = cascade_pid.Kp_outer * speed_error +
                      cascade_pid.Ki_outer * cascade_pid.integral_outer;

    // 限幅（防止指令过大）
    pitch_cmd = LIMIT(pitch_cmd, -cascade_pid.max_pitch_cmd,
                                  cascade_pid.max_pitch_cmd);

    return pitch_cmd;
}

//========================================================================
// 复位积分项
//========================================================================
void cascade_speed_reset(void) {
    cascade_pid.integral_outer = 0.0f;
}

//========================================================================
// 在线调参
//========================================================================
void cascade_speed_set_params(float Kp, float Ki, float max_pitch) {
    cascade_pid.Kp_outer = Kp;
    cascade_pid.Ki_outer = Ki;
    cascade_pid.max_pitch_cmd = max_pitch;

    printf("Cascade PID: Kp=%.3f, Ki=%.3f, max_pitch=%.1f°\n",
           Kp, Ki, max_pitch * 57.3f);
}


