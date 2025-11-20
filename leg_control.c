/******************************************************************************
 * @file:    leg_control.c
 * @brief:   腿部控制实现（纯开环版本，无ADC）
 * @author:  guoke778 & Copilot
 * @date:    2025-10-03
 * @version: 6.0 (Open-Loop, No ADC)
 ******************************************************************************/

#include "leg_control.h"
#include "vmc_controller.h"
#include "control_params.h"
#include "common_macros.h"
#include "config.h"
#include "zf_common_headfile.h"
#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

// ⭐ 新增：静态全局变量，用于存储最后一次发送给舵机的角度指令（弧度）
// 这是 state_estimator 获取估算角度的唯一来源。
static float g_last_servo_cmd_rad[4] = {0}; // 0:LH, 1:LK, 2:RH, 3:RK

//========================================================================
// 舵机基础函数
//========================================================================

void servo_init(void) {
    // 计算50Hz下的周期（μs）：1e6 / 50 = 20000μs
        const float period_us = 1e6f / SERVO_FREQ_HZ;

        // 计算中位脉冲对应的占空比：(1500μs / 20000μs) × 10000 = 750
        uint32_t center_duty = (uint32_t)(SERVO_CENTER_US / period_us * PWM_DUTY_MAX);
    pwm_init(SERVO_LEFT_HIP_PIN,  SERVO_FREQ_HZ, center_duty);
    pwm_init(SERVO_LEFT_KNEE_PIN, SERVO_FREQ_HZ, center_duty);
    pwm_init(SERVO_RIGHT_HIP_PIN, SERVO_FREQ_HZ, center_duty);
    pwm_init(SERVO_RIGHT_KNEE_PIN,SERVO_FREQ_HZ, center_duty);
    printf("Servo initialized (Open-Loop Mode)\n");
    printf("  Period: %.0fμs, Center Duty: %d\n", period_us, center_duty);
}

void servo_center_all(void) {
    servo_set_angle(SERVO_LEFT_HIP_ID, 0);
    servo_set_angle(SERVO_LEFT_KNEE_ID, 0);
    servo_set_angle(SERVO_RIGHT_HIP_ID, 0);
    servo_set_angle(SERVO_RIGHT_KNEE_ID, 0);
}

// 设置舵机角度（核心函数）
// angle_deg: 目标角度（范围：SERVO_MIN_ANGLE_DEG ~ SERVO_MAX_ANGLE_DEG）
void servo_set_angle(ServoID servo_id, float angle_deg) {
    // 1. 限制目标角度在有效范围内
    float target_angle = LIMIT(angle_deg, SERVO_MIN_ANGLE_DEG, SERVO_MAX_ANGLE_DEG);

    // 2. 应用机械方向校准（反转方向）
    switch(servo_id) {
        case SERVO_LEFT_HIP_ID:  target_angle *= SERVO_DIRECTION_LEFT_HIP;  break;
        case SERVO_LEFT_KNEE_ID: target_angle *= SERVO_DIRECTION_LEFT_KNEE; break;
        case SERVO_RIGHT_HIP_ID: target_angle *= SERVO_DIRECTION_RIGHT_HIP; break;
        case SERVO_RIGHT_KNEE_ID:target_angle *= SERVO_DIRECTION_RIGHT_KNEE;break;
    }

    // 3. 应用安装偏移量（校准机械零位）
    switch(servo_id) {
        case SERVO_LEFT_HIP_ID:  target_angle += SERVO_OFFSET_LEFT_HIP_DEG;  break;
        case SERVO_LEFT_KNEE_ID: target_angle += SERVO_OFFSET_LEFT_KNEE_DEG; break;
        case SERVO_RIGHT_HIP_ID: target_angle += SERVO_OFFSET_RIGHT_HIP_DEG; break;
        case SERVO_RIGHT_KNEE_ID:target_angle += SERVO_OFFSET_RIGHT_KNEE_DEG;break;
    }

    // 4. 角度→脉冲宽度映射（线性转换）
    // 公式：将[SERVO_MIN_ANGLE, SERVO_MAX_ANGLE]映射到[SERVO_MIN_US, SERVO_MAX_US]
    float angle_range = SERVO_MAX_ANGLE_DEG - SERVO_MIN_ANGLE_DEG;
    float pulse_range = SERVO_MAX_US - SERVO_MIN_US;
    float pulse_us = SERVO_MIN_US + (target_angle - SERVO_MIN_ANGLE_DEG) * pulse_range / angle_range;
    pulse_us = LIMIT(pulse_us, SERVO_MIN_US, SERVO_MAX_US);

    // 5. 脉冲宽度→占空比转换（适配50Hz）
    const float period_us = 1e6f / SERVO_FREQ_HZ; // 20000μs
    uint32_t duty = (uint32_t)(pulse_us / period_us * PWM_DUTY_MAX);
    duty = LIMIT(duty, 0, PWM_DUTY_MAX);

    // 6. 输出到舵机
    switch(servo_id) {
        case SERVO_LEFT_HIP_ID:  pwm_set_duty(SERVO_LEFT_HIP_PIN, duty);  break;
        case SERVO_LEFT_KNEE_ID: pwm_set_duty(SERVO_LEFT_KNEE_PIN, duty); break;
        case SERVO_RIGHT_HIP_ID: pwm_set_duty(SERVO_RIGHT_HIP_PIN, duty); break;
        case SERVO_RIGHT_KNEE_ID:pwm_set_duty(SERVO_RIGHT_KNEE_PIN, duty); break;
        default: break;
    }
}



//========================================================================
// 腿部控制更新 (纯开环版)
//========================================================================
void leg_control_update(float L_left_desired, float L_right_desired,
                        float L_left_current_est, float L_right_current_est) {
    float F_left, F_right;
    float servo_left_hip_rad, servo_left_knee_rad;
    float servo_right_hip_rad, servo_right_knee_rad;
    const float RAD2DEG = 180.0f / M_PI;

    // 1. PID计算虚拟力 F (逻辑不变)
    float error_left = L_left_desired - L_left_current_est;
    leg_pid.left.integral += error_left * physics.dt;
    leg_pid.left.integral = LIMIT(leg_pid.left.integral, leg_pid.left.integral_min, leg_pid.left.integral_max);
    F_left = leg_pid.left.Kp * error_left + leg_pid.left.Ki * leg_pid.left.integral;
    F_left = LIMIT(F_left, leg_pid.left.output_min, leg_pid.left.output_max);

    float error_right = L_right_desired - L_right_current_est;
    leg_pid.right.integral += error_right * physics.dt;
    leg_pid.right.integral = LIMIT(leg_pid.right.integral, leg_pid.right.integral_min, leg_pid.right.integral_max);
    F_right = leg_pid.right.Kp * error_right + leg_pid.right.Ki * leg_pid.right.integral;
    F_right = LIMIT(F_right, leg_pid.right.output_min, leg_pid.right.output_max);

    // 2. VMC计算目标角度 (逻辑不变)
    vmc_leg_control(L_left_current_est,  L_left_desired,  F_left, &servo_left_hip_rad, &servo_left_knee_rad);
    vmc_leg_control(L_right_current_est, L_right_desired, F_right, &servo_right_hip_rad, &servo_right_knee_rad);

    // 3. ⭐ 新增：在发送指令前，记录下将要发送的指令角度（弧度）
    g_last_servo_cmd_rad[SERVO_LEFT_HIP_ID]  = servo_left_hip_rad;
    g_last_servo_cmd_rad[SERVO_LEFT_KNEE_ID] = servo_left_knee_rad;
    g_last_servo_cmd_rad[SERVO_RIGHT_HIP_ID] = servo_right_hip_rad;
    g_last_servo_cmd_rad[SERVO_RIGHT_KNEE_ID]= servo_right_knee_rad;

    // 4. 直接命令舵机到VMC计算出的目标角度 (开环执行)
    servo_set_angle(SERVO_LEFT_HIP_ID,   servo_left_hip_rad  * RAD2DEG);
    servo_set_angle(SERVO_LEFT_KNEE_ID,  servo_left_knee_rad * RAD2DEG);
    servo_set_angle(SERVO_RIGHT_HIP_ID,  servo_right_hip_rad * RAD2DEG);
    servo_set_angle(SERVO_RIGHT_KNEE_ID, servo_right_knee_rad* RAD2DEG);
}


// ⭐ 新增：提供给 state_estimator 的接口函数
void leg_control_get_last_cmd_rad(float* angles) {
    if (angles) {
        for(int i=0; i<4; ++i) {
            angles[i] = g_last_servo_cmd_rad[i];
        }
    }
}
