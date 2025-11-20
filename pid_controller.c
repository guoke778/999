/******************************************************************************
 * @file:    pid_controller.c
 * @brief:   PID控制器实现（带积分抗饱和修正）
 ******************************************************************************/

#include "pid_controller.h"
#include "common_macros.h"

//========================================================================
// PID控制器更新（带积分抗饱和-钳位法）
//========================================================================
float pid_update(PID_Params* pid, float setpoint, float measured) {
    // 计算误差
    float error = setpoint - measured;

    // P, D项计算
    float p_term = pid->Kp * error;
    float d_term = pid->Kd * (error - pid->last_error);
    pid->last_error = error;

    // 预计算输出（不含积分项）
    float output_pre_sat = p_term + d_term;

    // ⭐ 积分抗饱和（钳位法）⭐
    // 只有当最终输出没有饱和时，才允许积分
    // (这里我们用预计算的输出来近似判断，更简单高效)
    if (output_pre_sat < pid->output_max && output_pre_sat > pid->output_min) {
//        pid->integral += error;
        pid->integral += error * physics.dt;
        // 积分项本身也需要限幅
        pid->integral = LIMIT(pid->integral, pid->integral_min, pid->integral_max);
    }

    // I项计算
    float i_term = pid->Ki * pid->integral;

    // 最终输出计算
    float output = p_term + i_term + d_term;

    // 输出限幅
    output = LIMIT(output, pid->output_min, pid->output_max);

    return output;
}

//========================================================================
// PID复位
//========================================================================
void pid_reset(PID_Params* pid) {
    pid->integral = 0.0f;
    pid->last_error = 0.0f;
}

//========================================================================
// PD控制器更新
//========================================================================
float pd_update(PD_Params* pd, float setpoint, float measured, float measured_dot) {
    float error = setpoint - measured;

    float output = pd->Kp * error - pd->Kd * measured_dot;

    output = LIMIT(output, pd->output_min, pd->output_max);

    return output;
}
