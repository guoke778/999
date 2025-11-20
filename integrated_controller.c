/******************************************************************************
 * @file:    integrated_controller.c
 * @brief:   完整集成控制器 (V5.2 - 反馈式抗饱和)
 * @author:  LicYe123 & guoke778 (Upgraded by Gemini)
 * @date:    2025-10-08
 * @version: 5.2 (Back-Calculation Anti-Windup)
 ******************************************************************************/

#include "integrated_controller.h"
#include "lqr_controller.h"
#include "control_params.h"
#include "common_macros.h"
#include "config.h"
#include <math.h>
#include "cascade_speed_controller.h"


/**
 * @brief 腿长PID更新辅助函数（带反馈式抗饱和）
 * @param pid   PID参数结构体指针
 * @param error 当前误差
 * @param dt    时间步长
 * @return      PID控制器输出
 */
static float leg_pid_update(PID_Params* pid, float error, float dt) {
    // P项
    float p_term = pid->Kp * error;

    // 累加积分项
    pid->integral += error * dt;

    // I项
    float i_term = pid->Ki * pid->integral;

    // 预计算未饱和的输出
    float output_pre_sat = p_term + i_term;

    // 对输出进行限幅
    float output = LIMIT(output_pre_sat, pid->output_min, pid->output_max);

    // ========================================================================
    // ⭐⭐⭐ 改进点：反馈式抗饱和 (Back-Calculation Anti-Windup) ⭐⭐⭐
    // 核心思想：当计算出的PID输出（output_pre_sat）超出限制范围时，
    //          我们会得到一个饱和后的输出（output）。这两者之差就是“饱和量”。
    //          我们将这个饱和量乘以一个反馈系数Kc，从积分项中减去，
    //          从而阻止积分项在饱和期间无限制地增长。
    // ========================================================================

    // 1. 计算饱和误差 (如果未饱和，此值为0)
    float saturation_error = output - output_pre_sat;

    // 2. 定义一个反馈系数 Kc。一个经验法则是取 1/Ki 的某个倍数，或者直接用一个小的常数。
    //    这里我们用一个经验值，避免在中断中进行除法运算。
    const float Kc = 0.5f;

    // 3. 根据饱和误差，修正积分项
    pid->integral += saturation_error * Kc * dt;


    // 4. 对积分项本身也进行限幅，作为双重保险，防止在某些极端情况下仍然溢出
    pid->integral = LIMIT(pid->integral, pid->integral_min, pid->integral_max);

    return output;
}


//========================================================================
// 完整集成控制器（前馈+反馈融合）- 此部分代码与您原版一致，无需修改
//========================================================================
void integrated_controller(StateVector *state,
                          DesiredValues *desired,
                          ControlOutput *output) {

    // ========== 1. 提取状态 ==========
    float theta_L = state->theta_L;
    float theta_dot_L = state->theta_dot_L;
    float theta_R = state->theta_R;
    float theta_dot_R = state->theta_dot_R;
    float x_b = state->x_b;
    float x_b_dot = state->x_b_dot;
    float phi = state->phi;
    float phi_dot = state->phi_dot;
    float psi = state->psi;
    float psi_dot = state->psi_dot;
    float L0_L = state->L0_L;
    float L0_R = state->L0_R;

    // ========== 2. 计算平均值 ==========
    float theta_avg = (theta_L + theta_R) / 2.0f;
    float theta_dot_avg = (theta_dot_L + theta_dot_R) / 2.0f;
    float L0_avg = (L0_L + L0_R) / 2.0f;

    // ========== 3. LQR控制（反馈）==========
    float x_lqr[6] = {theta_avg, theta_dot_avg, x_b, x_b_dot, phi, phi_dot};
//    float x_d_lqr[6] = {0, 0, desired->x_b_d, desired->x_b_dot_d, 0, 0};

    float x_d_lqr[6] = {
        theta_avg,                                  // 期望轮角度 = 当前轮角度 (防止漂移)
        desired->x_b_dot_d / physics.R,             // 期望轮角速度 = 期望车速 / 轮半径
        x_b,                                        // 期望位置 = 当前位置 (不控制绝对位置)
        desired->x_b_dot_d,                         // 期望车速
        0.0f,                                       // 期望俯仰角 = 0 (保持直立)
        0.0f                                        // 期望俯仰角速度 = 0 (保持稳定)
    };

    float T_balance, Tp_balance;
    lqr_controller(x_lqr, x_d_lqr, L0_avg, &T_balance, &Tp_balance);

    #if FEEDFORWARD_ENABLE
    float accel_desired = (desired->x_b_dot_d - x_b_dot) / physics.dt;
    float T_feedforward = physics.M * accel_desired * physics.R * FF_ACCEL_GAIN;
    T_balance += T_feedforward;
    #endif

    // ========== 4. 转向控制 ==========
    float psi_error = desired->psi_d - psi;
    float psi_dot_error = desired->psi_dot_d - psi_dot;
    float T_steer = steer_pd.Kp * psi_error + steer_pd.Kd * psi_dot_error;

    #if FEEDFORWARD_ENABLE
    T_steer += desired->psi_dot_d * FF_TURN_GAIN;
    #endif

    T_steer = LIMIT(T_steer, steer_pd.output_min, steer_pd.output_max);

    float T_left_base = T_balance - T_steer;
    float T_right_base = T_balance + T_steer;

    // ========== 5. 双腿协调控制 ==========
    float delta_theta = theta_R - theta_L;
    float delta_theta_dot = theta_dot_R - theta_dot_L;
    float T_coord = coord_pd.Kp * (0 - delta_theta) + coord_pd.Kd * (0 - delta_theta_dot);

    float Tp_left_base = Tp_balance + T_coord;
    float Tp_right_base = Tp_balance - T_coord;

    // ========== 6. 腿长PID控制（调用带抗饱和的辅助函数）==========
    float L0_error_left = desired->L0_left_d - L0_L;
    float F_pid_left = leg_pid_update(&leg_pid.left, L0_error_left, physics.dt);
    float F_left_leg = F_pid_left + physics.M * physics.g / 2.0f; // 加上重力补偿

    float L0_error_right = desired->L0_right_d - L0_R;
    float F_pid_right = leg_pid_update(&leg_pid.right, L0_error_right, physics.dt);
    float F_right_leg = F_pid_right + physics.M * physics.g / 2.0f; // 加上重力补偿

    // ========== 7. 横滚角补偿 ==========
    float gamma_actual = atan2f((L0_R - L0_L), physics.body_width);
    float F_gamma = K_gamma * (desired->gamma_d - gamma_actual);

    float F_left_total = F_left_leg - F_gamma;
    float F_right_total = F_right_leg + F_gamma;

    // ========== 8. 力矩饱和保护 ==========
    float T_left_final = LIMIT(T_left_base, -motor_params.max_torque, motor_params.max_torque);
    float T_right_final = LIMIT(T_right_base, -motor_params.max_torque, motor_params.max_torque);

    // ========== 9. 输出赋值 ==========
    output->T_left = T_left_final;
    output->T_right = T_right_final;
    output->Tp_left = Tp_left_base;
    output->Tp_right = Tp_right_base;
    output->F_left = F_left_total;
    output->F_right = F_right_total;
}

//========================================================================
// 状态向量初始化
//========================================================================
void state_vector_init(StateVector *state) {
    state->theta_L = 0.005f;
    state->theta_dot_L = 0.0f;
    state->theta_R = 0.005f;
    state->theta_dot_R = 0.0f;
    state->x_b = 0.0f;
    state->x_b_dot = 0.0f;
    state->phi = 0.0f;
    state->phi_dot = 0.0f;
    state->psi = 0.0f;
    state->psi_dot = 0.0f;
    state->L0_L = physics.L0_nominal;
    state->L0_R = physics.L0_nominal;
}

//========================================================================
// 期望值初始化
//========================================================================
void desired_values_init(DesiredValues *desired) {
    desired->x_b_d = 0.0f;
    desired->x_b_dot_d = 0.0f;
    desired->psi_d = 0.0f;
    desired->psi_dot_d = 0.0f;
    desired->L0_left_d = physics.L0_nominal;
    desired->L0_right_d = physics.L0_nominal;
    desired->gamma_d = 0.0f;
}

//========================================================================
// 控制器复位（清除积分项）
//========================================================================
void integrated_controller_reset(void) {
    leg_pid.left.integral = 0.0f;
    leg_pid.left.last_error = 0.0f;
    leg_pid.right.integral = 0.0f;
    leg_pid.right.last_error = 0.0f;
    // speed_pid is in cascade_speed_controller.c, should be reset there
    printf("Integrated controller reset (all integrals cleared)\n");
}


// 以下函数与您原版一致，无需修改
//========================================================================
// 打印控制器状态
//========================================================================
void integrated_controller_print_status(StateVector *state,
                                       DesiredValues *desired,
                                       ControlOutput *output) {
    printf("\n=== Controller Status ===\n");
    printf("【State】 Pitch:%.2f°, Yaw:%.2f°, Speed:%.2f m/s, Leg L/R:[%.1f,%.1f]mm\n",
           state->phi * 180.0f / PI, state->psi * 180.0f / PI, state->x_b_dot,
           state->L0_L * 1000, state->L0_R * 1000);
    printf("【Desired】 Speed:%.2f m/s, Yaw:%.2f°, Leg L/R:[%.1f,%.1f]mm\n",
           desired->x_b_dot_d, desired->psi_d * 180.0f / PI,
           desired->L0_left_d * 1000, desired->L0_right_d * 1000);
    printf("【Output】 T_L/R:[%.2f,%.2f]Nm, F_L/R:[%.2f,%.2f]N\n",
           output->T_left, output->T_right, output->F_left, output->F_right);
    printf("【Integral】 Leg L/R:[%.3f,%.3f]\n", leg_pid.left.integral, leg_pid.right.integral);
    printf("========================\n\n");
}

//========================================================================
// 安全检查
//========================================================================
uint8_t integrated_controller_safety_check(StateVector *state) {
    if (fabsf(state->phi) > safety.max_pitch_angle * PI / 180.0f) {
        printf("⚠️ Safety: Pitch angle exceeds limit! (%.2f°)\n", state->phi * 180.0f / PI);
        return 0;
    }
    if (fabsf(state->x_b_dot) > safety.max_speed) {
        printf("⚠️ Safety: Speed exceeds limit! (%.2f m/s)\n", state->x_b_dot);
        return 0;
    }
    if (state->L0_L < physics.L0_min || state->L0_L > physics.L0_max ||
        state->L0_R < physics.L0_min || state->L0_R > physics.L0_max) {
        printf("⚠️ Safety: Leg length out of range! L/R:[%.1f,%.1f]mm\n",
               state->L0_L * 1000, state->L0_R * 1000);
        return 0;
    }
    return 1;
}
