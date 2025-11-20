/******************************************************************************
 * @file:    lqr_controller.c
 * @brief:   LQR控制器实现 - 启用自适应增益
 ******************************************************************************/

#include "lqr_controller.h"
#include "lqr_gain_schedule.h"  // ⭐ 新增
#include "control_params.h"
#include "common_macros.h"
//x_lqr[0]: 轮角度 (theta_avg)
//
//x_lqr[1]: 轮角速度 (theta_dot_avg)
//
//x_lqr[2]: 车位置 (x_b)
//
//x_lqr[3]: 车速度 (x_b_dot)
//
//x_lqr[4]: 俯仰角 (phi)
//
//x_lqr[5]: 俯仰角速度 (phi_dot)

void lqr_controller(float x_current[6], float x_desired[6],
                    float L0_current,
                    float *T_output, float *Tp_output) {

    float K[2][6];

    // ⭐ 使用自适应增益调度（替换原来的固定增益）
    lqr_gain_calculate_adaptive(L0_current, K);

    float x_error[6];
    for (int i = 0; i < 6; i++) {
        x_error[i] = x_desired[i] - x_current[i];
    }
//    const float lqr_gain_scaler = 0.6f;
    *T_output = 0.0f;
    *Tp_output = 0.0f;

    for (int j = 0; j < 6; j++) {
        *T_output += K[0][j] * x_error[j];
        *Tp_output += K[1][j] * x_error[j];
    }

    *T_output = LIMIT(*T_output, -motor_params.max_torque, motor_params.max_torque);
    *Tp_output = LIMIT(*Tp_output, -10.0f, 10.0f);
}

