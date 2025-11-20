/******************************************************************************
 * @file:    control_params.c
 * @brief:   控制参数实现（MATLAB同步版 - 新硬件参数）
 * @author:  guoke778 & GitHub Copilot
 * @date:    2025-10-02
 * @version: 5.0 (New Hardware Parameters)
 ******************************************************************************/

#include "control_params.h"
#include "config.h"
#include <math.h>
#include "lqr_gain_schedule.h"

//========================================================================
// ⭐⭐⭐ 线性化符号控制（从MATLAB导出）
//========================================================================
#define LINEARIZATION_SIGN_A10    1

//========================================================================
// 全局参数定义
//========================================================================
PhysicalParams physics;
LQR_Params lqr_params;
PID_Params speed_pid;
PD_Params steer_pd;
PD_Params coord_pd;
LegPID_Params leg_pid;
float K_gamma;
ServoParams servo_params;
MotorParams motor_params;
SafetyParams safety;
ServoCalibrationData g_servo_calib_data;

//========================================================================
// ⭐⭐⭐ 系统线性化（与MATLAB完全一致）
//========================================================================
void linearize_system(float L0, float A[6][6], float B[6][2], PhysicalParams* p) {
    // 清零
    for (int i = 0; i < 6; i++) {
        for (int j = 0; j < 6; j++) {
            A[i][j] = 0.0f;
        }
        B[i][0] = 0.0f;
        B[i][1] = 0.0f;
    }

    // A矩阵非零元素
    A[0][1] = 1.0f;  // θ_dot
    A[2][3] = 1.0f;  // x_b_dot
    A[4][5] = 1.0f;  // φ_dot

    // ========== 摆杆参数（随腿长变化）==========
    float L_M = L0 / 2.0f;  // 摆杆重心到髋关节
    float L = L0 - L_M;      // 摆杆重心到轮心

    // 摆杆转动惯量
    float I_cm_p = (1.0f/12.0f) * p->m_p * L0 * L0;  // 绕质心
    float I_p = I_cm_p + p->m_p * L_M * L_M;         // 绕髋关节（平行轴定理）

    // 总质量
    float M_total = p->M + 2.0f * p->m_p + 2.0f * p->m_w;

    // ========== ⭐⭐⭐ 关键系数（与MATLAB一致）==========
    A[1][0] = LINEARIZATION_SIGN_A10 * (p->m_p * p->g * L_M) / I_p;
    A[3][0] = (p->m_p * p->g * L) / M_total;
    A[5][4] = (p->M * p->g * p->l) / p->I_M_x;

    // ========== B矩阵（控制输入）==========
    B[1][0] = -1.0f / (p->R * M_total);
    B[1][1] = 1.0f / I_p;
    B[3][0] = 1.0f / (p->R * M_total);
    B[5][1] = 1.0f / p->I_M_x;
}

//========================================================================
// 参数初始化（⭐⭐⭐ 使用新的硬件参数）
//========================================================================
void control_params_init(void) {
    //=================================================================
    // 1. 物理参数初始化（⭐⭐⭐ 与MATLAB和新硬件同步）
    //=================================================================

    physics.M = ROBOT_MASS_KG;              // ⭐ 3.0kg（从MATLAB导出）
    physics.m_p = ROBOT_PENDULUM_MASS_KG;   // ⭐ 0.4kg（估算）
    physics.m_w = ROBOT_WHEEL_MASS_KG;      // ⭐ 0.25kg（估算）
    physics.R = ROBOT_WHEEL_RADIUS_M;       // ⭐ 0.035m（从MATLAB导出）
    physics.body_width = ROBOT_BODY_WIDTH_M;// ⭐ 0.15m（从MATLAB导出）
    physics.l = ROBOT_CENTER_OFFSET_M;      // 0.0m

    // ⭐⭐⭐ 腿长范围（新硬件参数）
    physics.L0_nominal = ROBOT_LEG_LENGTH_NOM_M;  // ⭐ 0.09m（9cm）
    physics.L0_min = ROBOT_LEG_LENGTH_MIN_M;      // ⭐ 0.03m（3cm）
    physics.L0_max = ROBOT_LEG_LENGTH_MAX_M;      // ⭐ 0.15m（15cm）

    physics.g = 9.81f;
    physics.dt = CONTROL_DT;  // 1ms

    // 转动惯量
    physics.I_w = 0.5f * physics.m_w * physics.R * physics.R;

    float I_cm_p = (1.0f/12.0f) * physics.m_p * physics.L0_nominal * physics.L0_nominal;
    float L_M_nom = physics.L0_nominal / 2.0f;
    physics.I_p_nominal = I_cm_p + physics.m_p * L_M_nom * L_M_nom;

    physics.I_M_x = (1.0f/12.0f) * physics.M *
                    (physics.body_width * physics.body_width +
                     0.02f * 0.02f);

    //=================================================================
    // 2. LQR参数初始化
    //=================================================================

    lqr_params.Q_diag[0] = 1.0f;
    lqr_params.Q_diag[1] = 30.0f;
//   lqr_params.Q_diag[2] = 800.0f;
    lqr_params.Q_diag[2] = 0.01f;
    lqr_params.Q_diag[3] = 150.0f;
    lqr_params.Q_diag[4] = 300.0f;//3000
    lqr_params.Q_diag[5] = 20.0f;
    lqr_params.R_diag[0] = 0.2f;
    lqr_params.R_diag[1] = 0.3f;

    //=================================================================
    // 3. PID参数初始化（保持不变）
    //=================================================================

    steer_pd.Kp = STEER_PD_KP;
    steer_pd.Kd = STEER_PD_KD;
    steer_pd.output_max = STEER_PD_MAX_OUT;
    steer_pd.output_min = -STEER_PD_MAX_OUT;

    coord_pd.Kp = COORD_PD_KP;
    coord_pd.Kd = COORD_PD_KD;
    coord_pd.output_max = 10.0f;
    coord_pd.output_min = -10.0f;

    leg_pid.left.Kp = LEG_PID_KP;
    leg_pid.left.Ki = LEG_PID_KI;
    leg_pid.left.Kd = 0.0f;
    leg_pid.left.integral = 0.0f;
    leg_pid.left.last_error = 0.0f;
    leg_pid.left.output_max = LEG_PID_MAX_OUT;
    leg_pid.left.output_min = -LEG_PID_MAX_OUT;
    leg_pid.left.integral_max = LEG_PID_MAX_INTEGRAL;
    leg_pid.left.integral_min = -LEG_PID_MAX_INTEGRAL;

    leg_pid.right.Kp = LEG_PID_KP;
    leg_pid.right.Ki = LEG_PID_KI;
    leg_pid.right.Kd = 0.0f;
    leg_pid.right.integral = 0.0f;
    leg_pid.right.last_error = 0.0f;
    leg_pid.right.output_max = LEG_PID_MAX_OUT;
    leg_pid.right.output_min = -LEG_PID_MAX_OUT;
    leg_pid.right.integral_max = LEG_PID_MAX_INTEGRAL;
    leg_pid.right.integral_min = -LEG_PID_MAX_INTEGRAL;

    K_gamma = K_GAMMA;

    //=================================================================
    // 4. 舵机和电机参数
    //=================================================================

    servo_params.center_pulse = SERVO_CENTER_US;
    servo_params.min_pulse = SERVO_MIN_US;
    servo_params.max_pulse = SERVO_MAX_US;
    servo_params.max_angle = 90.0f;

    motor_params.max_duty = MOTOR_MAX_DUTY;
    motor_params.max_torque = MOTOR_MAX_TORQUE_NM;
//    motor_params.encoder_ppr = ENCODER_PPR;

    //=================================================================
    // 5. 安全保护参数
    //=================================================================

    safety.max_pitch_angle = SAFETY_MAX_PITCH_DEG;
    safety.max_roll_angle = SAFETY_MAX_ROLL_DEG;
    safety.max_speed = SAFETY_MAX_SPEED_MPS;
    safety.max_torque = MOTOR_MAX_TORQUE_NM;

    //=================================================================
    // 6. 打印初始化信息
    //=================================================================

    printf("Control params initialized (V5.0 - New Hardware)\n");
    printf("========================================\n");
    printf("【Physical Parameters (MATLAB-synced)】\n");
    printf("  Total Mass:  %.2f kg ⭐\n", physics.M);
    printf("  Pendulum:    %.2f kg\n", physics.m_p);
    printf("  Wheel:       %.2f kg\n", physics.m_w);
    printf("  Wheel R:     %.1f mm ⭐\n", physics.R * 1000);
    printf("  Body Width:  %.1f mm ⭐\n", physics.body_width * 1000);
    printf("  Servo Span:  %.1f mm ⭐\n", ROBOT_FIVEBAR_BASE_SPACING_M * 1000);

    printf("\n【Leg Length Range (New Hardware)】\n");
    printf("  Min:     %.1f mm ⭐\n", physics.L0_min * 1000);
    printf("  Nominal: %.1f mm ⭐\n", physics.L0_nominal * 1000);
    printf("  Max:     %.1f mm ⭐\n", physics.L0_max * 1000);

    printf("\n【Five-Bar Linkage (Measured)】\n");
    printf("  Upper arm (L1/L4): %.1f mm ⭐\n", ROBOT_LINK_L1_M * 1000);
    printf("  Lower link (L2/L3): %.1f mm ⭐\n", ROBOT_LINK_L2_M * 1000);

    printf("\n【Control Configuration】\n");
    printf("  Sampling:    %.1f ms (%.0f Hz)\n",
           physics.dt * 1000, 1.0f/physics.dt);
    printf("  LQR Method:  Adaptive Gain Scheduling\n");

    printf("\n【Control Gains】\n");
    printf("  Steer PD:  Kp=%.1f, Kd=%.1f\n", steer_pd.Kp, steer_pd.Kd);
    printf("  Leg PID:   Kp=%.0f, Ki=%.0f\n", leg_pid.left.Kp, leg_pid.left.Ki);
    printf("  K_gamma:   %.1f\n", K_gamma);
    printf("========================================\n\n");

    // 验证LQR增益表
    printf("Verifying LQR gain table...\n");
    lqr_gain_print_keypoints();
    memset(&g_servo_calib_data, 0, sizeof(ServoCalibrationData));
}

//========================================================================
// LQR增益计算
//========================================================================
void lqr_gain_calculate(float L0_current, float K_out[2][6]) {
    lqr_gain_calculate_adaptive(L0_current, K_out);
}

//========================================================================
// 参数打印
//========================================================================
void print_all_params(void) {
    printf("\n========== Current Parameters ==========\n");
    printf("【Physical Parameters】\n");
    printf("  M:     %.2f kg\n", physics.M);
    printf("  m_p:   %.2f kg\n", physics.m_p);
    printf("  m_w:   %.2f kg\n", physics.m_w);
    printf("  R:     %.1f mm\n", physics.R * 1000);
    printf("  L0:    %.1f mm (nominal)\n", physics.L0_nominal * 1000);
    printf("  dt:    %.3f s (%.0f Hz)\n", physics.dt, 1.0f/physics.dt);

    printf("\n【LQR Parameters】\n");
    printf("  Method: Adaptive Polynomial Interpolation\n");

    printf("\n【PID Parameters】\n");
    printf("  Leg PID:   Kp=%.1f, Ki=%.1f\n",
           leg_pid.left.Kp, leg_pid.left.Ki);
    printf("  Steer PD:  Kp=%.1f, Kd=%.1f\n",
           steer_pd.Kp, steer_pd.Kd);

    printf("========================================\n\n");
}

//========================================================================
// 参数在线调整
//========================================================================
void param_adjust_lqr_k04(float delta) {
    lqr_gain_adjust_k04(delta);
}

void param_adjust_lqr_k05(float delta) {
    lqr_gain_adjust_k05(delta);
}

void param_adjust_speed_kp(float delta) {
    speed_pid.Kp += delta;
    printf("Speed PID Kp adjusted to: %.2f\n", speed_pid.Kp);
}

void param_adjust_leg_kp(float delta) {
    leg_pid.left.Kp += delta;
    leg_pid.right.Kp += delta;
    printf("Leg PID Kp adjusted to: %.2f\n", leg_pid.left.Kp);
}

//========================================================================
// 打印线性化矩阵（调试用）
//========================================================================
void print_linearization_matrix(float L0) {
    float A[6][6], B[6][2];
    linearize_system(L0, A, B, &physics);

    printf("\n========== Linearization Matrix at L0=%.1fmm ==========\n", L0*1000);
    printf("A matrix (6x6):\n");
    for (int i = 0; i < 6; i++) {
        printf("  ");
        for (int j = 0; j < 6; j++) {
            printf("%8.4f ", A[i][j]);
        }
        printf("\n");
    }

    printf("\nB matrix (6x2):\n");
    for (int i = 0; i < 6; i++) {
        printf("  %8.4f %8.4f\n", B[i][0], B[i][1]);
    }

    printf("\nKey coefficients:\n");
    printf("  A[1][0]: %.4f %s\n",
           A[1][0], LINEARIZATION_SIGN_A10 > 0 ? "(+)" : "(-)");
    printf("  A[3][0]: %.4f\n", A[3][0]);
    printf("  A[5][4]: %.4f\n", A[5][4]);

    printf("=====================================================\n\n");
}

//========================================================================
// 连续系统离散化
//========================================================================
void c2d_zoh(float A[6][6], float B[6][2], float dt,
            float G[6][6], float H[6][2]) {
    for (int i = 0; i < 6; i++) {
        for (int j = 0; j < 6; j++) {
            if (i == j) {
                G[i][j] = 1.0f + A[i][j] * dt;
            } else {
                G[i][j] = A[i][j] * dt;
            }
        }
    }

    for (int i = 0; i < 6; i++) {
        for (int j = 0; j < 2; j++) {
            H[i][j] = B[i][j] * dt;
        }
    }
}

//========================================================================
// 打印系统矩阵
//========================================================================
void print_system_matrices(float L0) {
    float A[6][6], B[6][2];
    linearize_system(L0, A, B, &physics);

    printf("\n=== System Matrices at L0=%.1fmm ===\n", L0*1000);

    printf("\nA matrix:\n");
    for (int i = 0; i < 6; i++) {
        printf("  [");
        for (int j = 0; j < 6; j++) {
            printf("%8.3f ", A[i][j]);
        }
        printf("]\n");
    }

    printf("\nB matrix:\n");
    for (int i = 0; i < 6; i++) {
        printf("  [%8.3f %8.3f]\n", B[i][0], B[i][1]);
    }

    printf("=====================================\n\n");
}
