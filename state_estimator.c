/******************************************************************************
 * @file:    state_estimator.c
 * @brief:   状态估计器实现（模型预测版）
 * @author:  guoke778 (Refactored by Architect)
 * @date:    2025-10-03
 * @version: 2.0 (Model Predictive)
 ******************************************************************************/

#include "state_estimator.h"
#include "vmc_controller.h"
#include "motor_control.h"
#include "leg_control.h"
#include "imu_process.h"
#include "control_params.h"
#include "common_macros.h"
#include "config.h"
#include <math.h>

// 全局变量定义
GroundContactState ground_contact = {0};
EstimatorConfig estimator_config = {0};

// ⭐ 内部舵机模型实例
static ServoModel servo_models[4]; // 0:LH, 1:LK, 2:RH, 3:RK

// 内部状态缓存
static float last_x_b = 0.0f;
static float last_theta_L = 0.0f;
static float last_theta_R = 0.0f;

// 辅助函数：更新单个舵机模型
static void servo_model_update(ServoModel* model, float new_target, float dt) {
    float error = new_target - model->position;
    float acceleration = model->wn * model->wn * error - 2.0f * model->zeta * model->wn * model->velocity;
    model->velocity += acceleration * dt;
    model->position += model->velocity * dt;
}

// ========================================================================
// 状态估计器初始化
// ========================================================================
void state_estimator_init(void) {
    // ... (滤波器和地面接触状态初始化不变) ...
    estimator_config.position_lpf_alpha = 0.2f;
    estimator_config.leg_length_lpf_alpha = 0.6f; // 模型更准，可以更相信新值
    estimator_config.force_lpf_alpha = 0.25f;
    estimator_config.touch_force_threshold = 15.0f;

    ground_contact.F_left_est = 0.0f;
    ground_contact.F_right_est = 0.0f;
    ground_contact.is_left_touching = 1;
    ground_contact.is_right_touching = 1;
    ground_contact.last_touch_time_ms = 0;

    // ⭐ 初始化舵机模型
    for (int i = 0; i < 4; ++i) {
        servo_models[i].position = 0.0f;
        servo_models[i].velocity = 0.0f;
        servo_models[i].target = 0.0f;
        // --- 这些参数需要根据舵机型号和负载进行实验标定 ---
        servo_models[i].wn = 100.0f; // 估算值: 自然频率 (rad/s)
        servo_models[i].zeta = 0.8f;   // 估算值: 阻尼比
    }

    // ... (内部缓存初始化不变) ...
    last_x_b = 0.0f;
    last_theta_L = 0.005f;
    last_theta_R = 0.005f;

    printf("State estimator initialized (Model Predictive v2.0)\n");
}


// ========================================================================
// ⭐ 腿长估计 (模型预测版)
// ========================================================================
int state_estimator_get_leg_length(float* L0_left, float* L0_right) {
    float last_cmd_angles_rad[4];
    leg_control_get_last_cmd_rad(last_cmd_angles_rad);

    // 1. 更新所有舵机模型
    for (int i = 0; i < 4; ++i) {
        servo_model_update(&servo_models[i], last_cmd_angles_rad[i], physics.dt);
    }

    // 2. 使用模型预测出的角度进行FK
    float Ex_left, Ey_left, Ex_right, Ey_right;
    if (vmc5_fk(servo_models[SERVO_LEFT_HIP_ID].position, servo_models[SERVO_LEFT_KNEE_ID].position, &Ex_left, &Ey_left) != 0) {
        *L0_left = physics.L0_nominal; return -1;
    }
    if (vmc5_fk(servo_models[SERVO_RIGHT_HIP_ID].position, servo_models[SERVO_RIGHT_KNEE_ID].position, &Ex_right, &Ey_right) != 0) {
        *L0_right = physics.L0_nominal; return -1;
    }

    // 3. 从FK结果反算腿长
    float L_left_raw, phi_left, L_right_raw, phi_right;
    vmc5_leg_from_end(Ex_left, Ey_left, &L_left_raw, &phi_left);
    vmc5_leg_from_end(Ex_right, Ey_right, &L_right_raw, &phi_right);

    // 4. (可选) 低通滤波
    static float L_left_filtered = 0.0f;
    static float L_right_filtered = 0.0f;
    if (L_left_filtered == 0.0f) {
        L_left_filtered = L_left_raw;
        L_right_filtered = L_right_raw;
    } else {
        L_left_filtered = estimator_config.leg_length_lpf_alpha * L_left_raw + (1.0f - estimator_config.leg_length_lpf_alpha) * L_left_filtered;
        L_right_filtered = estimator_config.leg_length_lpf_alpha * L_right_raw + (1.0f - estimator_config.leg_length_lpf_alpha) * L_right_filtered;
    }

    *L0_left = LIMIT(L_left_filtered, physics.L0_min, physics.L0_max);
    *L0_right = LIMIT(L_right_filtered, physics.L0_min, physics.L0_max);

    return 0;
}

// ... (其他 _update, _reset, _print_status 函数保持不变) ...
// ... 此处省略未修改的函数 ...
void state_estimator_update_position(StateVector* state, float dt) {
    float v_left = motor_get_speed(MOTOR_LEFT);
    float v_right = motor_get_speed(MOTOR_RIGHT);
    float v_avg = (v_left + v_right) / 2.0f;

    state->x_b_dot = v_avg;

    float x_b_new = last_x_b + v_avg * dt;

    state->x_b = estimator_config.position_lpf_alpha * x_b_new +
                 (1.0f - estimator_config.position_lpf_alpha) * state->x_b;

    last_x_b = state->x_b;
}

void state_estimator_update_wheel_angle(StateVector* state, float dt) {
    float omega_left = state->x_b_dot / physics.R;
    float omega_right = state->x_b_dot / physics.R;

    state->theta_L = last_theta_L + omega_left * dt;
    state->theta_R = last_theta_R + omega_right * dt;

    state->theta_dot_L = omega_left;
    state->theta_dot_R = omega_right;

    last_theta_L = state->theta_L;
    last_theta_R = state->theta_R;
}

void state_estimator_update_ground_contact(StateVector* state, ControlOutput* output) {
    // ⭐ 优化：只在姿态变化时重新计算三角函数
    static float last_pitch = 0.0f;
    static float last_roll = 0.0f;
    static float last_cos_pitch = 1.0f;
    static float last_cos_roll = 1.0f;

    if (fabsf(state->phi - last_pitch) > 0.01f) {  // 变化超过0.01rad才更新
        last_cos_pitch = cosf(state->phi);
        last_pitch = state->phi;
    }

    if (fabsf(state->roll - last_roll) > 0.01f) {
        last_cos_roll = cosf(state->roll);
        last_roll = state->roll;
    }

    float a_z_imu = imu_get_vertical_accel();

    const float g = 9.81f;
    float m_leg = physics.m_p / 2.0f;

    float F_left_raw = output->F_left + m_leg * g - m_leg * a_z_imu;
    float F_right_raw = output->F_right + m_leg * g - m_leg * a_z_imu;

    ground_contact.F_left_est = estimator_config.force_lpf_alpha * F_left_raw +
                                (1.0f - estimator_config.force_lpf_alpha) * ground_contact.F_left_est;
    ground_contact.F_right_est = estimator_config.force_lpf_alpha * F_right_raw +
                                 (1.0f - estimator_config.force_lpf_alpha) * ground_contact.F_right_est;

    uint32_t current_time_ms = system_getval_ms();

    uint8_t left_touch_instant = (ground_contact.F_left_est > estimator_config.touch_force_threshold);
    uint8_t right_touch_instant = (ground_contact.F_right_est > estimator_config.touch_force_threshold);

    if (left_touch_instant || right_touch_instant) {
        ground_contact.last_touch_time_ms = current_time_ms;
        ground_contact.is_left_touching = left_touch_instant;
        ground_contact.is_right_touching = right_touch_instant;
    } else {
        if (current_time_ms - ground_contact.last_touch_time_ms > 1000) {
            ground_contact.is_left_touching = 0;
            ground_contact.is_right_touching = 0;
        }
    }
}
void state_estimator_update(StateVector* state, ControlOutput* output) {
    float dt = physics.dt;

    // 1. 估算腿长
    float L0_left_new, L0_right_new;
    if (state_estimator_get_leg_length(&L0_left_new, &L0_right_new) == 0) {
        state->L0_L = L0_left_new;
        state->L0_R = L0_right_new;
    }

    // 2. 更新位置、速度和轮子角度
    state_estimator_update_position(state, dt);
    state_estimator_update_wheel_angle(state, dt);

    // 3. 更新地面接触状态
    state_estimator_update_ground_contact(state, output);

    // 4. 从IMU获取姿态信息
    float pitch, pitch_dot, roll, yaw;
    imu_get_angles(&pitch, &pitch_dot, &roll, &yaw);


    // 5. 填充状态向量
    state->phi = pitch;
    state->phi_dot = pitch_dot;
    state->psi = yaw;
    state->roll = roll;
    state->psi_dot = 0.0f;
}

void state_estimator_reset(void) {
    ground_contact.F_left_est = 0.0f;
    ground_contact.F_right_est = 0.0f;
    ground_contact.is_left_touching = 1;
    ground_contact.is_right_touching = 1;
    ground_contact.last_touch_time_ms = system_getval_ms();

    last_x_b = 0.0f;
    last_theta_L = 0.005f;
    last_theta_R = 0.005f;


    printf("State estimator reset\n");
}

void state_estimator_print_status(void) {
    printf("\n=== State Estimator Status ===\n");
    printf("【Ground Contact】\n");
    printf("  F_left:  %.2f N (%s)\n", ground_contact.F_left_est,
           ground_contact.is_left_touching ? "TOUCHING" : "AIRBORNE");
    printf("  F_right: %.2f N (%s)\n", ground_contact.F_right_est,
           ground_contact.is_right_touching ? "TOUCHING" : "AIRBORNE");
    printf("  Last touch: %d ms ago\n",
           (int)(system_getval_ms() - ground_contact.last_touch_time_ms));

    printf("\n【Filter Config】\n");
    printf("  Position LPF: %.2f\n", estimator_config.position_lpf_alpha);
    printf("  Leg LPF: %.2f\n", estimator_config.leg_length_lpf_alpha);
    printf("  Force LPF: %.2f\n", estimator_config.force_lpf_alpha);
    printf("==============================\n\n");
}
