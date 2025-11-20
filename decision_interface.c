/*****************************************************************************************
 * @file:    decision_interface.c
 * @brief:   决策层核心实现 (V5.5 - 状态驱动)
 * @author:  guoke778 & NXP_Last_Year_Champion (Upgraded by Gemini)
 * @date:    2025-10-08
 * @version: 5.5
 * @note:
 * 此版本将关键的状态切换逻辑从固定延时修改为基于传感器状态判断，
 * 显著提升了机器人在不同速度和路况下的适应性和鲁棒性。
 *****************************************************************************************/

#include "decision_interface.h"
#include "control_params.h"
#include "common_macros.h"
#include "imu_process.h"
#include "isr.h"
#include <math.h>

// --- 内部参数定义 ---
static DrivingState g_driving_state = STATE_NORMAL_DRIVING;
static uint32_t g_state_timer_ms = 0; // 用于超时保护和辅助判断

#define AVOIDANCE_YAW_GAIN 5.0f
#define AVOIDANCE_DISTANCE_M 0.8f
static float g_avoidance_start_pos_m = 0.0f;

#define K_PITCH_TO_LEG 0.1f

// --- 函数实现 ---

void decision_init(HighLevelCommand* cmd) {
    if (!cmd) return;
    cmd->desired_speed_mps = 0.0f;
    cmd->curvature_to_yaw_rate = 2.0f;
    g_driving_state = STATE_NORMAL_DRIVING;
    printf("Decision Interface Initialized (V5.5 - State-Driven)\n");
}

void decision_translate_command(const HighLevelCommand* cmd,
                                const VisionResult* vision_in,
                                const StateVector* state_in,
                                DesiredValues* desired_out) {
    if (!cmd || !vision_in || !desired_out || !state_in) return;

    // --- 1. 从传感器获取实时状态 ---
    float z_accel_filtered = imu_get_vertical_accel();
    Attitude attitude;
    imu_get_angles(&attitude.pitch, &attitude.pitch_dot, &attitude.roll, &attitude.yaw);

    // ======================================================================================
    //   核心状态机: 负责根据'视觉输入'和'IMU反馈'进行状态切换 (延时依赖已优化)
    // ======================================================================================
    switch (g_driving_state) {
        case STATE_NORMAL_DRIVING:
            // --- 视觉触发状态切换 ---
            if (vision_in->element_type == ELEMENT_SINGLE_BRIDGE && vision_in->distance_m < 0.8f) {
                g_driving_state = STATE_PREPARE_BRIDGE; g_state_timer_ms = system_time_ms;
                printf("DECISION: Vision -> PREPARE_BRIDGE.\n");
            }
            else if (vision_in->element_type == ELEMENT_ARCHED_BRIDGE && vision_in->distance_m < 0.8f) {
                g_driving_state = STATE_ON_ARCHED_BRIDGE; g_state_timer_ms = system_time_ms;
                printf("DECISION: Vision -> ON_ARCHED_BRIDGE.\n");
            }
            else if (vision_in->element_type == ELEMENT_OBSTACLE_JUMP && vision_in->distance_m < 0.7f) {
                g_driving_state = STATE_JUMP_PREPARE_CROUCH; g_state_timer_ms = system_time_ms;
                printf("DECISION: Vision -> PREPARE_JUMP.\n");
            }
            else if (vision_in->element_type == ELEMENT_OBSTACLE_SIDESTEP && vision_in->distance_m < 0.8f) {
                g_driving_state = STATE_AVOIDING_OBSTACLE;
                g_avoidance_start_pos_m = state_in->x_b;
                printf("DECISION: Vision -> AVOIDING_OBSTACLE at %.2fm.\n", g_avoidance_start_pos_m);
            }
            // --- IMU反馈作为备用触发 ---
            else if (z_accel_filtered > 3.5f) { // 单边桥冲击
                g_driving_state = STATE_ON_BRIDGE; g_state_timer_ms = system_time_ms;
                printf("DECISION: !!Vision Failed!! IMU Fallback -> ON_BRIDGE.\n");
            }
            else if (state_in->phi > 5.0f * (PI/180.0f)) { // 俯仰角大于5度 (上拱桥)
                g_driving_state = STATE_ON_ARCHED_BRIDGE; g_state_timer_ms = system_time_ms;
                printf("DECISION: !!Vision Failed!! IMU Fallback -> ON_ARCHED_BRIDGE.\n");
            }
            break;

        case STATE_AVOIDING_OBSTACLE:
            if ((state_in->x_b - g_avoidance_start_pos_m > AVOIDANCE_DISTANCE_M) || (vision_in->element_type != ELEMENT_OBSTACLE_SIDESTEP)) {
                g_driving_state = STATE_NORMAL_DRIVING;
                printf("DECISION: Avoidance complete (traveled > %.2fm), -> NORMAL_DRIVING.\n", AVOIDANCE_DISTANCE_M);
            }
            break;

        case STATE_PREPARE_BRIDGE:
            if (z_accel_filtered > 3.0f) { g_driving_state = STATE_ON_BRIDGE; g_state_timer_ms = system_time_ms; printf("DECISION: IMU Impact -> ON_BRIDGE.\n");}
            else if (system_time_ms - g_state_timer_ms > 2000) { g_driving_state = STATE_NORMAL_DRIVING; printf("DECISION: Prepare Bridge Timeout, -> NORMAL_DRIVING.\n");} // 超时保护
            break;

        case STATE_ON_BRIDGE:
            // ⭐ 改进：使用姿态判断退出条件
            // 条件：检测到下桥冲击，并且车身横滚角恢复到接近水平
            if (z_accel_filtered < -3.0f && fabsf(attitude.roll) < 2.0f * (PI/180.0f)) {
                 g_driving_state = STATE_NORMAL_DRIVING; printf("DECISION: Left bridge (Impact & Roll Stable), -> NORMAL_DRIVING.\n");
            } // 超时保护
            else if (system_time_ms - g_state_timer_ms > 4000) {
                 g_driving_state = STATE_NORMAL_DRIVING; printf("DECISION: On Bridge Timeout, -> NORMAL_DRIVING.\n");
            }
            break;

        case STATE_ON_ARCHED_BRIDGE:
            if ((fabsf(state_in->phi) < 2.0f * (PI/180.0f) && system_time_ms - g_state_timer_ms > 500) // 姿态回正并稳定一小段时间
                || (vision_in->element_type != ELEMENT_ARCHED_BRIDGE && system_time_ms - g_state_timer_ms > 500) )
            {
                g_driving_state = STATE_NORMAL_DRIVING;
                printf("DECISION: Arched bridge passed, -> NORMAL_DRIVING.\n");
            }
            break;

        case STATE_JUMP_PREPARE_CROUCH:
            if (fabsf(state_in->L0_L - (physics.L0_min + 0.01f)) < 0.005f) { // 等待腿长到位
                g_driving_state = STATE_JUMP_THRUST; g_state_timer_ms = system_time_ms; printf("--> Crouch OK! Thrust!\n");
            } else if (system_time_ms - g_state_timer_ms > 400) { // 超时保护
                g_driving_state = STATE_JUMP_THRUST; g_state_timer_ms = system_time_ms; printf("--> Crouch Timeout! Thrust!\n");
            }
            break;

        case STATE_JUMP_THRUST:
            if (z_accel_filtered < -7.0f) { // 检测到失重
                 g_driving_state = STATE_JUMP_AIRBORNE; g_state_timer_ms = system_time_ms; printf("--> Liftoff detected! Airborne!\n");
            } else if (system_time_ms - g_state_timer_ms > 200) { // 超时保护
                g_driving_state = STATE_JUMP_AIRBORNE; g_state_timer_ms = system_time_ms; printf("--> Thrust Timeout! Airborne!\n");
            }
            break;

        case STATE_JUMP_AIRBORNE:
            if (z_accel_filtered > 15.0f) { // 检测到落地冲击
                g_driving_state = STATE_JUMP_LANDING; g_state_timer_ms = system_time_ms; printf("--> Landing detected by IMU!\n");
            } else if (system_time_ms - g_state_timer_ms > 800) { // 超时保护
                g_driving_state = STATE_JUMP_LANDING; g_state_timer_ms = system_time_ms; printf("--> Airborne timeout, forcing landing.\n");
            }
            break;

        case STATE_JUMP_LANDING:
            // ⭐ 改进：等待冲击稳定
            if (fabsf(z_accel_filtered) < 2.0f && fabsf(attitude.pitch_dot) < 0.5f) {
                g_driving_state = STATE_JUMP_RECOVER; g_state_timer_ms = system_time_ms; printf("--> Landing impact absorbed. Recovering...\n");
            } else if (system_time_ms - g_state_timer_ms > 800) { // 超时保护
                g_driving_state = STATE_JUMP_RECOVER; g_state_timer_ms = system_time_ms; printf("--> Landing Timeout. Recovering...\n");
            }
            break;

        case STATE_JUMP_RECOVER:
             // ⭐ 改进：等待姿态稳定
             if (fabsf(attitude.pitch) < 2.0f * (PI/180.0f) && fabsf(attitude.pitch_dot) < 0.2f) {
                 g_driving_state = STATE_NORMAL_DRIVING; printf("--> Jump sequence finished.\n");
             } else if (system_time_ms - g_state_timer_ms > 1500) { // 超时保护
                 g_driving_state = STATE_NORMAL_DRIVING; printf("--> Recover Timeout. Back to normal.\n");
             }
             break;
    }


    // ======================================================================================
    //   决策执行: 根据当前状态, 计算并输出底层的期望值
    // ======================================================================================
    desired_out->x_b_dot_d = cmd->desired_speed_mps;
    desired_out->psi_dot_d = vision_in->yaw_error_rad * cmd->curvature_to_yaw_rate;
    desired_out->L0_left_d = physics.L0_nominal;
    desired_out->L0_right_d = physics.L0_nominal;
    desired_out->gamma_d = 0.0f;

    switch (g_driving_state) {
        case STATE_NORMAL_DRIVING:
            if(vision_in->element_type == ELEMENT_S_CURVE) {
                desired_out->gamma_d = -LIMIT(vision_in->yaw_error_rad * 1.5f, -0.1f, 0.1f);
            }
            break;
        case STATE_PREPARE_BRIDGE:
            if (vision_in->is_left_element) desired_out->gamma_d = -4.0f * (PI / 180.0f);
            else desired_out->gamma_d = 4.0f * (PI / 180.0f);
            desired_out->x_b_dot_d *= 0.8f;
            break;
        case STATE_ON_BRIDGE:
            desired_out->gamma_d = -attitude.roll * 1.2f;
            desired_out->x_b_dot_d *= 0.6f;
            break;
        case STATE_ON_ARCHED_BRIDGE:
            {
                float leg_extension = state_in->phi * K_PITCH_TO_LEG;
                desired_out->L0_left_d  = physics.L0_nominal + leg_extension;
                desired_out->L0_right_d = physics.L0_nominal + leg_extension;
                desired_out->x_b_dot_d *= 0.7f;
            }
            break;
        case STATE_AVOIDING_OBSTACLE:
            desired_out->psi_dot_d -= vision_in->lateral_offset_m * AVOIDANCE_YAW_GAIN;
            desired_out->x_b_dot_d *= 0.9f;
            break;
        case STATE_JUMP_PREPARE_CROUCH:
            desired_out->x_b_dot_d = 0.1f;
            desired_out->L0_left_d = physics.L0_min + 0.01f;
            desired_out->L0_right_d = physics.L0_min + 0.01f;
            break;
        case STATE_JUMP_THRUST:
            desired_out->x_b_dot_d = 0.0f;
            desired_out->L0_left_d = 2.0f;
            desired_out->L0_right_d = 2.0f;
            break;
        case STATE_JUMP_AIRBORNE:
            desired_out->L0_left_d = physics.L0_nominal - 0.04f;
            desired_out->L0_right_d = physics.L0_nominal - 0.04f;
            desired_out->x_b_dot_d = 0;
            break;
        case STATE_JUMP_LANDING:
            desired_out->x_b_dot_d = 0.2f;
            desired_out->L0_left_d = physics.L0_nominal;
            desired_out->L0_right_d = physics.L0_nominal;
            break;
        case STATE_JUMP_RECOVER:
            desired_out->x_b_dot_d = 0.0f;
            desired_out->L0_left_d = physics.L0_nominal;
            desired_out->L0_right_d = physics.L0_nominal;
            break;
    }

    // --- 3. 最终期望值计算与限幅 ---
    if (g_driving_state != STATE_ON_ARCHED_BRIDGE) {
        float tan_roll = tanf(desired_out->gamma_d);
        float delta_len = (physics.body_width / 2.0f) * tan_roll;
        desired_out->L0_left_d  -= delta_len;
        desired_out->L0_right_d += delta_len;
    }

    desired_out->L0_left_d  = LIMIT(desired_out->L0_left_d, physics.L0_min, physics.L0_max);
    desired_out->L0_right_d = LIMIT(desired_out->L0_right_d, physics.L0_min, physics.L0_max);
    desired_out->x_b_d = state_in->x_b;
}

// ... decision_run_leg_extension_test 函数保持不变 ...
void decision_run_leg_extension_test(uint32_t timer, DesiredValues* desired_out) {
    if (!desired_out) return;
    uint32_t phase = (timer / 4000) % 4;
    float L_nominal = physics.L0_nominal;
    float L_min = physics.L0_min + 0.02f;
    float L_max = physics.L0_max - 0.02f;
    desired_out->x_b_dot_d = 0.0f;
    desired_out->psi_d = 0.0f;
    desired_out->psi_dot_d = 0.0f;
    desired_out->gamma_d = 0.0f;
    switch (phase) {
        case 0:
            desired_out->L0_left_d = L_nominal + (L_max - L_nominal) * sinf(2.0f * PI * (timer % 4000) / 4000.0f);
            desired_out->L0_right_d = L_nominal;
            break;
        case 1:
            desired_out->L0_left_d = L_nominal;
            desired_out->L0_right_d = L_nominal + (L_max - L_nominal) * sinf(2.0f * PI * (timer % 4000) / 4000.0f);
            break;
        case 2:
            {
                float delta = (L_nominal - L_min) * sinf(2.0f * PI * (timer % 4000) / 4000.0f);
                desired_out->L0_left_d = L_nominal - delta;
                desired_out->L0_right_d = L_nominal + delta;
                desired_out->gamma_d = atan2f(2.0f * delta, physics.body_width);
            }
            break;
        case 3:
        default:
            desired_out->L0_left_d = L_nominal;
            desired_out->L0_right_d = L_nominal;
            break;
    }
    desired_out->L0_left_d  = LIMIT(desired_out->L0_left_d, physics.L0_min, physics.L0_max);
    desired_out->L0_right_d = LIMIT(desired_out->L0_right_d, physics.L0_min, physics.L0_max);
}
