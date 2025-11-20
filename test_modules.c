/******************************************************************************
 * @file:    test_modules.c
 * @brief:   分阶段测试实现 - 优化版
 ******************************************************************************/

#include "test_modules.h"
#include "control_params.h"
#include "motor_control.h"
#include "leg_control.h"
#include "imu_process.h"
#include "integrated_controller.h"
#include "lqr_controller.h"
#include "cascade_speed_controller.h"
#include "decision_interface.h" // ⭐ 引入决策接口
#include "common_macros.h"
#include "state_estimator.h"
#include "config.h"
TestStage current_test_stage = TEST_STAGE_IDLE;
static uint32_t test_timer = 0;

//========================================================================
// 阶段1：舵机中位测试
//========================================================================
void test_servo_center(void) {
    static uint8_t init_flag = 0;
    if (!init_flag) {
        printf("\n=== Stage 1: Servo Center Test ===\n");
        printf("All servos set to 1500us\n\n");
        init_flag = 1;
    }

    servo_center_all();
    motor_stop_all();

    test_timer++;
    if (test_timer % 500 == 0) {
        printf("Stage 1 running... Press KEY_NEXT to continue\n");
    }
}

//========================================================================
// 阶段2：静止平衡测试
//========================================================================
//void test_static_balance(void) {
//    static uint8_t init_flag = 0;
//
//    if (!init_flag) {
//        printf("\n=== Stage 2: Static Balance Test ===\n");
//        printf("LQR controller enabled\n\n");
//        init_flag = 1;
//        test_timer = 0;
//    }
//
//    float pitch, pitch_dot, roll, yaw;
//    imu_get_angles(&pitch, &pitch_dot, &roll, &yaw);
//
//    float v_left = motor_get_speed(MOTOR_LEFT);
//    float v_right = motor_get_speed(MOTOR_RIGHT);
//    float v_avg = (v_left + v_right) / 2.0f;
//
//    float x_current[6] = {0, 0, 0, v_avg, pitch, pitch_dot};
//    float x_desired[6] = {0, 0, 0, 0, 0, 0};
//    float T_balance, Tp_balance;
//
//    lqr_controller(x_current, x_desired, physics.L0_nominal,
//                   &T_balance, &Tp_balance);
//
//    motor_set_torque(MOTOR_LEFT, T_balance);
//    motor_set_torque(MOTOR_RIGHT, T_balance);
//    servo_center_all();
//
//    test_timer++;
//    if (test_timer % 500 == 0) {
//        printf("pitch=%.2f°, pitch_dot=%.2f°/s, T=%.2fNm\n",
//               pitch * 57.3f, pitch_dot * 57.3f, T_balance);
//    }
//}
/******************************************************************************
 * @brief:    原地静止平衡测试 (修正版 V2.0)
 * @details:  该版本修复了状态向量不完整的问题。
 * 它通过静态变量持续追踪轮子角度和车体位置，为LQR提供了
 * 一个完整的状态反馈，这是实现稳定平衡的关键。
 ******************************************************************************/
void test_static_balance(void) {
    static uint8_t init_flag = 0;

    // 使用静态变量来维护状态的连续性，这是稳定平衡的基石
    static float x_b = 0.0f;         // 车体位置 (通过速度积分得到)
    static float theta_avg = 0.0f;   // 轮子平均转角 (通过角速度积分得到)

    if (!init_flag) {
        printf("\n=== Stage 2: Static Balance Test (Final Corrected) ===\n");
        printf("LQR controller enabled with FULL state feedback.\n\n");

        // 每次进入此测试模式时，必须重置所有状态和积分器
        x_b = 0.0f;
        theta_avg = 0.0f;
        integrated_controller_reset(); // 重置PID积分项
        cascade_speed_reset();         // 重置速度环积分项
        init_flag = 1;
        test_timer = 0;
    }

    // 1. 从接口获取传感器和电机数据 (单位已在motor_control.c中处理好)
    float pitch, pitch_dot, roll, yaw;
    imu_get_angles(&pitch, &pitch_dot, &roll, &yaw);
    float v_avg_mps = (motor_get_speed(MOTOR_LEFT) + motor_get_speed(MOTOR_RIGHT)) / 2.0f;
    float theta_dot_avg_radps = v_avg_mps / physics.R;

    // 2. 状态积分：使用在 config.h 中定义的 CONTROL_DT
    x_b += v_avg_mps * CONTROL_DT;
    theta_avg += theta_dot_avg_radps * CONTROL_DT;

    // 3. 构建【完整且真实】的当前状态向量
    // 顺序: [theta_avg, theta_dot_avg, x_b, x_b_dot, phi, phi_dot]
    float x_current[6] = {theta_avg, theta_dot_avg_radps, x_b, v_avg_mps, pitch, pitch_dot};

    // 4. 构建期望状态向量
    // 目标: 速度和角速度为0，角度为0。将位置和轮转角期望值设为当前值，以抑制漂移。
    float x_desired[6] = {theta_avg, 0.0f, x_b, 0.0f, 0.0f, 0.0f};

    // 5. 调用LQR控制器，得到物理力矩
    float T_balance, Tp_balance;
    lqr_controller(x_current, x_desired, physics.L0_nominal, &T_balance, &Tp_balance);

    // 6. 调用电机接口，将Nm转换为驱动板能理解的duty
    motor_set_torque(MOTOR_LEFT, T_balance);
    motor_set_torque(MOTOR_RIGHT, T_balance);

    servo_center_all();

    // 7. 调试信息打印
    test_timer++;
    if (test_timer % 500 == 0) { // 每500ms打印一次
        printf("Pitch:%.2f| V:%.3f| T:%.3f| Pos_xb:%.3f\n",
               pitch * 57.3f, v_avg_mps, T_balance, x_b);
    }
}



// 这是一个【仅用于空中测试】的临时修改版本

//void test_static_balance(void) {
//    static uint8_t init_flag = 0;
//
//    if (!init_flag) {
//        printf("\n=== Stage 2: Static Balance Test (AIRBORNE DEBUG) ===\n");
//        printf("LQR controller enabled (Angle control only)\n\n");
//        init_flag = 1;
//        test_timer = 0;
//    }
//
//    // 从IMU获取真实的姿态
//    float pitch, pitch_dot, roll, yaw;
//    imu_get_angles(&pitch, &pitch_dot, &roll, &yaw);
//
//    // ⭐ 核心修改：创建一个临时的、不包含位置和轮子角度的状态向量
//    // ⭐ 这将只测试LQR的角度稳定能力
//    float x_current_airborne[6] = {0, 0, 0, 0, pitch, pitch_dot};
//    float x_desired_airborne[6] = {0, 0, 0, 0, 0, 0};
//
//    float T_balance, Tp_balance;
//
//    // 直接调用LQR控制器，绕过集成控制器中的完整状态
//    lqr_controller(x_current_airborne, x_desired_airborne, physics.L0_nominal,
//                   &T_balance, &Tp_balance);
//
//    motor_set_torque(MOTOR_LEFT, T_balance);
//    motor_set_torque(MOTOR_RIGHT, T_balance);
//    servo_center_all();
//
//    test_timer++;
//    if (test_timer % 500 == 0) {
//        printf("pitch=%.2f°, pitch_dot=%.2f°/s, T=%.2fNm\n",
//               pitch * 57.3f, pitch_dot * 57.3f, T_balance);
//    }
//}

// ========================================================================
// ⭐⭐⭐ 阶段 12: IMU 数据流测试 ⭐⭐⭐
// ========================================================================
void test_imu_stream(void) {
    static uint8_t init_flag = 0;
    if (!init_flag) {
        printf("\n\n=== Stage 12: IMU Data Stream Test ===\n");
        printf("Now streaming IMU data via UART. Motors and servos are stopped.\n");
        printf("Format: PITCH, ROLL, YAW, ACC_X, ACC_Y, ACC_Z, GYRO_X, GYRO_Y, GYRO_Z\n\n");

        // 进入此模式时，确保机器人处于安全状态
        motor_stop_all();
        servo_center_all();
        init_flag = 1;
        test_timer = 0;
    }

    // 假设 imu_update() 已经在主循环中被周期性调用

    float pitch, roll, yaw;
    float acc[3], gyro[3];

    // 1. 获取经过卡尔曼滤波和坐标系修正后的姿态角
    imu_get_angles(&pitch, NULL, &roll, &yaw);

    // 2. 获取经过单位转换和零偏校准后的三轴传感器数据
    imu_get_raw_data(acc, gyro);

    // 3. 每隔100ms通过串口发送一次数据，避免刷屏过快
    if (++test_timer % 100 == 0) {
        // 使用逗号分隔的格式发送，方便后续用软件（如串口绘图助手）解析
        // 角度值乘以 57.3 转换为度(°)单位
        // 角速度值乘以 57.3 转换为度/秒(°/s)单位
        printf("IMU_DATA,P:%.2f,R:%.2f,Y:%.2f,AX:%.2f,AY:%.2f,AZ:%.2f,GX:%.2f,GY:%.2f,GZ:%.2f\n",
               pitch * 57.3f,
               roll * 57.3f,
               yaw * 57.3f,
               acc[0],
               acc[1],
               acc[2],
               gyro[0] * 57.3f,
               gyro[1] * 57.3f,
               gyro[2] * 57.3f);
    }
}
//========================================================================
// 阶段3：低速前进测试
//========================================================================
//void test_slow_forward(void) {
//    static uint8_t init_flag = 0;
//    static float target_speed = 0.5f;
//
//    if (!init_flag) {
//        printf("\n=== Stage 3: Slow Forward Test (Cascade PID) ===\n");
//        printf("Target speed: %.2f m/s\n\n", target_speed);
//        init_flag = 1;
//        test_timer = 0;
//        cascade_speed_reset();
//    }
//
//    float pitch, pitch_dot, roll, yaw;
//    imu_get_angles(&pitch, &pitch_dot, &roll, &yaw);
//
//    float v_left = motor_get_speed(MOTOR_LEFT);
//    float v_right = motor_get_speed(MOTOR_RIGHT);
//    float v_avg = (v_left + v_right) / 2.0f;
//
//    float pitch_cmd = cascade_speed_control(v_avg, target_speed);
//
//    float x_current[6] = {0, 0, 0, v_avg, pitch, pitch_dot};
//    float x_desired[6] = {0, 0, 0, target_speed, pitch_cmd, 0};
//    float T_lqr, Tp_lqr;
//
//    lqr_controller(x_current, x_desired, physics.L0_nominal,
//                   &T_lqr, &Tp_lqr);
//
//    float T_total = T_lqr;
//    T_total = LIMIT(T_total, -motor_params.max_torque, motor_params.max_torque);
//
//    motor_set_torque(MOTOR_LEFT, T_total);
//    motor_set_torque(MOTOR_RIGHT, T_total);
//    servo_center_all();
//
//    test_timer++;
//    if (test_timer % 500 == 0) {
//        printf("speed=%.2f m/s (cmd=%.2f), pitch=%.2f° (cmd=%.1f°), T=%.2fNm\n",
//               v_avg, target_speed, pitch * 57.3f, pitch_cmd * 57.3f, T_total);
//    }
//}

//========================================================================
// 阶段3：低速前进测试 (V2.0 - 修正版)
// 修正原因：
// 1. 同样补充了完整的六维状态向量积分。
// 2. 修正了期望状态向量 `x_desired`。在串级控制中，外环（速度环）不应该直接
//    干预内环（LQR）的姿态目标。我们只给LQR一个最终的速度目标，LQR会
//    自己计算出最合适的姿态来完成这个任务。这使得控制更加解耦和鲁棒。
//========================================================================
void test_slow_forward(void) {
    static uint8_t init_flag = 0;
    static const float target_speed = 0.5f; // 目标速度 0.5 m/s

    static float x_b = 0.0f;
    static float theta_avg = 0.0f;

    if (!init_flag) {
        printf("\n=== Stage 3: Slow Forward Test (Final Corrected) ===\n");
        printf("Target speed: %.2f m/s, using LQR for direct speed tracking.\n\n", target_speed);

        x_b = 0.0f;
        theta_avg = 0.0f;
        integrated_controller_reset();
        cascade_speed_reset();
        init_flag = 1;
        test_timer = 0;
    }

    // 1. 获取传感器数据
    float pitch, pitch_dot, roll, yaw;
    imu_get_angles(&pitch, &pitch_dot, &roll, &yaw);
    float v_avg_mps = (motor_get_speed(MOTOR_LEFT) + motor_get_speed(MOTOR_RIGHT)) / 2.0f;
    float theta_dot_avg_radps = v_avg_mps / physics.R;

    // 2. 状态积分
    x_b += v_avg_mps * CONTROL_DT;
    theta_avg += theta_dot_avg_radps * CONTROL_DT;

    // 3. 构建当前状态向量
    float x_current[6] = {theta_avg, theta_dot_avg_radps, x_b, v_avg_mps, pitch, pitch_dot};

    // 4. ⭐【核心修正】构建期望状态向量。
    //    直接告诉LQR最终目标是达到 `target_speed`。LQR会自己决定用多大的俯仰角来完成任务。
    //    位置和轮子转角期望值设为当前值，LQR会以当前位置为新起点去追踪速度。
    float desired_theta_dot = target_speed / physics.R;
    float x_desired[6] = {theta_avg, desired_theta_dot, x_b, target_speed, 0.0f, 0.0f};

    // 5. 调用LQR控制器
    float T_lqr, Tp_lqr;
    lqr_controller(x_current, x_desired, physics.L0_nominal,
                   &T_lqr, &Tp_lqr);

    // 6. 应用力矩
    motor_set_torque(MOTOR_LEFT, T_lqr);
    motor_set_torque(MOTOR_RIGHT, T_lqr);
    servo_center_all();

    // 7. 调试打印
    test_timer++;
    if (test_timer % 500 == 0) {
        printf("Speed: cur=%.2f, tgt=%.2f | Pitch:%.2f | Torque=%.3f\n",
               v_avg_mps, target_speed, pitch * 57.3f, T_lqr);
    }
}


//========================================================================
// 阶段4：腿长调节测试
//========================================================================
void test_leg_adjust(void) {
    static uint8_t init_flag = 0;
    static uint8_t test_phase = 0;

    if (!init_flag) {
        printf("\n=== Stage 4: Leg Adjust Test ===\n");
        printf("Testing leg PID controller\n\n");
        init_flag = 1;
        test_timer = 0;
        test_phase = 0;
    }

    if (test_timer % 1500 == 0) {
        test_phase = (test_phase + 1) % 3;
        switch(test_phase) {
            case 0: printf("Phase 0: Both legs nominal (%.2fm)\n", physics.L0_nominal); break;
            case 1: printf("Phase 1: Left leg raised (%.2fm)\n", physics.L0_nominal + 0.05f); break;
            case 2: printf("Phase 2: Right leg raised (%.2fm)\n", physics.L0_nominal + 0.05f); break;
        }
    }

    float L0_left_target, L0_right_target;
    switch(test_phase) {
        case 0: L0_left_target = physics.L0_nominal; L0_right_target = physics.L0_nominal; break;
        case 1: L0_left_target = physics.L0_nominal + 0.05f; L0_right_target = physics.L0_nominal; break;
        case 2: L0_left_target = physics.L0_nominal; L0_right_target = physics.L0_nominal + 0.05f; break;
        default: L0_left_target = physics.L0_nominal; L0_right_target = physics.L0_nominal; break;
    }

    leg_control_update(L0_left_target, L0_right_target, g_state_vector.L0_L, g_state_vector.L0_R);

    motor_stop_all();
    test_timer++;
}

//========================================================================
// 阶段5：完整控制
//========================================================================
void test_full_control(void) {
    static uint8_t init_flag = 0;

    if (!init_flag) {
        printf("\n=== Stage 5: Full Control Test ===\n");
        printf("All controllers enabled\n\n");
        init_flag = 1;
        test_timer = 0;
    }

    // ⭐ 使用全局变量
    g_desired_values.x_b_dot_d = 1.0f;
    g_desired_values.psi_d = 0.0f;
    g_desired_values.psi_dot_d = 0.0f;
    g_desired_values.L0_left_d = physics.L0_nominal;
    g_desired_values.L0_right_d = physics.L0_nominal;
    g_desired_values.gamma_d = 0.0f;

    integrated_controller(&g_state_vector, &g_desired_values, &g_control_output);

    motor_set_torque(MOTOR_LEFT, g_control_output.T_left);
    motor_set_torque(MOTOR_RIGHT, g_control_output.T_right);

    leg_control_update(g_desired_values.L0_left_d, g_desired_values.L0_right_d,
                       g_state_vector.L0_L, g_state_vector.L0_R);

    test_timer++;
    if (test_timer % 500 == 0) {
        printf("v=%.2f m/s, phi=%.2f°, T_L=%.2f, T_R=%.2f\n",
               g_state_vector.x_b_dot, g_state_vector.phi * 57.3f,
               g_control_output.T_left, g_control_output.T_right);
    }
}

//========================================================================
// ⭐ 阶段6：非对称腿部测试
//========================================================================
void test_leg_asymmetric(void) {
    static uint8_t init_flag = 0;
    if (!init_flag) {
        printf("\n=== Stage 6: Asymmetric Leg Test ===\n");
        printf("Running leg extension/retraction sequences.\n\n");
        integrated_controller_reset();
        init_flag = 1;
        test_timer = 0;
    }

    decision_run_leg_extension_test(test_timer, &g_desired_values);

    integrated_controller(&g_state_vector, &g_desired_values, &g_control_output);

    motor_set_torque(MOTOR_LEFT, g_control_output.T_left);
    motor_set_torque(MOTOR_RIGHT, g_control_output.T_right);
    leg_control_update(g_desired_values.L0_left_d, g_desired_values.L0_right_d,
                       g_state_vector.L0_L, g_state_vector.L0_R);

    test_timer++;

    if (test_timer % 500 == 0) {
        printf("Asymmetric Test: L_d=[%.0f, %.0f]mm, L_act=[%.0f, %.0f]mm\n",
               g_desired_values.L0_left_d * 1000, g_desired_values.L0_right_d * 1000,
               g_state_vector.L0_L * 1000, g_state_vector.L0_R * 1000);
    }
}
//========================================================================
// 阶段7 - 舵机摆动测试 (已修正舵机ID)
//========================================================================
void test_servo_sweep(void) {
    static uint8_t init_flag = 0;
    if (!init_flag) {
        printf("\n=== Stage 7: Servo Sweep Test ===\n");
        printf("Left leg servos sweeping oppositely.\n");
        motor_stop_all();
        init_flag = 1;
        test_timer = 0;
    }

    // --- 参数定义 ---
    const float amplitude_deg = 15.0f;
    const float period_s = 4.0f;

    // --- 逻辑计算 ---
    const float amplitude_rad = amplitude_deg * (PI / 180.0f);
    const float frequency_hz = 1.0f / period_s;
    float time_s = test_timer / 1000.0f;
    float offset_rad = amplitude_rad * sinf(2.0f * PI * frequency_hz * time_s);

    float nominal_hip_l = g_servo_calib_data.angle_rad_lh_nominal;
    float nominal_knee_l = g_servo_calib_data.angle_rad_lk_nominal;

    float target_hip_l = nominal_hip_l + offset_rad;
    float target_knee_l = nominal_knee_l - offset_rad;

    // --- 执行指令 (使用正确的舵机ID名称) ---
    // ⭐ 修正: 使用正确的舵机ID servo_set_angle 需要的是角度值，而非弧度值
    const float RAD2DEG = 180.0f / PI;
    servo_set_angle(SERVO_LEFT_HIP_ID, target_hip_l * RAD2DEG);
    servo_set_angle(SERVO_LEFT_KNEE_ID, target_knee_l * RAD2DEG);

    // 保持右侧舵机在中位不动
    servo_set_angle(SERVO_RIGHT_HIP_ID, g_servo_calib_data.angle_rad_rh_nominal * RAD2DEG);
    servo_set_angle(SERVO_RIGHT_KNEE_ID, g_servo_calib_data.angle_rad_rk_nominal * RAD2DEG);

    test_timer++;

    if (test_timer % 1000 == 0) {
        printf("Sweep: Hip_L=%.1f deg, Knee_L=%.1f deg\n",
               target_hip_l * RAD2DEG,
               target_knee_l * RAD2DEG);
    }
}


// ========================================================================
// ⭐⭐⭐ 阶段 8: 独立舵机扫描测试 (已修正逻辑) ⭐⭐⭐
// ========================================================================
void test_servo_individual(void) {
    static uint8_t init_flag = 0;

    if (!init_flag) {
        // 修改了打印信息，以反映新的功能
        printf("\n\n=== Stage 8: All Servos Sweep Test ===\n");
        printf("All servos will sweep from -45 to +45 deg simultaneously.\n");
        motor_stop_all(); // 测试舵机时，停止电机
        init_flag = 1;
        test_timer = 0;
    }

    // --- 运动参数定义 ---
    const float amplitude_deg = 45.0f;
    const float period_s = 4.0f; // 摆动一个来回需要4秒
    float time_s = test_timer / 1000.0f;

    // --- 角度计算 ---
    // 使用sin函数，从0度开始，先向正角度(+45度)摆动
    float target_angle_deg = amplitude_deg * sinf(2.0f * PI * time_s / period_s);

    // --- 执行指令 ---
    // 将计算出的目标角度同时应用到所有四个舵机
    servo_set_angle(SERVO_LEFT_HIP_ID,   target_angle_deg);
    servo_set_angle(SERVO_LEFT_KNEE_ID,  target_angle_deg);
    servo_set_angle(SERVO_RIGHT_HIP_ID,  target_angle_deg);
    servo_set_angle(SERVO_RIGHT_KNEE_ID, target_angle_deg);

    test_timer++;

    if (test_timer % 500 == 0) {
        printf("All Servos Sweep: Target Angle = %.1f deg\n", target_angle_deg);
    }
}

//========================================================================
// ⭐⭐⭐ 阶段 9: 电机正转测试 (已修正) ⭐⭐⭐
//========================================================================
void test_motor_forward(void) {
    static uint8_t init_flag = 0;
    if (!init_flag) {
        printf("\n\n=== Stage 9: Motor Forward Test ===\n");
        printf("Both motors should spin FORWARD slowly.\n");
        servo_center_all();
        init_flag = 1;
        test_timer = 0;
    }

    const int16_t test_duty = 1500;
    motor_set_duty(test_duty, test_duty);

    if (++test_timer % 1000 == 0) {
        printf("Motor test running... Left Speed: %.2f m/s, Right Speed: %.2f m/s\n",
               motor_get_speed(MOTOR_LEFT), motor_get_speed(MOTOR_RIGHT));
    }
}

//========================================================================
// ⭐⭐⭐ 阶段 10: 电机反转测试 ⭐⭐⭐
//========================================================================
void test_motor_backward(void) {
    static uint8_t init_flag = 0;
    if (!init_flag) {
        printf("\n\n=== Stage 10: Motor Backward Test ===\n");
        printf("Both motors should spin BACKWARD slowly.\n");
        servo_center_all();
        init_flag = 1;
        test_timer = 0;
    }

    const int16_t test_duty = -1500;
    motor_set_duty(MOTOR_LEFT, test_duty);
    motor_set_duty(MOTOR_RIGHT, test_duty);

    if (++test_timer % 1000 == 0) {
        printf("Motor test running... Left Speed: %.2f m/s, Right Speed: %.2f m/s\n",
               motor_get_speed(MOTOR_LEFT), motor_get_speed(MOTOR_RIGHT));
    }
}

//========================================================================
// ⭐⭐⭐ 阶段 11:跳跃测试 ⭐⭐⭐
//========================================================================
void test_jump(void) {
    static uint8_t init_flag = 0;
    static JumpState jump_state = JUMP_IDLE;
    static uint32_t phase_timer = 0;

    if (!init_flag) {
        printf("\n\n=== Stage 11: Auto-Jump Test ===\n");
        printf("Jump sequence will start automatically.\n");
        init_flag = 1;
        test_timer = 0;
        jump_state = JUMP_IDLE;
        integrated_controller_reset(); // 清除所有积分
    }

    // --- 状态机逻辑 ---
    switch(jump_state) {
        case JUMP_IDLE:
            // 保持标称高度站立
            g_desired_values.L0_left_d = physics.L0_nominal;
            g_desired_values.L0_right_d = physics.L0_nominal;
            g_desired_values.x_b_dot_d = 0;

            // ⭐ 自动开始跳跃流程
            printf("--> Auto-starting jump sequence! Crouching...\n");
            jump_state = JUMP_PREPARE_CROUCH;
            phase_timer = system_time_ms;
            break;

        case JUMP_PREPARE_CROUCH:
            // 目标：下蹲到最低
            g_desired_values.L0_left_d = physics.L0_min + 0.02f; // 留出安全余量
            g_desired_values.L0_right_d = physics.L0_min + 0.02f;
            g_desired_values.x_b_dot_d = 0;

            // 等待 300ms 完成下蹲
            if (system_time_ms - phase_timer > 300) {
                printf("--> Thrust!\n");
                jump_state = JUMP_THRUST;
                phase_timer = system_time_ms;
            }
            break;

        case JUMP_THRUST:
            // ⭐ 核心技巧：设置超大期望腿长，让PID输出最大力
            g_desired_values.L0_left_d = 2.0f;  // 一个远超物理极限的值
            g_desired_values.L0_right_d = 2.0f;
            g_desired_values.x_b_dot_d = 0;

            // 爆发 150ms
            if (system_time_ms - phase_timer > 150) {
                printf("--> Airborne!\n");
                jump_state = JUMP_AIRBORNE;
            }
            break;

        case JUMP_AIRBORNE:
            // 空中：收腿准备落地，并关闭车轮力矩，仅靠LQR稳定姿态
            g_desired_values.L0_left_d = physics.L0_nominal - 0.03f;
            g_desired_values.L0_right_d = physics.L0_nominal - 0.03f;
            g_desired_values.x_b_dot_d = 0;

            // ⭐ 空中阶段，关闭轮子力矩，仅用Tp进行姿态控制
            g_control_output.T_left = 0.0f;
            g_control_output.T_right = 0.0f;

            // 使用您的地面接触检测来判断是否落地
            if (ground_contact.is_left_touching || ground_contact.is_right_touching) {
                printf("--> Landing detected!\n");
                jump_state = JUMP_LANDING;
                phase_timer = system_time_ms;
            }
            break;

        case JUMP_LANDING:
            // 落地：恢复标称腿长，PID控制器会自动进行缓冲
            g_desired_values.L0_left_d = physics.L0_nominal;
            g_desired_values.L0_right_d = physics.L0_nominal;
            g_desired_values.x_b_dot_d = 0;

            // 缓冲 500ms
            if (system_time_ms - phase_timer > 500) {
                printf("--> Recovering...\n");
                jump_state = JUMP_RECOVER;
            }
            break;

        case JUMP_RECOVER:
            // 恢复正常站立
            g_desired_values.L0_left_d = physics.L0_nominal;
            g_desired_values.L0_right_d = physics.L0_nominal;

            // 等待2秒后重新开始下一次跳跃
            if (system_time_ms - phase_timer > 2000) {
                 printf("Jump finished. Restarting sequence.\n");
                 jump_state = JUMP_IDLE;
            }
            break;
    }

    // --- 统一的控制器调用 ---
    // 只有在非空中阶段，才调用完整的集成控制器
    if (jump_state != JUMP_AIRBORNE) {
        integrated_controller(&g_state_vector, &g_desired_values, &g_control_output);
    } else {
        // 在空中，只计算腿部和LQR姿态部分，轮子力矩在上面已被置零
        integrated_controller(&g_state_vector, &g_desired_values, &g_control_output);
        g_control_output.T_left = 0.0f;
        g_control_output.T_right = 0.0f;
    }


    // --- 执行器输出 ---
    motor_set_torque(MOTOR_LEFT, g_control_output.T_left);
    motor_set_torque(MOTOR_RIGHT, g_control_output.T_right);
    leg_control_update(g_desired_values.L0_left_d, g_desired_values.L0_right_d,
                       g_state_vector.L0_L, g_state_vector.L0_R);
}


//========================================================================
// 安全保护与紧急停止
//========================================================================
void safety_check(void) {
    // ⭐ 安全角度范围已修改为非对称 ⭐
        const float max_pitch_rad = 33.0f * 0.017453f; // 33度转换为弧度
        const float min_pitch_rad = -20.0f * 0.017453f; // -20度转换为弧度

        // 判断俯仰角是否超出了 [min, max] 的范围
        if (g_state_vector.phi < min_pitch_rad || g_state_vector.phi > max_pitch_rad) {
            printf("\n!!! Pitch %.1f deg out of safe range [%.1f, %.1f], EMERGENCY STOP !!!\n",
                   g_state_vector.phi * 57.3f, min_pitch_rad * 57.3f, max_pitch_rad * 57.3f);
            emergency_stop();
        }
    // ... 其他检查
}

void emergency_stop(void) {
    motor_stop_all();
    servo_center_all();
    current_test_stage = TEST_STAGE_IDLE;
    integrated_controller_reset();
    cascade_speed_reset();
    printf("\n!!! EMERGENCY STOP !!!\n\n");
}

void switch_test_stage(TestStage stage) {
    TestStage last_stage = current_test_stage;
    current_test_stage = stage;
    test_timer = 0;

    printf("\n===========================================\n");
    printf(">>> Switching from Stage %d to Stage %d <<<\n", last_stage, stage);
    printf("===========================================\n\n");

    // 切换前重置所有积分项
    integrated_controller_reset();
    cascade_speed_reset();
}

