/******************************************************************************
 * @file:    test_modules.h
 * @brief:   分阶段测试函数声明 - 增加独立硬件测试
 ******************************************************************************/

#ifndef _TEST_MODULES_H_
#define _TEST_MODULES_H_

#include "zf_common_headfile.h"
#include "integrated_controller.h"

//========================================================================
// 测试阶段定义 (新增独立测试模式)
//========================================================================
typedef enum {
    TEST_STAGE_INVALID = -1,
    TEST_STAGE_IDLE = 0,
    TEST_STAGE_SERVO_CENTER,
    TEST_STAGE_STATIC_BALANCE,
    TEST_STAGE_SLOW_FORWARD,
    TEST_STAGE_LEG_ADJUST,
    TEST_STAGE_FULL_CONTROL,
    TEST_STAGE_SERVO_SWEEP,             // 原有的配对扫描测试
    TEST_STAGE_LEG_ASYMMETRIC_TEST,
    TEST_STAGE_IMU_STREAM,

    // ⭐⭐⭐ 新增的独立硬件测试模式 ⭐⭐⭐
    TEST_STAGE_SERVO_INDIVIDUAL,        // 独立舵机扫描 (8)
    TEST_STAGE_MOTOR_FORWARD,           // 电机正转测试 (9)
    TEST_STAGE_MOTOR_BACKWARD,          // 电机反转测试 (10)
    TEST_STAGE_JUMP                     // 跳跃模式

} TestStage;

typedef enum {
    JUMP_IDLE,          // 0: 空闲，等待指令
    JUMP_PREPARE_CROUCH,// 1: 准备下蹲
    JUMP_THRUST,        // 2: 爆发伸腿
    JUMP_AIRBORNE,      // 3: 空中阶段
    JUMP_LANDING,       // 4: 落地缓冲
    JUMP_RECOVER,       // 5: 恢复站立
} JumpState;

//========================================================================
// 全局变量声明
//========================================================================
extern TestStage current_test_stage;
extern StateVector g_state_vector;
extern DesiredValues g_desired_values;
extern ControlOutput g_control_output;
extern volatile uint32_t system_time_ms;

//========================================================================
// 函数声明
//========================================================================
void test_servo_center(void);
void test_static_balance(void);
void test_slow_forward(void);
void test_leg_adjust(void);
void test_full_control(void);
void test_servo_sweep(void);
void test_leg_asymmetric(void);
void emergency_stop(void);
void switch_test_stage(TestStage stage);
void safety_check(void);
void test_jump(void); // 跳跃测试函数声明
// ⭐⭐⭐ 新增的测试函数声明 ⭐⭐⭐
void test_servo_individual(void);
void test_imu_stream(void); // ⭐ 新增：函数声明
void test_motor_forward(void);
void test_motor_backward(void);

#endif
