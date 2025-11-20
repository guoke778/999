/******************************************************************************
 * @file:    integrated_controller.h
 * @brief:   完整控制器头文件
 ******************************************************************************/

#ifndef _INTEGRATED_CONTROLLER_H_
#define _INTEGRATED_CONTROLLER_H_

#include "zf_common_headfile.h"

//========================================================================
// 状态向量结构体（12维）
//========================================================================
typedef struct {
    float theta_L;       // 左轮角度 (rad)
    float theta_dot_L;   // 左轮角速度 (rad/s)
    float theta_R;       // 右轮角度 (rad)
    float theta_dot_R;   // 右轮角速度 (rad/s)
    float x_b;           // 车体位置 (m)
    float x_b_dot;       // 车体速度 (m/s)
    float phi;           // 俯仰角 (rad)
    float phi_dot;       // 俯仰角速度 (rad/s)
    float psi;           // 航向角 (rad)
    float psi_dot;       // 航向角速度 (rad/s)
    float L0_L;          // 左腿长度 (m)
    float L0_R;          // 右腿长度 (m)
    float roll;          // ✅ 横滚角 (rad) - 新增，以统一数据结构
} StateVector;

//========================================================================
// 控制输出结构体
//========================================================================
typedef struct {
    float T_left;        // 左轮力矩 (Nm)
    float T_right;       // 右轮力矩 (Nm)
    float Tp_left;       // 左髋关节力矩 (Nm)
    float Tp_right;      // 右髋关节力矩 (Nm)
    float F_left;        // 左腿虚拟力 (N)
    float F_right;       // 右腿虚拟力 (N)
} ControlOutput;

//========================================================================
// 期望值结构体
//========================================================================
typedef struct {
    float x_b_d;         // 期望位置 (m)
    float x_b_dot_d;     // 期望速度 (m/s)
    float psi_d;         // 期望航向角 (rad)
    float psi_dot_d;     // 期望航向角速度 (rad/s)
    float L0_left_d;     // 期望左腿长度 (m)
    float L0_right_d;    // 期望右腿长度 (m)
    float gamma_d;       // 期望横滚角 (rad)
    float pitch_d;
} DesiredValues;

//========================================================================
// 函数声明
//========================================================================
void integrated_controller(StateVector *state,
                          DesiredValues *desired,
                          ControlOutput *output);

// 初始化函数
void state_vector_init(StateVector *state);
void desired_values_init(DesiredValues *desired);

// ⭐ 新增功能
void integrated_controller_reset(void);
void integrated_controller_print_status(StateVector *state,
                                       DesiredValues *desired,
                                       ControlOutput *output);
uint8_t integrated_controller_safety_check(StateVector *state);
#endif
