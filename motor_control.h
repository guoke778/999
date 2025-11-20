/******************************************************************************
 * @file:    motor_control.h
 * @brief:   电机控制头文件（CYT2BL3 串口版本）
 * @author:  LicYe123
 * @date:    2025-10-01
 ******************************************************************************/

#ifndef _MOTOR_CONTROL_H_
#define _MOTOR_CONTROL_H_

#include "zf_common_headfile.h"

//========================================================================
// 电机ID枚举
//========================================================================
typedef enum {
    MOTOR_LEFT = 0,
    MOTOR_RIGHT = 1
} MotorID;

//========================================================================
// CYT2BL3 通讯结构体
//========================================================================
typedef struct {
    uint8 send_data_buffer[7];          // 发送缓冲区
    uint8 receive_data_buffer[7];       // 接收缓冲区
    uint8 receive_data_count;           // 接收计数
    uint8 sum_check_data;               // 校验和
    int16 receive_left_speed_data;      // 左电机速度（编码器计数/10ms）
    int16 receive_right_speed_data;     // 右电机速度（编码器计数/10ms）
} CYT2BL3_Struct;

//========================================================================
// 全局变量
//========================================================================
extern CYT2BL3_Struct motor_driver;

//========================================================================
// 函数声明
//========================================================================
void motor_init(void);
void motor_set_torque(MotorID motor_id, float torque);
void motor_set_duty(int16 left_duty, int16 right_duty);
float motor_get_speed(MotorID motor_id);
void motor_uart_callback(void);
void motor_stop_all(void);
void motor_request_speed(void);  // ⭐ 新增：请求速度反馈

#endif
