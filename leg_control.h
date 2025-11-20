/******************************************************************************
 * @file:    leg_control.h
 * @brief:   腿部控制接口（最终版 - 带自动标定）
 ******************************************************************************/

#ifndef _LEG_CONTROL_H_
#define _LEG_CONTROL_H_

#include "zf_common_headfile.h"
#include "control_params.h"

// 舵机ID枚举
typedef enum {
    SERVO_LEFT_HIP_ID,
    SERVO_LEFT_KNEE_ID,
    SERVO_RIGHT_HIP_ID,
    SERVO_RIGHT_KNEE_ID,
} ServoID;

// 函数声明
void servo_init(void);
void servo_set_angle(ServoID servo_id, float angle_deg);
void servo_set_pulse(ServoID servo_id, uint16_t pulse_width);
void servo_center_all(void);

void leg_control_update(float L_left_desired, float L_right_desired,
                        float L_left_current, float L_right_current);
void leg_control_get_last_cmd_rad(float* angles);

#endif /* _LEG_CONTROL_H_ */
