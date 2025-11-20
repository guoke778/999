/******************************************************************************
 * @file:    pid_controller.h
 * @brief:   PID控制器头文件
 ******************************************************************************/

#ifndef _PID_CONTROLLER_H_
#define _PID_CONTROLLER_H_

#include "zf_common_headfile.h"
#include "control_params.h"

//========================================================================
// 函数声明
//========================================================================
float speed_pid_control(float speed_current, float speed_desired);
void speed_pid_reset(void);  // ⭐ 添加这行

#endif
