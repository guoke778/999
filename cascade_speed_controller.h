/******************************************************************************
 * @file:    cascade_speed_controller.h
 * @brief:   串级PID速度控制器头文件
 * @author:  LicYe123
 * @date:    2025-01-10
 ******************************************************************************/

#ifndef _CASCADE_SPEED_CONTROLLER_H_
#define _CASCADE_SPEED_CONTROLLER_H_

#include "zf_common_headfile.h"

//========================================================================
// 函数声明
//========================================================================

/**
 * @brief  串级速度控制器（外环PI）
 * @param  speed_current: 当前速度 (m/s)
 * @param  speed_desired: 目标速度 (m/s)
 * @retval 目标俯仰角指令 (rad)
 * @note   外环：速度误差 → 俯仰角指令
 *         内环：LQR控制器（在调用处实现）
 */
float cascade_speed_control(float speed_current, float speed_desired);

/**
 * @brief  复位积分项
 * @retval None
 * @note   切换阶段或紧急停止时调用
 */
void cascade_speed_reset(void);

/**
 * @brief  在线调参
 * @param  Kp: 比例增益
 * @param  Ki: 积分增益
 * @param  max_pitch: 最大俯仰角指令 (rad)
 * @retval None
 */
void cascade_speed_set_params(float Kp, float Ki, float max_pitch);

#endif
