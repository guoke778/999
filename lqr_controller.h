/******************************************************************************
 * @file:    lqr_controller.h
 * @brief:   LQR控制器头文件
 ******************************************************************************/

#ifndef _LQR_CONTROLLER_H_
#define _LQR_CONTROLLER_H_

#include "zf_common_headfile.h"

//========================================================================
// 函数声明
//========================================================================
void lqr_controller(float x_current[6], float x_desired[6],
                    float L0_current,
                    float *T_output, float *Tp_output);

#endif
