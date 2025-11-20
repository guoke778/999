/******************************************************************************
 * @file:    isr.h
 * @brief:   中断服务函数声明
 ******************************************************************************/

#ifndef _ISR_H_
#define _ISR_H_

#include "zf_common_headfile.h"
#include "integrated_controller.h" // For StateVector, DesiredValues, etc.
#include "test_modules.h"        // For TestStage

//========================================================================
// 全局变量声明（extern）
// 使用 'extern' 关键字声明这些变量是在其他文件中定义的.
//========================================================================
extern StateVector g_state_vector;
extern DesiredValues g_desired_values;
extern ControlOutput g_control_output;
extern TestStage current_test_stage;

// 这两个变量在 isr.c 中定义，因此也需要 extern 声明以供他处使用
extern volatile uint32_t system_time_ms;
extern volatile uint8_t g_control_loop_flag;

//========================================================================
// 函数声明
//========================================================================
void watchdog_check(void);

#endif /* _ISR_H_ */
