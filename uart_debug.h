/******************************************************************************
 * @file:    uart_debug.h
 * @brief:   串口调试头文件
 ******************************************************************************/

#ifndef _UART_DEBUG_H_
#define _UART_DEBUG_H_

#include "zf_common_headfile.h"

//========================================================================
// 函数声明
//========================================================================
void uart_debug_init(void);
void uart_debug_process(void);
void uart_send_wave(float data1, float data2, float data3, float data4);
void uart_print_status(void);
void uart_print_params(void);        // ⭐ 新增
void uart_modify_pid_params(void);
void uart_modify_lqr_params(void);
void debug_uart_rx_handler(void);
#endif
