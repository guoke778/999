/*********************************************************************************************************************
 * @file:    isr.c
 * @brief:   中断服务函数实现 - 合并重构版
 * @author:  guoke778 (Merged with architecture refactoring)
 * @date:    2025-10-06
 * @version: 8.1 (Merged version)
 ********************************************************************************************************************/

#include "zf_common_headfile.h"
#include "isr_config.h"
#include "isr.h"
#include "test_modules.h"
#include "motor_control.h"
#include "leg_control.h"
#include "imu_process.h"
#include "state_estimator.h"
#include "integrated_controller.h"
#include "decision_interface.h"
#include "uart_debug.h"

// ========================================================================
// 全局变量声明 (Global Variable Declarations)
// 变量的实体在 cpu0_main.c 中定义
// ========================================================================

// isr.c 负责定义和更新这些中断内变量
volatile uint32_t system_time_ms = 0;
volatile uint8_t g_control_loop_flag = 0;

// ========================================================================
// 定时器中断（核心控制循环触发器，1000Hz）
// ========================================================================
IFX_INTERRUPT(cc60_pit_ch0_isr, 0, CCU6_0_CH0_ISR_PRIORITY)
{
    // 允许中断嵌套，确保高优先级中断可以响应
    interrupt_global_enable(0);

    // 清除中断标志
    pit_clear_flag(CCU60_CH0);

    // 1. 系统时间基准
    system_time_ms++;

    // 2. ⭐ 核心：置位控制循环标志，通知主循环执行控制算法
    g_control_loop_flag = 1;

    // 3. 驱动层数据请求 (非常快速，可以保留在ISR中)
    motor_request_speed();
    imu_update();

    // 重新屏蔽中断，安全退出
    interrupt_global_enable(1);
}

// ========================================================================
// 调试串口 UART0 接收中断
// ========================================================================
IFX_INTERRUPT(uart0_rx_isr, 0, UART0_RX_INT_PRIO)
{
    // 调用调试处理函数，该函数内部应快速将数据存入FIFO
    debug_uart_rx_handler();
}

// ========================================================================
// 电机驱动串口 UART3 接收中断
// ========================================================================
IFX_INTERRUPT(uart3_rx_isr, 0, UART3_RX_INT_PRIO)
{
    // 调用电机驱动板的回调函数，该函数也应快速处理数据
    motor_uart_callback();
}

// ========================================================================
// 其他中断服务函数
// ========================================================================
IFX_INTERRUPT(cc60_pit_ch1_isr, 0, CCU6_0_CH1_ISR_PRIORITY)
{
    interrupt_global_enable(0);
    pit_clear_flag(CCU60_CH1);
    interrupt_global_enable(1);
}

IFX_INTERRUPT(cc61_pit_ch0_isr, 0, CCU6_1_CH0_ISR_PRIORITY)
{
    interrupt_global_enable(0);
    pit_clear_flag(CCU61_CH0);
    interrupt_global_enable(1);
}

IFX_INTERRUPT(cc61_pit_ch1_isr, 0, CCU6_1_CH1_ISR_PRIORITY)
{
    interrupt_global_enable(0);
    pit_clear_flag(CCU61_CH1);
    interrupt_global_enable(1);
}

IFX_INTERRUPT(exti_ch0_ch4_isr, 0, EXTI_CH0_CH4_INT_PRIO)
{
    interrupt_global_enable(0);
    if(exti_flag_get(ERU_CH0_REQ0_P15_4)) {
        exti_flag_clear(ERU_CH0_REQ0_P15_4);
    }
    if(exti_flag_get(ERU_CH4_REQ13_P15_5)) {
        exti_flag_clear(ERU_CH4_REQ13_P15_5);
    }
    interrupt_global_enable(1);
}

IFX_INTERRUPT(exti_ch1_ch5_isr, 0, EXTI_CH1_CH5_INT_PRIO)
{
    interrupt_global_enable(0);
    if(exti_flag_get(ERU_CH1_REQ10_P14_3)) {
        exti_flag_clear(ERU_CH1_REQ10_P14_3);
        tof_module_exti_handler();
    }
    if(exti_flag_get(ERU_CH5_REQ1_P15_8)) {
        exti_flag_clear(ERU_CH5_REQ1_P15_8);
    }
    interrupt_global_enable(1);
}

IFX_INTERRUPT(exti_ch3_ch7_isr, 0, EXTI_CH3_CH7_INT_PRIO)
{
    interrupt_global_enable(0);
    if(exti_flag_get(ERU_CH3_REQ6_P02_0)) {
        exti_flag_clear(ERU_CH3_REQ6_P02_0);
        camera_vsync_handler();
    }
    if(exti_flag_get(ERU_CH7_REQ16_P15_1)) {
        exti_flag_clear(ERU_CH7_REQ16_P15_1);
    }
    interrupt_global_enable(1);
}

IFX_INTERRUPT(dma_ch5_isr, 0, DMA_INT_PRIO)
{
    interrupt_global_enable(0);
    camera_dma_handler();
    interrupt_global_enable(1);
}

IFX_INTERRUPT(uart0_tx_isr, 0, UART0_TX_INT_PRIO)
{
    interrupt_global_enable(0);
    IfxAsclin_Asc_isrTransmit(&uart0_handle);
    interrupt_global_enable(1);
}

IFX_INTERRUPT(uart0_er_isr, 0, UART0_ER_INT_PRIO)
{
    interrupt_global_enable(0);
    IfxAsclin_Asc_isrError(&uart0_handle);
    interrupt_global_enable(1);
}

IFX_INTERRUPT(uart1_tx_isr, 0, UART1_TX_INT_PRIO)
{
    interrupt_global_enable(0);
    IfxAsclin_Asc_isrTransmit(&uart1_handle);
    interrupt_global_enable(1);
}

IFX_INTERRUPT(uart1_rx_isr, 0, UART1_RX_INT_PRIO)
{
    interrupt_global_enable(0);
    camera_uart_handler();
    interrupt_global_enable(1);
}

IFX_INTERRUPT(uart1_er_isr, 0, UART1_ER_INT_PRIO)
{
    interrupt_global_enable(0);
    IfxAsclin_Asc_isrError(&uart1_handle);
    interrupt_global_enable(1);
}

IFX_INTERRUPT(uart2_tx_isr, 0, UART2_TX_INT_PRIO)
{
    interrupt_global_enable(0);
    IfxAsclin_Asc_isrTransmit(&uart2_handle);
    interrupt_global_enable(1);
}

IFX_INTERRUPT(uart2_rx_isr, 0, UART2_RX_INT_PRIO)
{
    interrupt_global_enable(0);
    wireless_module_uart_handler();
    interrupt_global_enable(1);
}

IFX_INTERRUPT(uart2_er_isr, 0, UART2_ER_INT_PRIO)
{
    interrupt_global_enable(0);
    IfxAsclin_Asc_isrError(&uart2_handle);
    interrupt_global_enable(1);
}

IFX_INTERRUPT(uart3_tx_isr, 0, UART3_TX_INT_PRIO)
{
    interrupt_global_enable(0);
    IfxAsclin_Asc_isrTransmit(&uart3_handle);
    interrupt_global_enable(1);
}

IFX_INTERRUPT(uart3_er_isr, 0, UART3_ER_INT_PRIO)
{
    interrupt_global_enable(0);
    IfxAsclin_Asc_isrError(&uart3_handle);
    interrupt_global_enable(1);
}
