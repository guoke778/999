/******************************************************************************
 * @file:    uart_debug.c
 * @brief:   串口调试实现 - (v2.0 - IRQ+FIFO 修正版)
 * @author:  guoke778 (Modified by Copilot)
 * @date:    2025-10-03
 ******************************************************************************/

#include "uart_debug.h"
#include "control_params.h"
#include "motor_control.h"
#include "imu_process.h"
#include "test_modules.h"
#include "cascade_speed_controller.h"
#include "lqr_gain_schedule.h"
#include "zf_driver_uart.h" // 确保包含
#include "zf_common_fifo.h" // ✅ 新增：包含FIFO头文件
#include "isr_config.h"     // ✅ 新增：包含中断配置

// ========================================================================
// ✅ 新增：FIFO 缓冲区定义
// ========================================================================
#define DEBUG_FIFO_SIZE 64
static uint8_t debug_uart_rx_buffer[DEBUG_FIFO_SIZE];
static fifo_struct debug_uart_fifo;

static uint8_t wave_output_enable = 0;

// ========================================================================
// ⚠️ 修改：初始化函数
// ========================================================================
void uart_debug_init(void) {
    // 初始化FIFO，用于缓存从串口中断接收到的数据
    fifo_init(&debug_uart_fifo, FIFO_DATA_8BIT, debug_uart_rx_buffer, DEBUG_FIFO_SIZE);

    // ✅ 关键修正：开启调试串口(UART_0)的接收中断
    // 这将使得硬件在收到数据时自动触发中断，而不是靠主循环轮询
    uart_rx_interrupt(DEBUG_UART_INDEX, 1);

    printf("\n=== UART Debug Tool Initialized (v2.0 - IRQ+FIFO) ===\n");
    printf("Available Commands:\n");
    printf("  h - Show this help\n");
    printf("  s - Print system status\n");
    printf("  w - Toggle wave output\n");
    printf("  r - Reset parameters\n");
    printf("  p - Print all parameters\n");
    printf("  k - Print LQR gains at current L0\n");
    printf("  0-6 - Switch test stage\n");
    printf("  +/- - Adjust cascade PID Kp\n");
    printf("=======================================================\n\n");
}

// ========================================================================
// ⚠️ 修改：处理函数，现在从FIFO读取数据
// ========================================================================
void uart_debug_process(void) {
    // 1. 定义一个临时的数组，用来接收从FIFO读出的数据
    uint8_t temp_rx_buffer[DEBUG_FIFO_SIZE];
    // 2. 定义一个变量，用来存储FIFO中的数据量
    uint32_t fifo_count = 0;

    // 3. 获取FIFO中当前有多少个字节的数据
    fifo_count = fifo_used(&debug_uart_fifo);

    // 4. 如果有数据
    if (fifo_count > 0)
    {
        // 5. ✅ 关键修正：调用fifo_read_buffer，将FIFO中所有(fifo_count个)数据读入temp_rx_buffer
        //    这个调用方式与官方例程完全一致，不会产生任何警告。
        fifo_read_buffer(&debug_uart_fifo, temp_rx_buffer, (uint32 *)&fifo_count, FIFO_READ_AND_CLEAN);

        // 6. 遍历我们刚刚读出的数据，逐个处理指令
        //    这可以处理用户快速连续输入多个指令的情况
        for (uint32_t i = 0; i < fifo_count; i++)
        {
            char cmd = (char)temp_rx_buffer[i];

            // --- 指令处理逻辑 (保持不变) ---
            switch(cmd) {
                case 'h': case 'H': uart_debug_init(); break;
                case 's': case 'S': uart_print_status(); break;
                case 'w': case 'W':
                    wave_output_enable = !wave_output_enable;
                    printf("Wave output: %s\n", wave_output_enable ? "ON" : "OFF");
                    break;
                case 'r': case 'R':
                    control_params_init();
                    printf("Parameters reset to default\n");
                    break;
                case 'p': case 'P': uart_print_params(); break;
                case 'k': case 'K': lqr_gain_print(physics.L0_nominal); break;
                case '+': {
                    float Kp = 0.15f + 0.01f;
                    cascade_speed_set_params(Kp, 0.05f, 0.3f);
                } break;
                case '-': {
                    float Kp = 0.15f - 0.01f;
                    if (Kp > 0.0f) {
                        cascade_speed_set_params(Kp, 0.05f, 0.3f);
                    }
                } break;
                // TEST_STAGE_INVALID            - 主函数测试阶段
                // TEST_STAGE_IDLE               - 空闲模式(电机停转+舵机归中)
                // TEST_STAGE_SERVO_CENTER       - 舵机归中测试
                // TEST_STAGE_STATIC_BALANCE     - 静态平衡测试
                // TEST_STAGE_SLOW_FORWARD       - 慢速前进测试
                // TEST_STAGE_LEG_ADJUST         - 腿部调整模式
                // TEST_STAGE_FULL_CONTROL       - 完全控制模式
                // TEST_STAGE_SERVO_SWEEP        - 舵机扫描测试
                // TEST_STAGE_LEG_ASYMMETRIC_TEST- 腿部不对称测试
                // TEST_STAGE_SERVO_INDIVIDUAL   - 单个舵机测试
                // TEST_STAGE_MOTOR_FORWARD      - 电机前进测试
                // TEST_STAGE_MOTOR_BACKWARD     - 电机后退测试
                // TEST_STAGE_JUMP               - 跳跃测试模式
                case '0': switch_test_stage(TEST_STAGE_IDLE); break;
                case '1': switch_test_stage(TEST_STAGE_SERVO_CENTER); break;
                case '2': switch_test_stage(TEST_STAGE_STATIC_BALANCE); break;
                case '3': switch_test_stage(TEST_STAGE_SLOW_FORWARD); break;
                case '4': switch_test_stage(TEST_STAGE_LEG_ADJUST); break;
                case '5': switch_test_stage(TEST_STAGE_FULL_CONTROL); break;
                case '6': switch_test_stage(TEST_STAGE_SERVO_SWEEP); break;
                case '7': switch_test_stage(TEST_STAGE_LEG_ASYMMETRIC_TEST); break;
                case '8': switch_test_stage(TEST_STAGE_SERVO_INDIVIDUAL); break;
                case '9': switch_test_stage(TEST_STAGE_JUMP); break;
                case 'A': switch_test_stage(TEST_STAGE_MOTOR_FORWARD); break;
                case 'B': switch_test_stage(TEST_STAGE_MOTOR_BACKWARD); break;
                case 'C': switch_test_stage(TEST_STAGE_IMU_STREAM); break;
                default:
                    printf("Unknown command: %c (press 'h' for help)\n", cmd);
                    break;
            }
        }
    }
}

// ========================================================================
// ✅ 新增：调试串口中断服务函数 (由中断向量调用)
// ========================================================================
/**
 * @brief 调试串口(UART_0)的实际中断处理函数。
 *        当硬件接收到数据时，此函数被调用，将数据存入FIFO。
 */
void debug_uart_rx_handler(void)
{
    uint8_t get_data;
    // 查询硬件接收寄存器
    if (uart_query_byte(DEBUG_UART_INDEX, &get_data))
    {
        // 将从硬件读到的数据安全地写入FIFO，以供主循环处理
        fifo_write_buffer(&debug_uart_fifo, &get_data, 1);
    }
}


// --- 以下函数保持不变 ---

void uart_send_wave(float data1, float data2, float data3, float data4) {
    if (!wave_output_enable) return;

    uint8_t buffer[20];
    buffer[0] = 0xAA;
    buffer[1] = 0xAA;
    buffer[2] = 0xF1;
    buffer[3] = 16;

    memcpy(&buffer[4], &data1, 4);
    memcpy(&buffer[8], &data2, 4);
    memcpy(&buffer[12], &data3, 4);
    memcpy(&buffer[16], &data4, 4);

    uart_write_buffer(UART_0, buffer, 20);
}

void uart_print_status(void) {
    printf("\n===========================================\n");
    printf("           System Status Report            \n");
    printf("===========================================\n\n");

    float pitch, pitch_dot, roll, yaw;
    imu_get_angles(&pitch, &pitch_dot, &roll, &yaw);

    printf("【IMU Data】\n");
    printf("  Pitch:     %.2f° (%.2f°/s)\n", pitch*57.3f, pitch_dot*57.3f);
    printf("  Roll:      %.2f°\n", roll*57.3f);
    printf("  Yaw:       %.2f°\n", yaw*57.3f);

    float left_speed = motor_get_speed(MOTOR_LEFT);
    float right_speed = motor_get_speed(MOTOR_RIGHT);

    printf("\n【Motor Data】\n");
    printf("  Left speed:  %.2f m/s\n", left_speed);
    printf("  Right speed: %.2f m/s\n", right_speed);
    printf("  Avg speed:   %.2f m/s\n", (left_speed+right_speed)/2.0f);

    printf("\n【Control Parameters】\n");
    printf("  LQR K[0][4]: %.2f\n", lqr_params.K[0][4]);
    printf("  PID Kp_leg:  %.1f\n", leg_pid.left.Kp);
    printf("  PID Ki_leg:  %.1f\n", leg_pid.left.Ki);

    printf("\n【Test Stage】\n");
    printf("  Current stage: %d\n", current_test_stage);
    switch(current_test_stage) {
        case TEST_STAGE_IDLE:               printf("  Stage name: IDLE\n"); break;
        case TEST_STAGE_SERVO_CENTER:       printf("  Stage name: Servo Center\n"); break;
        case TEST_STAGE_STATIC_BALANCE:     printf("  Stage name: Static Balance\n"); break;
        case TEST_STAGE_SLOW_FORWARD:       printf("  Stage name: Slow Forward\n"); break;
        case TEST_STAGE_LEG_ADJUST:         printf("  Stage name: Leg Adjust\n"); break;
        case TEST_STAGE_FULL_CONTROL:       printf("  Stage name: Full Control\n"); break;
        // ✅ 修正：补全所有case
        case TEST_STAGE_SERVO_SWEEP:        printf("  Stage name: Servo Sweep\n"); break;
        case TEST_STAGE_LEG_ASYMMETRIC_TEST:printf("  Stage name: Asymmetric Test\n"); break;
        case TEST_STAGE_SERVO_INDIVIDUAL:   printf("  Stage name: Servo Individual\n"); break;
        case TEST_STAGE_MOTOR_FORWARD:      printf("  Stage name: Motor Forward\n"); break;
        case TEST_STAGE_MOTOR_BACKWARD:     printf("  Stage name: Motor Backward\n"); break;
        default:                            printf("  Stage name: UNKNOWN STAGE\n"); break;
    }

    printf("\n===========================================\n\n");
}

void uart_print_params(void) {
    printf("\n=== All Adjustable Parameters ===\n\n");

    printf("【LQR Parameters】\n");
    printf("  K[0][0~5]: ");
    for (int j = 0; j < 6; j++) {
        printf("%.2f ", lqr_params.K[0][j]);
    }
    printf("\n  K[1][0~5]: ");
    for (int j = 0; j < 6; j++) {
        printf("%.2f ", lqr_params.K[1][j]);
    }
    printf("\n\n");

    printf("【PID Parameters】\n");
    printf("  Speed PID: Kp=%.1f, Ki=%.1f, Kd=%.1f\n",
           speed_pid.Kp, speed_pid.Ki, speed_pid.Kd);
    printf("  Leg PID:   Kp=%.1f, Ki=%.1f\n",
           leg_pid.left.Kp, leg_pid.left.Ki);
    printf("  Steer PD:  Kp=%.1f, Kd=%.1f\n",
           steer_pd.Kp, steer_pd.Kd);
    printf("  K_gamma:   %.1f\n", K_gamma);

    printf("\n=================================\n\n");
}

void uart_modify_pid_params(void) {
    printf("\n=== Modify PID Parameters ===\n");
    uart_print_params();
    printf("\n(Interactive input not implemented yet)\n");
    printf("Please modify values in config.h\n\n");
}

void uart_modify_lqr_params(void) {
    printf("\n=== Modify LQR Parameters ===\n");
    printf("Current K[0][4] (pitch gain): %.2f\n", lqr_params.K[0][4]);
    printf("Current K[0][5] (pitch_dot gain): %.2f\n", lqr_params.K[0][5]);
    printf("\n(Interactive input not implemented yet)\n");
    printf("Please modify values in config.h\n\n");
}
