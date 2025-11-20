/******************************************************************************
 * @file:    motor_control.c
 * @brief:   电机控制实现 - 优化版
 ******************************************************************************/

#include "motor_control.h"
#include "control_params.h"
#include "common_macros.h"
#include "config.h"
#include "test_modules.h" // ⭐ 引入 test_modules.h 以调用 emergency_stop
//========================================================================
// 全局变量
//========================================================================
CYT2BL3_Struct motor_driver;
static float motor_speed[2] = {0.0f, 0.0f};
static int16 left_duty_cache = 0;
static int16 right_duty_cache = 0;

// ⭐ 预计算常量（性能优化）
static float wheel_circumference = 0.0f;

// ========================================================================
// CYT2BL3 串口接收回调函数 (⭐ 安全增强)
// ========================================================================
void motor_uart_callback(void) {
    uint8 receive_data;
    static uint8_t communication_error_counter = 0; // ⭐ 新增：错误计数器
    const uint8_t MAX_COMM_ERRORS = 10;             // ⭐ 新增：最大连续错误次数

    if(uart_query_byte(MOTOR_UART, &receive_data)) {
        if(receive_data == 0xA5 && motor_driver.receive_data_buffer[0] != 0xA5) {
            motor_driver.receive_data_count = 0;
        }

        motor_driver.receive_data_buffer[motor_driver.receive_data_count++] = receive_data;

        if(motor_driver.receive_data_count >= 7) {
            if(motor_driver.receive_data_buffer[0] == 0xA5) {
                motor_driver.sum_check_data = 0;
                for(int i = 0; i < 6; i++) {
                    motor_driver.sum_check_data += motor_driver.receive_data_buffer[i];
                }

                if(motor_driver.sum_check_data == motor_driver.receive_data_buffer[6]) {
                    // ✅ 校验成功，清零错误计数器
                    communication_error_counter = 0;

                    if(motor_driver.receive_data_buffer[1] == 0x02) {
                        // ... (速度解析逻辑保持不变) ...
                         motor_driver.receive_left_speed_data =
                            (int16)((motor_driver.receive_data_buffer[2] << 8) |
                                    motor_driver.receive_data_buffer[3]);

                        motor_driver.receive_right_speed_data =
                            (int16)((motor_driver.receive_data_buffer[4] << 8) |
                                    motor_driver.receive_data_buffer[5]);

                        float left_rps = (float)motor_driver.receive_left_speed_data / 60.0f;
                        float right_rps = (float)motor_driver.receive_right_speed_data / 60.0f;

                        motor_speed[MOTOR_LEFT] = left_rps * wheel_circumference;
                        motor_speed[MOTOR_RIGHT] = right_rps * wheel_circumference;
                    }
                    motor_driver.receive_data_count = 0;
                    memset(motor_driver.receive_data_buffer, 0, 7);
                } else {
                    // ❌ 校验失败
                    motor_driver.receive_data_count = 0;
                    memset(motor_driver.receive_data_buffer, 0, 7);

                    // ⭐ 增加错误计数，并检查是否触发安全停机
                    communication_error_counter++;
                    if (communication_error_counter > MAX_COMM_ERRORS) {
                        printf("\n\n!!! FATAL: Motor UART checksum failed %d times consecutively! EMERGENCY STOP !!!\n\n", MAX_COMM_ERRORS);
                        emergency_stop();
                        communication_error_counter = 0; // 停机后清零
                    }
                }
            } else {
                motor_driver.receive_data_count = 0;
                memset(motor_driver.receive_data_buffer, 0, 7);
            }
        }
    }
}

//========================================================================
// CYT2BL3 设置电机占空比
//========================================================================
void motor_set_duty(int16 left_duty, int16 right_duty) {
    left_duty = LIMIT(left_duty, -10000, 10000);
    right_duty = LIMIT(right_duty, -10000, 10000);

    motor_driver.send_data_buffer[0] = 0xA5;
    motor_driver.send_data_buffer[1] = 0x01;
    motor_driver.send_data_buffer[2] = (uint8)((left_duty & 0xFF00) >> 8);
    motor_driver.send_data_buffer[3] = (uint8)(left_duty & 0x00FF);
    motor_driver.send_data_buffer[4] = (uint8)((right_duty & 0xFF00) >> 8);
    motor_driver.send_data_buffer[5] = (uint8)(right_duty & 0x00FF);
    motor_driver.send_data_buffer[6] = 0;

    for(int i = 0; i < 6; i++) {
        motor_driver.send_data_buffer[6] += motor_driver.send_data_buffer[i];
    }

    uart_write_buffer(MOTOR_UART, motor_driver.send_data_buffer, 7);
}

//========================================================================
// 请求速度反馈
//========================================================================
void motor_request_speed(void) {
    motor_driver.send_data_buffer[0] = 0xA5;
    motor_driver.send_data_buffer[1] = 0x02;
    motor_driver.send_data_buffer[2] = 0x00;
    motor_driver.send_data_buffer[3] = 0x00;
    motor_driver.send_data_buffer[4] = 0x00;
    motor_driver.send_data_buffer[5] = 0x00;
    motor_driver.send_data_buffer[6] = 0xA7;

    uart_write_buffer(MOTOR_UART, motor_driver.send_data_buffer, 7);
}
//========================================================================
// 电机初始化
//========================================================================
void motor_init(void) {
    memset(motor_driver.send_data_buffer, 0, 7);
    memset(motor_driver.receive_data_buffer, 0, 7);
    motor_driver.receive_data_count = 0;
    motor_driver.sum_check_data = 0;
    motor_driver.receive_right_speed_data = 0;
    motor_driver.receive_left_speed_data = 0;

    left_duty_cache = 0;
    right_duty_cache = 0;

    // ⭐ 预计算轮周长（性能优化）
    wheel_circumference = 2.0f * PI * physics.R;

    // ✅ 正确的参数顺序：uart_init(UART, 波特率, TX, RX)
    uart_init(MOTOR_UART, MOTOR_BAUDRATE, MOTOR_TX_PIN, MOTOR_RX_PIN);
    uart_rx_interrupt(MOTOR_UART, 1);

    system_delay_ms(100);

    motor_set_duty(0, 0);
    system_delay_ms(10);
    motor_request_speed();

    printf("Motor control initialized (CYT2BL3 UART)\n");
    printf("  UART3, Baudrate: %d\n", MOTOR_BAUDRATE);
    printf("  TX: P15_6, RX: P15_7\n");
    printf("  Wheel circumference: %.3f m\n", wheel_circumference);
}

//========================================================================
// 设置电机力矩
//========================================================================
void motor_set_torque(MotorID motor_id, float torque) {
    torque = LIMIT(torque, -motor_params.max_torque, motor_params.max_torque);

    int16 duty = (int16)(torque / motor_params.max_torque * 10000.0f);

    if(motor_id == MOTOR_LEFT) {
        left_duty_cache = duty;
    } else {
        right_duty_cache = duty;
    }

    motor_set_duty(left_duty_cache, right_duty_cache);
}

//========================================================================
// 获取电机速度
//========================================================================
float motor_get_speed(MotorID motor_id) {
    return -motor_speed[motor_id];
}

//========================================================================
// 停止所有电机
//========================================================================
void motor_stop_all(void) {
    left_duty_cache = 0;
    right_duty_cache = 0;
    motor_set_duty(0, 0);
}
