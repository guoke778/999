/******************************************************************************
 * @file:    imu_process.c
 * @brief:   IMU数据处理 - (V2.1 - 升级为二阶巴特沃斯滤波器)
 * @author:  guoke778 (Upgraded by Gemini)
 * @date:    2025-10-08
 * @version: 2.1
 ******************************************************************************/

#include "imu_process.h"
#include "kalman_filter.h"
#include "common_macros.h"
#include <math.h>
#include "zf_common_headfile.h"


#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

// 假设IMU配置为2000dps量程 (16.4 LSB/dps) 和 8g量程 (4096 LSB/g)
// 请根据你的 zf_device_imu660ra.h 文件进行核对
#define GYRO_RAW_TO_RAD_S   ((1.0f / 16.4f) * (float)M_PI / 180.0f)
#define ACC_RAW_TO_M_S2     ((1.0f / 4096.0f) * 9.81f)

Attitude attitude = {0};
static KalmanFilter kf_pitch;
static KalmanFilter kf_roll;
static float gyro_bias[3] = {0};
static const float ROLL_OFFSET_RAD = 0.075f;
// ========================================================================
// ⭐⭐⭐ 改进点：二阶巴特沃斯低通滤波器定义 ⭐⭐⭐
// 优点: 相比一阶低通滤波器，二阶巴特沃斯滤波器提供了更陡峭的滚降特性，
//      能够在不引入明显相位延迟的情况下，更有效地滤除高频噪声。
// ========================================================================
typedef struct {
    float b0, b1, b2, a1, a2; // 滤波器系数
    float x[3]; // 输入历史值 x[0] = x[n], x[1] = x[n-1], x[2] = x[n-2]
    float y[3]; // 输出历史值 y[0] = y[n], y[1] = y[n-1], y[2] = y[n-2]
} Butterworth2ndOrderFilter;

static Butterworth2ndOrderFilter z_accel_filter;

/**
 * @brief  二阶巴特沃斯滤波器更新函数
 * @param  f: 滤波器状态结构体指针
 * @param  input: 当前的输入采样值
 * @return 滤波后的输出值
 */
static float butterworth_filter_update(Butterworth2ndOrderFilter* f, float input) {
    // 1. 更新历史输入值，将旧数据向后移动
    f->x[2] = f->x[1];
    f->x[1] = f->x[0];
    f->x[0] = input;

    // 2. 应用差分方程计算新的输出值
    // y[n] = b0*x[n] + b1*x[n-1] + b2*x[n-2] - a1*y[n-1] - a2*y[n-2]
    float new_y = f->b0 * f->x[0] + f->b1 * f->x[1] + f->b2 * f->x[2] -
                  f->a1 * f->y[1] - f->a2 * f->y[2];

    // 3. 更新历史输出值
    f->y[2] = f->y[1];
    f->y[1] = new_y;

    return new_y;
}

void imu_init(void) {
    if(imu660ra_init()) {
        printf("\n\n!!! FATAL: IMU660RA INIT FAILED !!!\n\n");
        while(1);
    }
    kalman_init(&kf_pitch, 0.001f, 0.003f, 0.03f);
    kalman_init(&kf_roll,  0.001f, 0.003f, 0.03f);

    // ⭐ 改进：初始化二阶巴特沃斯滤波器
    // 这些系数是为 1kHz 采样率和约 10Hz 截止频率设计的。
    // 你可以使用MATLAB `[b, a] = butter(2, 10/(1000/2))` 指令生成不同截止频率的系数。
    z_accel_filter.b0 = 0.000962f;
    z_accel_filter.b1 = 0.001924f;
    z_accel_filter.b2 = 0.000962f;
    z_accel_filter.a1 = -1.9577f;
    z_accel_filter.a2 = 0.9616f;
    // 清零历史数据
    for(int i=0; i<3; ++i) {
        z_accel_filter.x[i] = 0.0f;
        z_accel_filter.y[i] = 0.0f;
    }


    system_delay_ms(100);
    printf("IMU initialized (IMU660RA)\n");
}

void imu_calibrate(void) {
    printf("IMU calibrating... Keep still!\n");
    float gyro_sum_rad_s[3] = {0};
    const int samples = 500;
    const int delay_per_sample_ms = 10;
    for (int i = 0; i < 10; i++) {
        imu660ra_get_gyro();
        system_delay_ms(10);
    }
    for (int i = 0; i < samples; i++) {
        imu660ra_get_gyro();
        gyro_sum_rad_s[0] += (float)imu660ra_gyro_x * GYRO_RAW_TO_RAD_S;
        gyro_sum_rad_s[1] += (float)imu660ra_gyro_y * GYRO_RAW_TO_RAD_S;
        gyro_sum_rad_s[2] += (float)imu660ra_gyro_z * GYRO_RAW_TO_RAD_S;
        system_delay_ms(delay_per_sample_ms);
    }
    gyro_bias[0] = gyro_sum_rad_s[0] / samples;
    gyro_bias[1] = gyro_sum_rad_s[1] / samples;
    gyro_bias[2] = gyro_sum_rad_s[2] / samples;
    printf("IMU calibration completed\n");
    printf("  Gyro bias: [%.4f, %.4f, %.4f] rad/s\n", gyro_bias[0], gyro_bias[1], gyro_bias[2]);
    if (fabsf(gyro_bias[0]) > 0.1f || fabsf(gyro_bias[1]) > 0.1f || fabsf(gyro_bias[2]) > 0.1f) {
        printf("  WARNING: Gyro bias seems a bit high. Was the robot perfectly still?\n");
    } else {
        printf("  Gyro bias is normal. OK.\n");
    }
}

void imu_update(void) {
    // 1. 获取原始数据
    imu660ra_get_acc();
    imu660ra_get_gyro();

    // 2. 转换为物理单位并进行零偏补偿
    float acc_x = (float)imu660ra_acc_x * ACC_RAW_TO_M_S2;
    float acc_y = (float)imu660ra_acc_y * ACC_RAW_TO_M_S2;
    float acc_z = (float)imu660ra_acc_z * ACC_RAW_TO_M_S2;

    float gyro_x = (float)imu660ra_gyro_x * GYRO_RAW_TO_RAD_S - gyro_bias[0];
    float gyro_y = (float)imu660ra_gyro_y * GYRO_RAW_TO_RAD_S - gyro_bias[1];
    float gyro_z = (float)imu660ra_gyro_z * GYRO_RAW_TO_RAD_S - gyro_bias[2];

//   3. 使用加速度计计算初始姿态角
    float acc_pitch = atan2f(acc_x, sqrtf(acc_y*acc_y + acc_z*acc_z));
    float acc_roll  = atan2f(acc_y, sqrtf(acc_x*acc_x + acc_z*acc_z));

//    float acc_roll  = atan2f(acc_y, acc_z);
//    float acc_pitch = atan2f(-acc_x, sqrtf(acc_y * acc_y + acc_z * acc_z));

//    // 4. 卡尔曼滤波融合
    attitude.roll  = kalman_update(&kf_roll,  gyro_x, acc_roll,  IMU_DT);
    attitude.pitch = kalman_update(&kf_pitch, gyro_y, acc_pitch, IMU_DT);

    // 5. 更新角速度和航向角
    attitude.pitch_dot = gyro_y;
    attitude.roll_dot  = gyro_x;
    attitude.yaw_dot   = gyro_z;
    attitude.yaw += gyro_z * IMU_DT;

    // 航向角缠绕处理
    if (attitude.yaw > (float)M_PI)  attitude.yaw -= 2.0f*(float)M_PI;
    if (attitude.yaw < -(float)M_PI) attitude.yaw += 2.0f*(float)M_PI;

    // 6. 计算并存储垂直线性加速度
    const float g = 9.81f;
    float cp = cosf(attitude.pitch);
    float cr = cosf(attitude.roll);

    // a. 估算世界坐标系下的重力在机体Z轴上的投影
    float g_projection_on_z = g * cp * cr;

    // b. 从机体Z轴的加速度读数中减去重力投影，得到线性加速度
    float a_z_lin_raw = acc_z - g_projection_on_z;

    // c. 存储原始（未滤波）的线性加速度，用于冲击检测
    attitude.z_accel_raw = a_z_lin_raw;

    // d. ⭐ 改进：使用二阶巴特沃斯滤波器对线性加速度进行平滑处理
    butterworth_filter_update(&z_accel_filter, a_z_lin_raw);

}


void imu_get_angles(float *pitch, float *pitch_dot, float *roll, float *yaw) {
//    if (pitch)     *pitch = attitude.pitch;
//    if (pitch_dot) *pitch_dot = attitude.pitch_dot;
//    if (roll)      *roll = attitude.roll;
//    if (yaw)       *yaw = attitude.yaw;
    // 文件: imu_process.c

        // 1. 交换：外部请求 pitch，我们给它内部算出的 roll 值（对应IMU物理X轴）。
    // 1. Pitch 处理 (交换)
        if (pitch) {
            *pitch = attitude.roll;
        }
        if (pitch_dot) {
            *pitch_dot = attitude.roll_dot;
        }

        // 2. Roll 处理 (交换、反向、减去偏移)
        if (roll) {
            // 先交换和反向，得到修正前的 roll 值
            float current_roll = -attitude.pitch;
            // 从修正前的 roll 值中减去静态偏移量
            *roll = current_roll + ROLL_OFFSET_RAD;
        }

        // 3. Yaw 保持不变
        if (yaw) {
            *yaw = attitude.yaw;
        }

}

void imu_get_raw_data(float acc[3], float gyro[3]) {
    if (acc) {
        acc[0] = (float)imu660ra_acc_x * ACC_RAW_TO_M_S2;
        acc[1] = (float)imu660ra_acc_y * ACC_RAW_TO_M_S2;
        acc[2] = (float)imu660ra_acc_z * ACC_RAW_TO_M_S2;
    }
    if (gyro) {
        gyro[0] = (float)imu660ra_gyro_x * GYRO_RAW_TO_RAD_S - gyro_bias[0];
        gyro[1] = (float)imu660ra_gyro_y * GYRO_RAW_TO_RAD_S - gyro_bias[1];
        gyro[2] = (float)imu660ra_gyro_z * GYRO_RAW_TO_RAD_S - gyro_bias[2];
    }
}

// ⭐ 返回滤波后的平滑值
float imu_get_vertical_accel(void) {
    // y[1] 是滤波器的最新稳定输出
    return z_accel_filter.y[1];
}

// ⭐ 返回原始的、未经滤波的瞬时加速度值
float imu_get_vertical_accel_raw(void) {
    return attitude.z_accel_raw;
}
