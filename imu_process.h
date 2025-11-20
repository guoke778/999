/******************************************************************************
 * @file:    imu_process.h
 * @brief:   IMU数据处理模块 (V3.0 - 安装方向自适应 & 在线零偏校准)
 * @author:  guoke778 & Gemini
 * @date:    2025-10-08
 * @version: 3.0
 ******************************************************************************/

#ifndef _IMU_PROCESS_H_
#define _IMU_PROCESS_H_

#include "zf_common_headfile.h"

#define IMU_SAMPLE_FREQ    1000.0f
#define IMU_DT             0.001f

//==================================================================================
// ⭐⭐⭐ IMU 安装方向定义 (请根据实际情况修改) ⭐⭐⭐
//
// 定义IMU芯片丝印的XYZ轴分别对应到车体坐标系的哪个方向。
// 车体坐标系定义:
//   - X轴: 车头朝前为正
//   - Y轴: 车体向右为正
//   - Z轴: 垂直地面向下为正
//
// 示例:
// 如果你的IMU平放，丝印X轴朝前，Y轴朝右，Z轴朝下，则配置为:
// #define IMU_AXIS_X  AXIS_X
// #define IMU_SIGN_X  1
// #define IMU_AXIS_Y  AXIS_Y
// #define IMU_SIGN_Y  1
// #define IMU_AXIS_Z  AXIS_Z
// #define IMU_SIGN_Z  1
//
// 丝印X轴朝前, Y轴朝右
//#define IMU_AXIS_X  AXIS_Y
//#define IMU_SIGN_X  1
//#define IMU_AXIS_Y  AXIS_X
//#define IMU_SIGN_Y  -1
//#define IMU_AXIS_Z  AXIS_Z
//#define IMU_SIGN_Z  1
//  丝印X轴朝后, Y轴朝左
//#define IMU_AXIS_X  AXIS_X
//#define IMU_SIGN_X  -1
//#define IMU_AXIS_Y  AXIS_Y
//#define IMU_SIGN_Y  -1
//#define IMU_AXIS_Z  AXIS_Z
//#define IMU_SIGN_Z  1
//丝印Y轴朝后, X轴朝右
//#define IMU_AXIS_X  AXIS_Y
//#define IMU_SIGN_X  -1
//#define IMU_AXIS_Y  AXIS_X
//#define IMU_SIGN_Y  1
//#define IMU_AXIS_Z  AXIS_Z
//#define IMU_SIGN_Z  1
//==================================================================================
typedef enum {
    AXIS_X = 0,
    AXIS_Y = 1,
    AXIS_Z = 2
} IMU_AXIS;

// 车头(X+): IMU Y+   |   车右(Y+): IMU X+   |   车下(Z+): IMU Z-
//#define IMU_AXIS_X  AXIS_Y
//#define IMU_SIGN_X  1
//#define IMU_AXIS_Y  AXIS_X
//#define IMU_SIGN_Y  1
//#define IMU_AXIS_Z  AXIS_Z
//#define IMU_SIGN_Z  -1
#define IMU_AXIS_X  AXIS_Y
#define IMU_SIGN_X  1
#define IMU_AXIS_Y  AXIS_X
#define IMU_SIGN_Y  -1
#define IMU_AXIS_Z  AXIS_Z
#define IMU_SIGN_Z  1


// ---------------------------------------------------------------------------------


typedef struct {
    float pitch;
    float pitch_dot;
    float roll;
    float roll_dot;
    float yaw;
    float yaw_dot;
    float z_accel_raw; // 存储原始（未滤波）的垂直线性加速度
} Attitude;

extern Attitude attitude;

void imu_init(void);
void imu_update(void);
void imu_calibrate(void);
void imu_get_angles(float *pitch, float *pitch_dot, float *roll, float *yaw);
void imu_get_raw_data(float acc[3], float gyro[3]);
float imu_get_vertical_accel(void);
float imu_get_vertical_accel_raw(void);

#endif
