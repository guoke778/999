/******************************************************************************
 * @file:    kalman_filter.h
 * @brief:   一维卡尔曼滤波器头文件
 * @author:  LicYe123
 * @date:    2025-01-10
 ******************************************************************************/

#ifndef _KALMAN_FILTER_H_
#define _KALMAN_FILTER_H_

//========================================================================
// 卡尔曼滤波器结构体
//========================================================================
typedef struct {
    float Q_angle;      // 过程噪声协方差
    float Q_gyro;       // 陀螺仪噪声协方差
    float R_measure;    // 测量噪声协方差

    float angle;        // 估计角度
    float bias;         // 陀螺仪零偏估计
    float rate;         // 角速度

    float P[2][2];      // 协方差矩阵
} KalmanFilter;

//========================================================================
// 函数声明
//========================================================================

/**
 * @brief  卡尔曼滤波器初始化
 * @param  kf: 滤波器结构体指针
 * @param  Q_angle: 过程噪声（建议0.001）
 * @param  Q_gyro: 陀螺仪噪声（建议0.003）
 * @param  R_measure: 测量噪声（建议0.03）
 * @retval None
 */
void kalman_init(KalmanFilter *kf, float Q_angle, float Q_gyro, float R_measure);

/**
 * @brief  卡尔曼滤波更新
 * @param  kf: 滤波器结构体指针
 * @param  gyro_rate: 陀螺仪测量值 (rad/s)
 * @param  accel_angle: 加速度计计算的角度 (rad)
 * @param  dt: 时间步长 (s)
 * @retval 融合后的角度 (rad)
 */
float kalman_update(KalmanFilter *kf, float gyro_rate, float accel_angle, float dt);

#endif

