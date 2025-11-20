/******************************************************************************
 * @file:    kalman_filter.c
 * @brief:   Ò»Î¬¿¨¶ûÂüÂË²¨Æ÷ÊµÏÖ
 * @author:  LicYe123
 * @date:    2025-01-10
 ******************************************************************************/

#include "kalman_filter.h"

//========================================================================
// ¿¨¶ûÂüÂË²¨Æ÷³õÊ¼»¯
//========================================================================
void kalman_init(KalmanFilter *kf, float Q_angle, float Q_gyro, float R_measure) {
    kf->Q_angle = Q_angle;
    kf->Q_gyro = Q_gyro;
    kf->R_measure = R_measure;

    kf->angle = 0.0f;
    kf->bias = 0.0f;
    kf->rate = 0.0f;

    kf->P[0][0] = 0.0f;
    kf->P[0][1] = 0.0f;
    kf->P[1][0] = 0.0f;
    kf->P[1][1] = 0.0f;
}

//========================================================================
// ¿¨¶ûÂüÂË²¨¸üÐÂ
//========================================================================
float kalman_update(KalmanFilter *kf, float gyro_rate, float accel_angle, float dt) {
    // 1. Ô¤²â²½Öè
    kf->rate = gyro_rate - kf->bias;
    kf->angle += kf->rate * dt;

    // Ô¤²âÐ­·½²î
    kf->P[0][0] += dt * (dt * kf->P[1][1] - kf->P[0][1] - kf->P[1][0] + kf->Q_angle);
    kf->P[0][1] -= dt * kf->P[1][1];
    kf->P[1][0] -= dt * kf->P[1][1];
    kf->P[1][1] += kf->Q_gyro * dt;

    // 2. ¸üÐÂ²½Öè
    float S = kf->P[0][0] + kf->R_measure;
    float K[2];
    K[0] = kf->P[0][0] / S;
    K[1] = kf->P[1][0] / S;

    float y = accel_angle - kf->angle;

    kf->angle += K[0] * y;
    kf->bias += K[1] * y;

    float P00_temp = kf->P[0][0];
    float P01_temp = kf->P[0][1];

    kf->P[0][0] -= K[0] * P00_temp;
    kf->P[0][1] -= K[0] * P01_temp;
    kf->P[1][0] -= K[1] * P00_temp;
    kf->P[1][1] -= K[1] * P01_temp;

    return kf->angle;
}
