/******************************************************************************
 * @file:    control_params.h
 * @brief:   控制参数头文件（修正版）
 * @author:  LicYe123
 * @date:    2025-01-10
 * @version: 3.1 (Fixed PID struct)
 ******************************************************************************/

#ifndef _CONTROL_PARAMS_H_
#define _CONTROL_PARAMS_H_

#include "zf_common_headfile.h"
#include "lqr_gain_schedule.h"
//========================================================================
// 物理参数结构体
//========================================================================
typedef struct {
    float M;            // 车体质量 (kg)
    float m_p;          // 单侧摆杆质量 (kg)
    float m_w;          // 单个轮子质量 (kg)
    float R;            // 轮半径 (m)
    float body_width;   // 车体宽度 (m)
    float l;            // 车体重心偏移 (m)

    float L0_nominal;   // 标称腿长 (m)
    float L0_min;       // 最短腿长 (m)
    float L0_max;       // 最长腿长 (m)

    float g;            // 重力加速度
    float dt;           // 时间步长

    float I_w;          // 轮子转动惯量
    float I_p_nominal;  // 摆杆转动惯量（标称）
    float I_M_x;        // 车体转动惯量
} PhysicalParams;

typedef struct {
    // 标称姿态下，四个舵机的ADC原始读数
    uint16_t adc_raw_lh_nominal;
    uint16_t adc_raw_lk_nominal;
    uint16_t adc_raw_rh_nominal;
    uint16_t adc_raw_rk_nominal;

    // 标称姿态下，四个舵机的理论角度（弧度）
    float    angle_rad_lh_nominal;
    float    angle_rad_lk_nominal;
    float    angle_rad_rh_nominal;
    float    angle_rad_rk_nominal;

} ServoCalibrationData;
//========================================================================
// LQR参数结构体
//========================================================================
typedef struct {
    float K[2][6];      // LQR增益矩阵
    float Q_diag[6];    // Q矩阵对角元素
    float R_diag[2];    // R矩阵对角元素
} LQR_Params;

//========================================================================
// ⭐ PID参数结构体（修正版 - 添加积分限幅）
//========================================================================
typedef struct {
    float Kp;
    float Ki;
    float Kd;
    float integral;
    float last_error;
    float output_max;
    float output_min;
    float integral_max;  // ⭐ 添加：积分上限
    float integral_min;  // ⭐ 添加：积分下限
} PID_Params;

typedef struct {
    float Kp;
    float Kd;
    float output_max;
    float output_min;
} PD_Params;

typedef struct {
    PID_Params left;
    PID_Params right;
} LegPID_Params;

//========================================================================
// 执行器参数结构体
//========================================================================
typedef struct {
    uint16_t center_pulse;
    uint16_t min_pulse;
    uint16_t max_pulse;
    float max_angle;
} ServoParams;

typedef struct {
    uint16_t max_duty;
    float max_torque;
    uint16_t encoder_ppr;
} MotorParams;

//========================================================================
// 安全保护参数结构体
//========================================================================
typedef struct {
    float max_pitch_angle;
    float max_roll_angle;
    float max_speed;
    float max_torque;
} SafetyParams;

//========================================================================
// 全局参数声明
//========================================================================
extern PhysicalParams physics;
extern LQR_Params lqr_params;
extern PID_Params speed_pid;
extern PD_Params steer_pd;
extern PD_Params coord_pd;
extern LegPID_Params leg_pid;
extern float K_gamma;
extern ServoParams servo_params;
extern MotorParams motor_params;
extern SafetyParams safety;
extern ServoCalibrationData g_servo_calib_data;
//========================================================================
// 函数声明
//========================================================================
void control_params_init(void);
void lqr_gain_calculate(float L0_current, float K_out[2][6]);
void print_all_params(void);

// 在线调参
void param_adjust_lqr_k04(float delta);
void param_adjust_lqr_k05(float delta);
void param_adjust_speed_kp(float delta);
void param_adjust_leg_kp(float delta);

// 系统线性化函数
void linearize_system(float L0, float A[6][6], float B[6][2], PhysicalParams* p);

#endif /* _CONTROL_PARAMS_H_ */
