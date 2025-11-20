/******************************************************************************
 * @file:    state_estimator.h
 * @brief:   状态估计器（整合腿长、位置、地面接触估计）
 * @author:  guoke778
 * @date:    2025-10-02
 * @version: 1.0
 ******************************************************************************/

#ifndef _STATE_ESTIMATOR_H_
#define _STATE_ESTIMATOR_H_

#include "zf_common_headfile.h"
#include "integrated_controller.h"

//========================================================================
// 地面接触状态
//========================================================================
typedef struct {
    float F_left_est;           // 左腿支撑力估计 (N)
    float F_right_est;          // 右腿支撑力估计 (N)
    uint8_t is_left_touching;   // 左腿是否接地
    uint8_t is_right_touching;  // 右腿是否接地
    uint32_t last_touch_time_ms;// 上次接地时间
} GroundContactState;

//========================================================================
// 状态估计器配置
//========================================================================
typedef struct {
    float position_lpf_alpha;   // 位置低通滤波系数 (0~1)
    float leg_length_lpf_alpha; // 腿长低通滤波系数
    float force_lpf_alpha;      // 支撑力低通滤波系数
    float touch_force_threshold;// 接地力阈值 (N)
} EstimatorConfig;

// ⭐ 新增：舵机二阶响应模型
typedef struct {
    float position;      // 估计的当前角度 (rad)
    float velocity;      // 估计的当前角速度 (rad/s)
    float target;        // 目标指令角度 (rad)
    // --- 模型参数 (从实验数据辨识或初步估算) ---
    float wn;            // 自然频率 (rad/s) - 决定响应速度
    float zeta;          // 阻尼比 - 决定超调和振荡
} ServoModel;
//========================================================================
// 全局状态估计器实例
//========================================================================
extern GroundContactState ground_contact;
extern EstimatorConfig estimator_config;

//========================================================================
// 函数声明
//========================================================================

/**
 * @brief  状态估计器初始化
 * @retval None
 */
void state_estimator_init(void);

/**
 * @brief  状态估计器更新（在1kHz中断中调用）
 * @param  state: 状态向量指针
 * @param  output: 控制输出指针（用于力估计）
 * @retval None
 */
void state_estimator_update(StateVector* state, ControlOutput* output);

/**
 * @brief  获取腿长估计值（通过舵机角度FK）
 * @param  L0_left: 左腿长度输出 (m)
 * @param  L0_right: 右腿长度输出 (m)
 * @retval 0=成功, -1=FK失败
 */
int state_estimator_get_leg_length(float* L0_left, float* L0_right);

/**
 * @brief  更新位置和速度（通过电机编码器）
 * @param  state: 状态向量指针
 * @param  dt: 时间步长 (s)
 * @retval None
 */
void state_estimator_update_position(StateVector* state, float dt);

/**
 * @brief  更新轮子角度（通过速度积分）
 * @param  state: 状态向量指针
 * @param  dt: 时间步长 (s)
 * @retval None
 */
void state_estimator_update_wheel_angle(StateVector* state, float dt);

/**
 * @brief  更新地面接触状态
 * @param  state: 状态向量指针
 * @param  output: 控制输出指针
 * @retval None
 */
void state_estimator_update_ground_contact(StateVector* state, ControlOutput* output);

/**
 * @brief  复位状态估计器
 * @retval None
 */
void state_estimator_reset(void);

/**
 * @brief  打印状态估计器信息（调试用）
 * @retval None
 */
void state_estimator_print_status(void);

#endif /* _STATE_ESTIMATOR_H_ */
