/*****************************************************************************************
 * @file:    decision_interface.h
 * @brief:   决策层到控制层的接口定义 (V5.4 - 新增大拱桥支持)
 * @author:  guoke778 & NXP_Last_Year_Champion (Upgraded by Gemini)
 * @date:    2025-10-08
 * @version: 5.4
 *****************************************************************************************/

#ifndef _DECISION_INTERFACE_H_
#define _DECISION_INTERFACE_H_

#include "integrated_controller.h" // 依赖于底层控制器定义的状态向量和期望值结构体

//========================================================================================
// 1. 视觉感知结果定义 (Vision Perception Interface)
//========================================================================================

/**
 * @brief 赛道元素类型枚举 (由视觉算法识别并提供)
 */
typedef enum {
    ELEMENT_NONE,               // 无特殊元素, 此时执行标准循线. 【视觉默认状态】
    ELEMENT_S_CURVE,            // S弯 (可用于姿态预调整)
    ELEMENT_SINGLE_BRIDGE,      // 单边桥
    ELEMENT_ARCHED_BRIDGE,      // ⭐⭐⭐ 新增：拱形桥 ⭐⭐⭐
    ELEMENT_OBSTACLE_JUMP,      // 需要跳跃的障碍物
    ELEMENT_OBSTACLE_SIDESTEP,  // 需要绕行的小障碍物 (例如锥桶)
    // ... 可根据比赛规则继续添加, 例如坡道、颠簸路等
} TrackElement;

/**
 * @brief 视觉算法的最终输出结构体 (Vision-to-Decision Bridge)
 */
typedef struct {
    // --- 必须时刻提供的核心数据 ---
    float yaw_error_rad;                // 【循线核心】赛道中心线与车身中轴线的航向角误差(rad). 左偏为正, 右偏为负.

    // --- 识别到特定元素时需要提供的数据 ---
    TrackElement element_type;          // 【元素识别核心】识别到的前方元素类型. 如果没有, 必须设为 ELEMENT_NONE.
    float distance_m;                   // 【元素距离】元素距离车体前方_垂直_距离(m).
    float lateral_offset_m;             // 【绕障核心】需要绕行的障碍物, 其中心相对车身中轴线的横向偏移(m). 左为负, 右为正.
    uint8_t is_left_element;            // 【单边桥核心】元素是否在左侧 (例如左单边桥). 1=是, 0=否/右.
} VisionResult;


//========================================================================================
// 2. 决策层内部状态机 (Core Driving State Machine)
//========================================================================================

typedef enum {
    STATE_NORMAL_DRIVING,       // 正常循迹 (默认状态)

    STATE_PREPARE_BRIDGE,       // 准备上单边桥 (视觉触发, 主动侧倾)
    STATE_ON_BRIDGE,            // 在单边桥上 (IMU冲击触发, 加大侧倾, 慢速通过)

    STATE_ON_ARCHED_BRIDGE,     // ⭐⭐⭐ 新增：在拱形桥上 ⭐⭐⭐

    STATE_AVOIDING_OBSTACLE,    // 绕行障碍物 (视觉触发, 动态调整航向)

    // 完整的跳跃状态机
    STATE_JUMP_PREPARE_CROUCH,  // 准备跳跃 - 下蹲蓄力
    STATE_JUMP_THRUST,          // 爆发伸腿 (产生向上的力)
    STATE_JUMP_AIRBORNE,        // 腾空阶段 (收腿, 仅姿态控制)
    STATE_JUMP_LANDING,         // 落地缓冲
    STATE_JUMP_RECOVER,         // 恢复稳定站立
} DrivingState;


//========================================================================================
// 3. 决策层对外接口 (Public API)
//========================================================================================

/**
 * @brief 上层策略指令 (例如: 由发车策略、速度策略等模块下发)
 */
typedef struct {
    float desired_speed_mps;        // 基础巡航速度 (m/s)
    float curvature_to_yaw_rate;    // 转向灵敏度
} HighLevelCommand;


/**
 * @brief 初始化决策接口
 */
void decision_init(HighLevelCommand* cmd);

/**
 * @brief ⭐⭐⭐ 唯一的、核心的决策函数 ⭐⭐⭐
 * @param cmd           输入：上层下达的基础指令 (如巡航速度)
 * @param vision_in     输入：【视觉对接点】视觉算法填充的结果
 * @param state_in      输入：机器人当前的状态 (来自状态估计)
 * @param desired_out   输出：填充后的底层期望值, 直接交给底层控制器去执行
 */
void decision_translate_command(const HighLevelCommand* cmd,
                                const VisionResult* vision_in,
                                const StateVector* state_in,
                                DesiredValues* desired_out);

void decision_run_leg_extension_test(uint32_t timer, DesiredValues* desired_out);

#endif /* _DECISION_INTERFACE_H_ */
