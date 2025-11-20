/******************************************************************************
 * @file:    lqr_gain_schedule.h
 * @brief:   LQR自适应增益调度头文件
 * @author:  LicYe123
 * @date:    2025-01-10
 ******************************************************************************/

#ifndef _LQR_GAIN_SCHEDULE_H_
#define _LQR_GAIN_SCHEDULE_H_

#include "zf_common_headfile.h"

//========================================================================
// 函数声明
//========================================================================

// 核心功能
void lqr_gain_calculate_adaptive(float L0_current, float K_out[2][6]);

// 在线调参
void lqr_gain_adjust_k04(float delta);
void lqr_gain_adjust_k05(float delta);
void lqr_gain_reset_offset(void);

// 参数管理
void lqr_gain_set_keypoint(uint8_t point_idx, uint8_t i, uint8_t j, float value);
void lqr_gain_apply_offset_to_keypoints(void);

// 调试功能
void lqr_gain_print(float L0_current);
void lqr_gain_print_all_keypoints(void);
void lqr_gain_export_code(void);

// ⭐ 新增功能
void lqr_gain_verify_schedule(void);
void lqr_gain_get_offsets(float* k04_offset, float* k05_offset);
void lqr_gain_set_offsets(float k04_offset, float k05_offset);
void lqr_gain_print_keypoints(void);
#endif /* _LQR_GAIN_SCHEDULE_H_ */
