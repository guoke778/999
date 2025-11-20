/******************************************************************************
 * @file:    vmc_controller.h
 * @brief:   VMC虚拟模型控制器（更新五连杆参数）
 ******************************************************************************/

#ifndef _VMC_CONTROLLER_H_
#define _VMC_CONTROLLER_H_

#include "zf_common_headfile.h"

#ifdef __cplusplus
extern "C" {
#endif

// ⭐⭐⭐ 从config.h导入，若未定义则提供默认值
#ifndef ROBOT_FIVEBAR_BASE_SPACING_M
#define ROBOT_FIVEBAR_BASE_SPACING_M  0.0370f   // ⭐ 3.7cm（你的实测值）
#endif
#ifndef ROBOT_LINK_L1_M
#define ROBOT_LINK_L1_M               0.0610f   // ⭐ 6.1cm
#endif
#ifndef ROBOT_LINK_L2_M
#define ROBOT_LINK_L2_M               0.0900f   // ⭐ 9cm
#endif
#ifndef ROBOT_LINK_L4_M
#define ROBOT_LINK_L4_M               0.0610f   // ⭐ 对称
#endif
#ifndef ROBOT_LINK_L3_M
#define ROBOT_LINK_L3_M               0.0900f   // ⭐ 对称
#endif
#ifndef VMC_BRANCH_SIGN
#define VMC_BRANCH_SIGN               (+1)      // IK分支：+1或-1
#endif

// 五连杆足端几何：基座左(0,0)，右(B,0)，足端E(x,y)
int vmc5_fk(float theta1, float theta2, float* Ex, float* Ey);
int vmc5_ik(float Ex, float Ey, int branch_sign, float* theta1, float* theta2);
int vmc5_jacobian(float theta1, float theta2, float J[2][2]);
int vmc5_force_to_torque(float theta1, float theta2, float Fx, float Fy, float* T1, float* T2);

void vmc5_leg_from_end(float Ex, float Ey, float* L0, float* phi0);
void vmc5_end_from_leg(float L0, float phi0, float* Ex, float* Ey);

int vmc_leg_control_highprec(float L0_current, float L0_desired,
                             float phi0_desired, float F_virtual_y,
                             float m_eff_kg, int branch_sign,
                             float* servo1_angle_rad, float* servo2_angle_rad);

void vmc_leg_control(float L0_current, float L0_desired,
                     float F_virtual,
                     float* servo1_angle_rad, float* servo2_angle_rad);

void vmc_verify_kinematics(void);

#ifdef __cplusplus
}
#endif
#endif /* _VMC_CONTROLLER_H_ */
