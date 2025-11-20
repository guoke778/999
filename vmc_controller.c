/******************************************************************************
 * @file:    vmc_controller.c
 * @brief:   VMC虚拟模型控制器（高精度五连杆 + 兼容包装）
 ******************************************************************************/

#include "vmc_controller.h"
#include "control_params.h"
#include "common_macros.h"
#include <math.h>
#include <float.h>
#include <stdio.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

// 几何参数（以基座左关节为(0,0)，右关节为(B,0)）
static inline double B()  { return (double)ROBOT_FIVEBAR_BASE_SPACING_M; }
static inline double L1() { return (double)ROBOT_LINK_L1_M; }
static inline double L2() { return (double)ROBOT_LINK_L2_M; }
static inline double L3() { return (double)ROBOT_LINK_L3_M; }
static inline double L4() { return (double)ROBOT_LINK_L4_M; }

// 圆交点（返回两交点，优先返回 y 较大的点）; 返回0成功
static int circle_intersections(double x1, double y1, double r1,
                                double x2, double y2, double r2,
                                double* ix_top, double* iy_top,
                                double* ix_bot, double* iy_bot)
{
    double dx = x2 - x1, dy = y2 - y1;
    double d = sqrt(dx*dx + dy*dy);
    if (d < 1e-12) return -1;
    if (d > r1 + r2 + 1e-12) return -2;           // 分离
    if (d < fabs(r1 - r2) - 1e-12) return -3;     // 包含

    double a = (r1*r1 - r2*r2 + d*d) / (2.0 * d);
    double h2 = r1*r1 - a*a;
    if (h2 < 0.0) h2 = 0.0;
    double h = sqrt(h2);

    double xm = x1 + a * dx / d;
    double ym = y1 + a * dy / d;

    double rx = -dy * (h / d);
    double ry =  dx * (h / d);

    double x_top = xm + rx;
    double y_top = ym + ry;
    double x_bot = xm - rx;
    double y_bot = ym - ry;

    if (y_top >= y_bot) {
        *ix_top = x_top; *iy_top = y_top;
        *ix_bot = x_bot; *iy_bot = y_bot;
    } else {
        *ix_top = x_bot; *iy_top = y_bot;
        *ix_bot = x_top; *iy_bot = y_top;
    }
    return 0;
}

// 正运动学：给定 θ1(左上臂)，θ2(右上臂) → 足端 E(x,y)
int vmc5_fk(float theta1, float theta2, float* Ex, float* Ey)
{
    double th1 = (double)theta1;
    double th2 = (double)theta2;

    double Px = L1() * cos(th1);
    double Py = L1() * sin(th1);
    double Qx = B() + L4() * cos(th2);
    double Qy =      L4() * sin(th2);

    double ix1, iy1, ix2, iy2;
    int ret = circle_intersections(Px, Py, L2(), Qx, Qy, L3(), &ix1, &iy1, &ix2, &iy2);
    if (ret != 0) return ret;

    if (Ex) *Ex = (float)ix1;
    if (Ey) *Ey = (float)iy1;
    return 0;
}

// 逆运动学：给定足端 (x,y) → θ1, θ2
int vmc5_ik(float Ex, float Ey, int branch_sign, float* theta1, float* theta2)
{
    double rx1 = (double)Ex, ry1 = (double)Ey;
    double r1 = sqrt(rx1*rx1 + ry1*ry1);
    if (r1 < 1e-12) return -10;

    double c1 = (r1*r1 + L1()*L1() - L2()*L2()) / (2.0 * L1() * r1);
    // ⭐ 严格限幅，防止 acos 域错误
    if (c1 < -1.0) c1 = -1.0; if (c1 > 1.0) c1 = 1.0;
    double base1 = atan2(ry1, rx1);
    double d1 = acos(c1);
    double th1 = base1 + (branch_sign >= 0 ? d1 : -d1);

    double rx2 = (double)Ex - B(), ry2 = (double)Ey;
    double r2 = sqrt(rx2*rx2 + ry2*ry2);
    if (r2 < 1e-12) return -11;

    double c2 = (r2*r2 + L4()*L4() - L3()*L3()) / (2.0 * L4() * r2);
    // ⭐ 严格限幅
    if (c2 < -1.0) c2 = -1.0; if (c2 > 1.0) c2 = 1.0;
    double base2 = atan2(ry2, rx2);
    double d2 = acos(c2);
    double th2 = base2 - (branch_sign >= 0 ? d2 : -d2);

    if (theta1) *theta1 = (float)th1;
    if (theta2) *theta2 = (float)th2;
    return 0;
}
// 数值雅可比（中央差分）
int vmc5_jacobian(float theta1, float theta2, float J[2][2])
{
    const double h = 1e-6; // 小扰动
    double th1 = (double)theta1;
    double th2 = (double)theta2;

    float x0, y0, x1p, y1p, x1m, y1m, x2p, y2p, x2m, y2m;
    if (vmc5_fk(theta1, theta2, &x0, &y0) != 0) return -1;

    if (vmc5_fk((float)(th1 + h), theta2, &x1p, &y1p) != 0) return -2;
    if (vmc5_fk((float)(th1 - h), theta2, &x1m, &y1m) != 0) return -3;

    if (vmc5_fk(theta1, (float)(th2 + h), &x2p, &y2p) != 0) return -4;
    if (vmc5_fk(theta1, (float)(th2 - h), &x2m, &y2m) != 0) return -5;

    double dxdth1 = ( (double)x1p - (double)x1m ) / (2.0*h);
    double dydth1 = ( (double)y1p - (double)y1m ) / (2.0*h);
    double dxdth2 = ( (double)x2p - (double)x2m ) / (2.0*h);
    double dydth2 = ( (double)y2p - (double)y2m ) / (2.0*h);

    J[0][0] = (float)dxdth1; J[0][1] = (float)dxdth2;
    J[1][0] = (float)dydth1; J[1][1] = (float)dydth2;
    (void)x0; (void)y0;
    return 0;
}

int vmc5_force_to_torque(float theta1, float theta2, float Fx, float Fy, float* T1, float* T2)
{
    float J[2][2];
    if (vmc5_jacobian(theta1, theta2, J) != 0) {
        if (T1) *T1 = 0.0f; if (T2) *T2 = 0.0f; return -1;
    }
    // τ = J^T F
    float t1 = J[0][0]*Fx + J[1][0]*Fy;
    float t2 = J[0][1]*Fx + J[1][1]*Fy;
    if (T1) *T1 = t1;
    if (T2) *T2 = t2;
    return 0;
}

void vmc5_leg_from_end(float Ex, float Ey, float* L0, float* phi0)
{
    float Mx = (float)(B()*0.5);
    float dx = Ex - Mx, dy = Ey - 0.0f;
    if (L0)   *L0   = sqrtf(dx*dx + dy*dy);
    if (phi0) *phi0 = atan2f(dx, dy); // 相对竖直角
}

void vmc5_end_from_leg(float L0, float phi0, float* Ex, float* Ey)
{
    float Mx = (float)(B()*0.5);
    float dx = L0 * sinf(phi0);
    float dy = L0 * cosf(phi0);
    if (Ex) *Ex = Mx + dx;
    if (Ey) *Ey = 0.0f + dy;
}

int vmc_leg_control_highprec(float L0_current, float L0_desired,
                             float phi0_desired, float F_virtual_y,
                             float m_eff_kg, int branch_sign,
                             float* servo1_angle_rad, float* servo2_angle_rad)
{
    (void)L0_current;

    // 1) 期望足端位置
    float Ex_d, Ey_d;
    vmc5_end_from_leg(L0_desired, phi0_desired, &Ex_d, &Ey_d);

    // 2) 期望关节角（高精度 IK）
    float th1_d, th2_d;
    if (vmc5_ik(Ex_d, Ey_d, branch_sign, &th1_d, &th2_d) != 0) {
        if (servo1_angle_rad) *servo1_angle_rad = 0.0f;
        if (servo2_angle_rad) *servo2_angle_rad = 0.0f;
        return -1;
    }

    // 3) 虚拟力 + 重力补偿 → 关节力矩：τ = J^T [0, F_y + m_eff*g]
    float T1_v=0, T2_v=0;
    float Fy = F_virtual_y + (float)(m_eff_kg * 9.81f);
    if (vmc5_force_to_torque(th1_d, th2_d, 0.0f, Fy, &T1_v, &T2_v) != 0) {
        if (servo1_angle_rad) *servo1_angle_rad = th1_d;
        if (servo2_angle_rad) *servo2_angle_rad = th2_d;
        return -2;
    }

    // 4) 力矩转等效角度偏置（需现场标定刚度/传动比）
    const float VMC_TORQUE_TO_ANGLE_GAIN1 = 0.02f; // Nm→rad（比赛现场标定）
    float th1_cmd = th1_d + VMC_TORQUE_TO_ANGLE_GAIN1 * T1_v;
    float th2_cmd = th2_d + VMC_TORQUE_TO_ANGLE_GAIN1 * T2_v;

    // 角度限幅（±90°）
    const float lim = (float)(M_PI/2.0f);
    if (th1_cmd > lim) th1_cmd = lim; if (th1_cmd < -lim) th1_cmd = -lim;
    if (th2_cmd > lim) th2_cmd = lim; if (th2_cmd < -lim) th2_cmd = -lim;

    if (servo1_angle_rad) *servo1_angle_rad = th1_cmd;
    if (servo2_angle_rad) *servo2_angle_rad = th2_cmd;
    return 0;
}

// 兼容包装：复用物理参数
void vmc_leg_control(float L0_current, float L0_desired,
                     float F_virtual,
                     float* servo1_angle_rad, float* servo2_angle_rad)
{
    float m_eff = physics.m_p * 0.5f;  // 单腿等效质量，视结构可调
    (void)vmc_leg_control_highprec(L0_current, L0_desired,
                                   0.0f, F_virtual,
                                   m_eff, VMC_BRANCH_SIGN,
                                   servo1_angle_rad, servo2_angle_rad);
}

// ⭐ 新增：VMC 运动学自检（硬件初始化时调用）
void vmc_verify_kinematics(void)
{
    printf("\n========== VMC Kinematics Verification ==========\n");
    // ... (打印尺寸部分保持不变) ...

    float Ltests[3] = { physics.L0_min, physics.L0_nominal, physics.L0_max };
    for (int i = 0; i < 3; ++i) {
        float L0 = Ltests[i];
        float Ex, Ey; vmc5_end_from_leg(L0, 0.0f, &Ex, &Ey);

        float th1, th2;
        int ik = vmc5_ik(Ex, Ey, VMC_BRANCH_SIGN, &th1, &th2);
        if (ik != 0) {
            printf("L0=%.1fmm: IK fail (code %d) ⚠️\n", L0*1000.0f, ik);
            continue;
        }

        float th1_deg = th1 * 180.0f / (float)M_PI;
        float th2_deg = th2 * 180.0f / (float)M_PI;

        // ⭐ 增加角度范围检查
        const char* angle_warning = "";
        if (fabsf(th1_deg) > 170.0f || fabsf(th2_deg) > 170.0f) {
            angle_warning = "Angle out of safe range! ⚠️";
        }

        float Ex2, Ey2; vmc5_fk(th1, th2, &Ex2, &Ey2);
        float e = sqrtf((Ex2-Ex)*(Ex2-Ex) + (Ey2-Ey)*(Ey2-Ey));
        printf("L0=%.1fmm: th1=%.2f deg, th2=%.2f deg, FK_err=%.3fmm %s\n",
               L0*1000.0f, th1_deg, th2_deg, e*1000.0f, angle_warning);
    }

    // ... (Jacobian检查部分保持不变) ...
    printf("=================================================\n\n");
}
