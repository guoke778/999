/******************************************************************************
 * @file:    lqr_gain_schedule.c
 * @brief:   从MATLAB导出的LQR增益调度表（新硬件参数 3-15cm）
 * @author:  Auto-generated from MATLAB + guoke778
 * @date:    2025-10-02
 * @version: 10.0 (New Hardware: 3-15cm range)
 ******************************************************************************/

#include "lqr_gain_schedule.h"
#include "control_params.h"
#include "common_macros.h"
#include "config.h"
#include <math.h>
#include <stdio.h>

//========================================================================
// ⭐⭐⭐ 多项式系数（从MATLAB导出，新硬件：3-15cm）
// K(L0) = a0 + a1*L_norm + a2*L_norm^2 + a3*L_norm^3
// L_norm = (L0 - 0.03) / (0.15 - 0.03) = (L0 - 0.03) / 0.12
//========================================================================
static const float K_poly_coeffs[2][6][4] = {
    // K[0][] - T_balance (驱动力矩增益)
    {
        {-9.83980865f, 0.72816969f, -0.70476438f, -0.03085109f},  // K[0][0] (theta_avg)
        {-1.40386586f, 0.52082727f, -0.13680655f, 0.00244944f},  // K[0][1] (theta_dot_avg)
        {-0.00561795f, 0.00236893f, -0.00057410f, 0.02194381f},  // K[0][2] (x_b)
        {-1.19261563f, 0.50300852f, -0.12189675f, 4.65556448f},  // K[0][3] (x_b_dot)
        {-1.36518823f, 9.01284933f, 1.59604304f, 0.34452717f},  // K[0][4] (phi)
        {-0.09645680f, 2.41730893f, 0.35759084f, 0.09147501f},  // K[0][5] (phi_dot)
    },

    // K[1][] - Tp_balance (髋关节力矩增益)
    {
        {-5.07324493f, 12.82934300f, 14.72495140f, 1.22352795f},  // K[1][0] (theta_avg)
        {-0.11868947f, 1.55350147f, 0.94472105f, 0.10618398f},  // K[1][1] (theta_dot_avg)
        {-0.00245670f, 0.01081019f, 0.00056168f, 0.00010657f},  // K[1][2] (x_b)
        {-0.52108718f, 2.29418042f, 0.11928730f, 0.02261962f},  // K[1][3] (x_b_dot)
        {-10.04688451f, 32.78922475f, -29.99113954f, -2.87090196f},  // K[1][4] (phi)
        {-3.36471472f, 10.21831293f, -9.92702406f, -1.17710102f},  // K[1][5] (phi_dot)
    }
};

// 全局微调偏移量
static float global_K04_offset = 0.0f;
static float global_K05_offset = 0.0f;

//========================================================================
// ⭐⭐⭐ 核心函数：多项式插值计算LQR增益
//========================================================================
void lqr_gain_calculate_adaptive(float L0_current, float K_out[2][6]) {
    // 1. 限制腿长范围（3-15cm）
    L0_current = LIMIT(L0_current, 0.0300f, 0.1500f);

    // 2. 归一化腿长
    float L_norm = (L0_current - 0.0300f) / (0.1500f - 0.0300f);

    // 3. 预计算多项式项
    float L_norm2 = L_norm * L_norm;
    float L_norm3 = L_norm2 * L_norm;

    // 4. 计算所有增益
    for (int i = 0; i < 2; i++) {
        for (int j = 0; j < 6; j++) {
            K_out[i][j] = K_poly_coeffs[i][j][0] +
                          K_poly_coeffs[i][j][1] * L_norm +
                          K_poly_coeffs[i][j][2] * L_norm2 +
                          K_poly_coeffs[i][j][3] * L_norm3;
        }
    }

    // 5. 叠加全局微调偏移量
    K_out[0][4] += global_K04_offset;
    K_out[0][5] += global_K05_offset;
}


//========================================================================
// 在线微调接口
//========================================================================
void lqr_gain_adjust_k04(float delta) {
    global_K04_offset += delta;
    printf("✅ Global K[0][4] offset: %.2f\n", global_K04_offset);
}

void lqr_gain_adjust_k05(float delta) {
    global_K05_offset += delta;
    printf("✅ Global K[0][5] offset: %.2f\n", global_K05_offset);
}

void lqr_gain_reset_offset(void) {
    global_K04_offset = 0.0f;
    global_K05_offset = 0.0f;
    printf("✅ Global offsets reset to 0\n");
}

//========================================================================
// 打印关键点增益（验证MATLAB导出）
//========================================================================
//void lqr_gain_print_keypoints(void) {
//    printf("\n=== LQR Gain Keypoints (3-15cm Range) ===\n");
//    float K[2][6];
//
//    // L0 = 3.0 cm
//    lqr_gain_calculate_adaptive(0.0300f, K);
//    printf("L0=3.0cm:   K[0][4]=%7.2f, K[0][5]=%7.2f\n", K[0][4], K[0][5]);
//
//    // L0 = 9.0 cm (标称)
//    lqr_gain_calculate_adaptive(0.0900f, K);
//    printf("L0=9.0cm:   K[0][4]=%7.2f, K[0][5]=%7.2f ⭐\n", K[0][4], K[0][5]);
//
//    // L0 = 15.0 cm
//    lqr_gain_calculate_adaptive(0.1500f, K);
//    printf("L0=15.0cm:  K[0][4]=%7.2f, K[0][5]=%7.2f\n", K[0][4], K[0][5]);
//
//    printf("==========================================\n\n");
//}
void lqr_gain_print_keypoints(void) {
    printf("\n=== LQR Gain Keypoints (4-State Core Model) ===\n");
    float K[2][6];
    lqr_gain_calculate_adaptive(0.05f, K);
    printf("L0=5.0cm:   K[0][4]=%7.2f, K[0][5]=%7.2f\n", K[0][4], K[0][5]);
    lqr_gain_calculate_adaptive(0.10f, K);
    printf("L0=10.0cm:  K[0][4]=%7.2f, K[0][5]=%7.2f ⭐\n", K[0][4], K[0][5]);
    lqr_gain_calculate_adaptive(0.15f, K);
    printf("L0=15.0cm:  K[0][4]=%7.2f, K[0][5]=%7.2f\n", K[0][4], K[0][5]);
    printf("==============================================\n\n");
}

//========================================================================
// 打印当前增益
//========================================================================
void lqr_gain_print(float L0_current) {
    float K[2][6];
    lqr_gain_calculate_adaptive(L0_current, K);

    printf("\n=== LQR Gains at L0=%.1fmm ===\n", L0_current * 1000);
    printf("K[0]: ");
    for (int j = 0; j < 6; j++) {
        printf("%.2f ", K[0][j]);
    }
    printf("\nK[1]: ");
    for (int j = 0; j < 6; j++) {
        printf("%.2f ", K[1][j]);
    }
    printf("\nOffsets: K04=%.2f, K05=%.2f\n",
           global_K04_offset, global_K05_offset);
    printf("==============================\n\n");
}

//========================================================================
// 验证增益连续性
//========================================================================
void lqr_gain_verify_schedule(void) {
    printf("\n========== Verify Gain Continuity (3-15cm) ==========\n");
    printf("%-10s | %-12s | %-12s\n", "L0(mm)", "K[0][4]", "K[0][5]");
    printf("--------------------------------------------\n");

    for (float L0 = 0.030f; L0 <= 0.150f; L0 += 0.010f) {
        float K[2][6];
        lqr_gain_calculate_adaptive(L0, K);
        printf("%-10.1f | %-12.2f | %-12.2f\n",
               L0 * 1000, K[0][4], K[0][5]);
    }

    printf("============================================\n\n");
}

//========================================================================
// 导出为C代码格式
//========================================================================
void lqr_gain_export_code(void) {
    printf("\n========== Current K_poly_coeffs ==========\n");
    printf("// Copy to lqr_gain_schedule.c if needed\n\n");

    printf("static const float K_poly_coeffs[2][6][4] = {\n");
    for (int i = 0; i < 2; i++) {
        printf("    {\n");
        for (int j = 0; j < 6; j++) {
            printf("        {");
            for (int k = 0; k < 4; k++) {
                printf("%.8ff", K_poly_coeffs[i][j][k]);
                if (k < 3) printf(", ");
            }
            printf("}");
            if (j < 5) printf(",\n");
            else printf("\n");
        }
        printf("    }");
        if (i < 1) printf(",\n");
        else printf("\n");
    }
    printf("};\n");
    printf("==========================================\n\n");
}

//========================================================================
// 获取/设置偏移量
//========================================================================
void lqr_gain_get_offsets(float* k04_offset, float* k05_offset) {
    *k04_offset = global_K04_offset;
    *k05_offset = global_K05_offset;
}

void lqr_gain_set_offsets(float k04_offset, float k05_offset) {
    global_K04_offset = k04_offset;
    global_K05_offset = k05_offset;
    printf("✅ Offsets set: K04=%.2f, K05=%.2f\n",
           global_K04_offset, global_K05_offset);
}

//========================================================================
// 打印完整增益表
//========================================================================
void lqr_gain_print_all_keypoints(void) {
    printf("\n========== LQR Gain Schedule (3-15cm) ==========\n");
    printf("%-10s | %-12s | %-12s\n", "L0(mm)", "K[0][4]", "K[0][5]");
    printf("-----------------------------------------------\n");

    for (float L0 = 0.030f; L0 <= 0.150f; L0 += 0.010f) {
        float K[2][6];
        lqr_gain_calculate_adaptive(L0, K);
        printf("%-10.1f | %-12.4f | %-12.4f\n",
               L0 * 1000, K[0][4], K[0][5]);
    }

    printf("===================================================\n\n");
}

// ⭐ 其他辅助函数占位（若需要）
void lqr_gain_apply_offset_to_keypoints(void) {
    printf("⚠️ Warning: This will modify the polynomial coefficients!\n");
    printf("   Current offsets: K04=%.2f, K05=%.2f\n",
           global_K04_offset, global_K05_offset);
    printf("   Press 'y' to confirm or any key to cancel...\n");
}
