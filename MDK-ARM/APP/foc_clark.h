/**
  ******************************************************************************
  * @file    foc_clark.h
  * @brief   FOC 正向 Clark 变换 & 逆向 Clark 变换模块（等幅值变换，Cortex-M4F FPU 加速）
  ******************************************************************************
  */

#ifndef __FOC_CLARK_H
#define __FOC_CLARK_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

/* Clark 变换常用单精度浮点常量（带 f 后缀确保走硬件单精度 FPU） */
#define FOC_ONE_BY_SQRT3    (0.57735026918962576451f)   /* 1 / sqrt(3) = sqrt(3) / 3 */
#define FOC_SQRT3_BY_2      (0.86602540378443864676f)   /* sqrt(3) / 2 */
#define FOC_TWO_BY_3        (0.66666666666666666667f)   /* 2 / 3 */
#define FOC_ONE_BY_3        (0.33333333333333333333f)   /* 1 / 3 */

/**
  * @brief  三相静止坐标系 (a-b-c 轴) 分量
  * @note   适用于三相电流 (Ia, Ib, Ic) 或三相相电压 (Ua, Ub, Uc)
  */
typedef struct
{
    float a;
    float b;
    float c;
} FOC_ABC_t;

/**
  * @brief  两相静止坐标系 (alpha-beta 轴) 分量
  * @note   适用于电压 u、电流 i、磁链 psi、反电动势 e 等任意矢量物理量
  */
typedef struct
{
    float alpha;
    float beta;
} FOC_AlphaBeta_t;

/**
  * @brief  正向 Clark 变换（等幅值，完整三相形式：abc -> alpha-beta）
  * @note   公式（乘以等幅值系数 2/3）：
  *           f_alpha = (2/3) * f_a - (1/3) * (f_b + f_c)
  *           f_beta  = (1/sqrt(3)) * (f_b - f_c)
  *         优点：当三相存在微小采样零偏时可自然抑制共模分量
  * @param  abc  输入三相静止坐标系分量指针
  * @param  ab   输出两相静止坐标系分量指针
  */
void FOC_Clark(const FOC_ABC_t *abc, FOC_AlphaBeta_t *ab);

/**
  * @brief  正向 Clark 变换（等幅值，已知 A、B 两相化简形式，基于 Ia + Ib + Ic = 0）
  * @note   公式：
  *           f_alpha = a
  *           f_beta  = (1/sqrt(3)) * (a + 2 * b)
  * @param  a   A 相分量（如 Ia / Ua）
  * @param  b   B 相分量（如 Ib / Ub）
  * @param  ab  输出两相静止坐标系分量指针
  */
void FOC_Clark_AB(float a, float b, FOC_AlphaBeta_t *ab);

/**
  * @brief  正向 Clark 变换（等幅值，已知 A、C 两相化简形式，基于 Ia + Ib + Ic = 0）
  * @note   直接适配浩盛开发板 V2.0 的双下桥采样硬件（PA6=IA, PA4=IC，无需先算 Ib）：
  *           f_alpha = a
  *           f_beta  = -(1/sqrt(3)) * (a + 2 * c)
  * @param  a   A 相分量（如 Ia）
  * @param  c   C 相分量（如 Ic）
  * @param  ab  输出两相静止坐标系分量指针
  */
void FOC_Clark_AC(float a, float c, FOC_AlphaBeta_t *ab);

/**
  * @brief  逆向 Clark 变换（等幅值：alpha-beta -> abc）
  * @note   公式：
  *           f_a =  f_alpha
  *           f_b = (-f_alpha + sqrt(3) * f_beta) / 2
  *           f_c = (-f_alpha - sqrt(3) * f_beta) / 2
  * @param  ab   输入两相静止坐标系分量指针
  * @param  abc  输出三相静止坐标系分量指针
  */
void FOC_InvClark(const FOC_AlphaBeta_t *ab, FOC_ABC_t *abc);

#ifdef __cplusplus
}
#endif

#endif /* __FOC_CLARK_H */
