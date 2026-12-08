/**
  ******************************************************************************
  * @file    foc_clark.c
  * @brief   FOC 正向 Clark 变换 & 逆向 Clark 变换实现（等幅值变换）
  ******************************************************************************
  */

#include "foc_clark.h"

/**
  * @brief  正向 Clark 变换（等幅值，完整三相形式）
  */
void FOC_Clark(const FOC_ABC_t *abc, FOC_AlphaBeta_t *ab)
{
    ab->alpha = (FOC_TWO_BY_3 * abc->a) - (FOC_ONE_BY_3 * (abc->b + abc->c));
    ab->beta  = FOC_ONE_BY_SQRT3 * (abc->b - abc->c);
}

/**
  * @brief  正向 Clark 变换（等幅值，已知 A、B 两相化简形式）
  */
void FOC_Clark_AB(float a, float b, FOC_AlphaBeta_t *ab)
{
    ab->alpha = a;
    ab->beta  = FOC_ONE_BY_SQRT3 * (a + (2.0f * b));
}

/**
  * @brief  正向 Clark 变换（等幅值，已知 A、C 两相化简形式，适配 PA6=IA / PA4=IC）
  */
void FOC_Clark_AC(float a, float c, FOC_AlphaBeta_t *ab)
{
    ab->alpha = a;
    ab->beta  = -FOC_ONE_BY_SQRT3 * (a + (2.0f * c));
}

/**
  * @brief  逆向 Clark 变换（等幅值：alpha-beta -> abc）
  */
void FOC_InvClark(const FOC_AlphaBeta_t *ab, FOC_ABC_t *abc)
{
    /* 公共子表达式复用：整个逆 Clark 仅需 2 次浮点乘法 + 2 次加减 */
    float half_alpha = -0.5f * ab->alpha;
    float sqrt3_beta = FOC_SQRT3_BY_2 * ab->beta;

    abc->a = ab->alpha;
    abc->b = half_alpha + sqrt3_beta;
    abc->c = half_alpha - sqrt3_beta;
}
