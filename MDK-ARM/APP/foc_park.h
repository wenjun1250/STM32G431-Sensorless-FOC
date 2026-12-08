/**
  ******************************************************************************
  * @file    foc_park.h
  * @brief   FOC 正向 Park 变换 & 逆向 Park 变换模块
  ******************************************************************************
  */

#ifndef __FOC_PARK_H
#define __FOC_PARK_H

#ifdef __cplusplus
extern "C" {
#endif

#include "foc_clark.h"
#include "foc_cordic.h"

/**
  * @brief  两相旋转坐标系 (d-q 轴) 分量
  * @note   适用于电压 u、电流 i、磁链 psi、反电动势 e 等任意矢量物理量
  */
typedef struct
{
    float d;
    float q;
} FOC_DQ_t;

/**
  * @brief  正向 Park 变换（alpha-beta 静止坐标系 -> d-q 旋转坐标系，一站式调用硬件 CORDIC）
  * @note   常用于将 Clark 变换得到的电流 (Ialpha, Ibeta) 变换为直流量 (Id, Iq) 送入电流环 PI：
  *           f_d =  f_alpha * cos(theta) + f_beta * sin(theta)
  *           f_q = -f_alpha * sin(theta) + f_beta * cos(theta)
  * @param  ab         输入 alpha-beta 轴分量指针
  * @param  theta_rad  转子电角度，单位：弧度 (rad)
  * @param  dq         输出 d-q 轴分量指针
  */
void FOC_Park(const FOC_AlphaBeta_t *ab, float theta_rad, FOC_DQ_t *dq);

/**
  * @brief  逆向 Park 变换（d-q 旋转坐标系 -> alpha-beta 静止坐标系，一站式调用硬件 CORDIC）
  * @note   常用于将电压指令 (Ud, Uq) 还原为静止系 (Ualpha, Ubeta) 送入 SVPWM：
  *           f_alpha = f_d * cos(theta) - f_q * sin(theta)
  *           f_beta  = f_d * sin(theta) + f_q * cos(theta)
  * @param  dq         输入 d-q 轴分量指针
  * @param  theta_rad  转子电角度，单位：弧度 (rad)
  * @param  ab         输出 alpha-beta 轴分量指针
  */
void FOC_InvPark(const FOC_DQ_t *dq, float theta_rad, FOC_AlphaBeta_t *ab);

/**
  * @brief  正向 Park 变换（极速内联版：直接复用已算好的 sin/cos）
  * @param  ab  输入 alpha-beta 轴分量指针
  * @param  sc  已由 FOC_CORDIC_SinCos() 计算好的正余弦值指针
  * @param  dq  输出 d-q 轴分量指针
  */
__STATIC_INLINE void FOC_Park_Fast(const FOC_AlphaBeta_t *ab,
                                   const FOC_SinCos_t *sc,
                                   FOC_DQ_t *dq)
{
    dq->d =  (ab->alpha * sc->cos_val) + (ab->beta * sc->sin_val);
    dq->q = -(ab->alpha * sc->sin_val) + (ab->beta * sc->cos_val);
}

/**
  * @brief  逆向 Park 变换（极速内联版：直接复用已算好的 sin/cos）
  * @param  dq  输入 d-q 轴分量指针
  * @param  sc  已由 FOC_CORDIC_SinCos() 计算好的正余弦值指针
  * @param  ab  输出 alpha-beta 轴分量指针
  */
__STATIC_INLINE void FOC_InvPark_Fast(const FOC_DQ_t *dq,
                                      const FOC_SinCos_t *sc,
                                      FOC_AlphaBeta_t *ab)
{
    ab->alpha = (dq->d * sc->cos_val) - (dq->q * sc->sin_val);
    ab->beta  = (dq->d * sc->sin_val) + (dq->q * sc->cos_val);
}

#ifdef __cplusplus
}
#endif

#endif /* __FOC_PARK_H */
