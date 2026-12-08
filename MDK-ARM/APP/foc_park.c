/**
  ******************************************************************************
  * @file    foc_park.c
  * @brief   FOC 正向 Park 变换 & 逆向 Park 变换实现
  ******************************************************************************
  */

#include "foc_park.h"

/**
  * @brief  正向 Park 变换（alpha-beta 静止坐标系 -> d-q 旋转坐标系）
  */
void FOC_Park(const FOC_AlphaBeta_t *ab, float theta_rad, FOC_DQ_t *dq)
{
    FOC_SinCos_t sc;

    FOC_CORDIC_SinCos(theta_rad, &sc);
    FOC_Park_Fast(ab, &sc, dq);
}

/**
  * @brief  逆向 Park 变换（d-q 旋转坐标系 -> alpha-beta 静止坐标系）
  */
void FOC_InvPark(const FOC_DQ_t *dq, float theta_rad, FOC_AlphaBeta_t *ab)
{
    FOC_SinCos_t sc;

    FOC_CORDIC_SinCos(theta_rad, &sc);
    FOC_InvPark_Fast(dq, &sc, ab);
}
