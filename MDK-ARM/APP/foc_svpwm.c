/**
  ******************************************************************************
  * @file    foc_svpwm.c
  * @brief   七段式空间矢量脉宽调制 (7-Segment SVPWM) 实现（STM32G431 中心对齐 PWM Mode 2）
  ******************************************************************************
  */

#include "foc_svpwm.h"

/**
  * @brief  将浮点比较值安全钳位到 [0, arr] 并四舍五入为 uint16_t
  */
__STATIC_INLINE uint16_t FOC_SvpwmClampCCR(float val, uint16_t arr)
{
    if (val <= 0.0f)
    {
        return 0U;
    }
    if (val >= (float)arr)
    {
        return arr;
    }
    return (uint16_t)(val + 0.5f);
}

/**
  * @brief  内部核心解算函数（已知安全母线电压倒数 inv_udc，零运行时除法）
  */
static void FOC_SVPWM_CalcCore(FOC_SVPWM_t *svpwm,
                               const FOC_AlphaBeta_t *u_ab,
                               float inv_udc)
{
    float    u_alpha;
    float    u_beta;
    float    sqrt3_ua;
    uint8_t  a_bit;
    uint8_t  b_bit;
    uint8_t  c_bit;
    uint8_t  n_code;
    uint8_t  sector;
    float    p;
    float    q;
    float    tx;
    float    ty;
    float    t_sum;
    float    t0;
    float    ta;
    float    tb;
    float    tc;
    float    tcmp1;
    float    tcmp2;
    float    tcmp3;

    u_alpha = u_ab->alpha;
    u_beta  = u_ab->beta;

    /* =========================================================================
     * 第 1 步：扇区判断（比较法）
     *   A = (Ubeta > 0) ? 1 : 0
     *   B = ( sqrt(3)*Ualpha - Ubeta > 0) ? 1 : 0
     *   C = (-sqrt(3)*Ualpha - Ubeta > 0) ? 1 : 0
     *   N = A + 2*B + 4*C   (3->I, 1->II, 5->III, 4->IV, 6->V, 2->VI)
     * ========================================================================= */
    sqrt3_ua = FOC_SVPWM_SQRT3 * u_alpha;
    a_bit    = (u_beta > 0.0f) ? 1U : 0U;
    b_bit    = ((sqrt3_ua - u_beta) > 0.0f) ? 1U : 0U;
    c_bit    = ((-sqrt3_ua - u_beta) > 0.0f) ? 1U : 0U;
    n_code   = (uint8_t)(a_bit + (b_bit << 1U) + (c_bit << 2U));

    /* =========================================================================
     * 第 2 步：计算时间量纲中间量 P, Q（使用 inv_udc 乘法替代除法）
     *   P = (3 * Ts / (2 * Udc)) * Ualpha = 1.5 * Ts * inv_udc * Ualpha
     *   Q = (sqrt(3) * Ts / (2 * Udc)) * Ubeta = (sqrt(3)/2) * Ts * inv_udc * Ubeta
     * ========================================================================= */
    p = (1.5f * svpwm->ts * inv_udc) * u_alpha;
    q = (FOC_SQRT3_BY_2 * svpwm->ts * inv_udc) * u_beta;

    /* =========================================================================
     * 第 3 步：按编码值 N 查表算相邻有效矢量时间 Tx (单1先)、Ty (双1后)
     * ========================================================================= */
    switch (n_code)
    {
        case 3U: /* 扇区 I (0°~60°): Tx = U4(100), Ty = U6(110) */
            sector = 1U;
            tx     = p - q;
            ty     = 2.0f * q;
            break;

        case 1U: /* 扇区 II (60°~120°): Tx = U2(010), Ty = U6(110) */
            sector = 2U;
            tx     = q - p;
            ty     = p + q;
            break;

        case 5U: /* 扇区 III (120°~180°): Tx = U2(010), Ty = U3(011) */
            sector = 3U;
            tx     = 2.0f * q;
            ty     = -p - q;
            break;

        case 4U: /* 扇区 IV (180°~240°): Tx = U1(001), Ty = U3(011) */
            sector = 4U;
            tx     = -2.0f * q;
            ty     = q - p;
            break;

        case 6U: /* 扇区 V (240°~300°): Tx = U1(001), Ty = U5(101) */
            sector = 5U;
            tx     = -p - q;
            ty     = p - q;
            break;

        case 2U: /* 扇区 VI (300°~360°): Tx = U4(100), Ty = U5(101) */
            sector = 6U;
            tx     = p + q;
            ty     = -2.0f * q;
            break;

        default: /* N = 0 (Ualpha = 0, Ubeta = 0 零矢量) */
            sector = 0U;
            tx     = 0.0f;
            ty     = 0.0f;
            break;
    }

    /* 边界浮点微误差保护：保证 Tx >= 0, Ty >= 0 */
    if (tx < 0.0f)
    {
        tx = 0.0f;
    }
    if (ty < 0.0f)
    {
        ty = 0.0f;
    }

    /* 过调制限幅（防止 Tx + Ty > Ts_limit 导致 T0 < 0 或写爆 CCR） */
    t_sum = tx + ty;
    if (t_sum > svpwm->ts_limit)
    {
        float scale = svpwm->ts_limit / t_sum;
        tx *= scale;
        ty *= scale;
    }

    /* =========================================================================
     * 第 4 步：七段式对称时间分配（恒满足 0 <= Ta <= Tb <= Tc <= ARR）
     *   T0 = Ts - Tx - Ty
     *   Ta = T0 / 4
     *   Tb = Ta + Tx / 2
     *   Tc = Tb + Ty / 2
     * ========================================================================= */
    t0 = svpwm->ts - tx - ty;
    ta = 0.25f * t0;
    tb = ta + (0.5f * tx);
    tc = tb + (0.5f * ty);

    /* =========================================================================
     * 第 5 步：按扇区映射三相比较值 Tcmp1(A), Tcmp2(B), Tcmp3(C)
     *   （适配 TIM1 中央对齐 PWM Mode 2：比较值越小，高电平脉宽越宽）
     * ========================================================================= */
    switch (n_code)
    {
        case 3U: /* 扇区 I:   A=Ta, B=Tb, C=Tc */
            tcmp1 = ta;
            tcmp2 = tb;
            tcmp3 = tc;
            break;

        case 1U: /* 扇区 II:  A=Tb, B=Ta, C=Tc */
            tcmp1 = tb;
            tcmp2 = ta;
            tcmp3 = tc;
            break;

        case 5U: /* 扇区 III: A=Tc, B=Ta, C=Tb */
            tcmp1 = tc;
            tcmp2 = ta;
            tcmp3 = tb;
            break;

        case 4U: /* 扇区 IV:  A=Tc, B=Tb, C=Ta */
            tcmp1 = tc;
            tcmp2 = tb;
            tcmp3 = ta;
            break;

        case 6U: /* 扇区 V:   A=Tb, B=Tc, C=Ta */
            tcmp1 = tb;
            tcmp2 = tc;
            tcmp3 = ta;
            break;

        case 2U: /* 扇区 VI:  A=Ta, B=Tc, C=Tb */
            tcmp1 = ta;
            tcmp2 = tc;
            tcmp3 = tb;
            break;

        default: /* 零矢量：三相均为 ARR / 2 (50% 占空比，线电压为 0) */
            tcmp1 = ta;
            tcmp2 = ta;
            tcmp3 = ta;
            break;
    }

    /* 保存调试中间量与最终 CCR / 等效占空比输出 */
    svpwm->sector_code = n_code;
    svpwm->sector      = sector;
    svpwm->p           = p;
    svpwm->q           = q;
    svpwm->tx          = tx;
    svpwm->ty          = ty;
    svpwm->t0          = t0;
    svpwm->ta          = ta;
    svpwm->tb          = tb;
    svpwm->tc          = tc;

    svpwm->ccr1   = FOC_SvpwmClampCCR(tcmp1, svpwm->pwm_arr);
    svpwm->ccr2   = FOC_SvpwmClampCCR(tcmp2, svpwm->pwm_arr);
    svpwm->ccr3   = FOC_SvpwmClampCCR(tcmp3, svpwm->pwm_arr);
    svpwm->duty_a = 1.0f - ((float)svpwm->ccr1 * svpwm->inv_arr);
    svpwm->duty_b = 1.0f - ((float)svpwm->ccr2 * svpwm->inv_arr);
    svpwm->duty_c = 1.0f - ((float)svpwm->ccr3 * svpwm->inv_arr);
}

/**
  * @brief  初始化七段式 SVPWM 模块
  */
void FOC_SVPWM_Init(FOC_SVPWM_t *svpwm, uint16_t pwm_arr, float max_mod)
{
    uint16_t half_arr;

    if (svpwm == NULL)
    {
        return;
    }

    svpwm->pwm_arr  = (pwm_arr > 0U) ? pwm_arr : FOC_SVPWM_DEFAULT_ARR;
    svpwm->ts       = 2.0f * (float)svpwm->pwm_arr;
    svpwm->inv_arr  = 1.0f / (float)svpwm->pwm_arr;

    if ((max_mod <= 0.0f) || (max_mod > 1.0f))
    {
        svpwm->max_mod = FOC_SVPWM_DEFAULT_MAX_MOD;
    }
    else
    {
        svpwm->max_mod = max_mod;
    }

    svpwm->ts_limit = svpwm->ts * svpwm->max_mod;
    svpwm->udc_min  = FOC_VBUS_MIN_SAFE_V;

    /* 初始状态置为中性零矢量（50% 占空比） */
    half_arr           = (uint16_t)(svpwm->pwm_arr >> 1U);
    svpwm->sector_code = 0U;
    svpwm->sector      = 0U;
    svpwm->p           = 0.0f;
    svpwm->q           = 0.0f;
    svpwm->tx          = 0.0f;
    svpwm->ty          = 0.0f;
    svpwm->t0          = svpwm->ts;
    svpwm->ta          = (float)half_arr;
    svpwm->tb          = (float)half_arr;
    svpwm->tc          = (float)half_arr;
    svpwm->ccr1        = half_arr;
    svpwm->ccr2        = half_arr;
    svpwm->ccr3        = half_arr;
    svpwm->duty_a      = 0.5f;
    svpwm->duty_b      = 0.5f;
    svpwm->duty_c      = 0.5f;
}

/**
  * @brief  输入母线电压数值版 SVPWM 解算（内置 Udc < UDC_MIN 防除零钳位）
  */
void FOC_SVPWM_Calc(FOC_SVPWM_t *svpwm, const FOC_AlphaBeta_t *u_ab, float udc)
{
    float safe_udc;

    if ((svpwm == NULL) || (u_ab == NULL))
    {
        return;
    }

    safe_udc = (udc < svpwm->udc_min) ? svpwm->udc_min : udc;
    FOC_SVPWM_CalcCore(svpwm, u_ab, 1.0f / safe_udc);
}

/**
  * @brief  直接对接 FOC_Vbus_t 的高速无除法 SVPWM 解算
  */
void FOC_SVPWM_CalcFromVbus(FOC_SVPWM_t *svpwm,
                            const FOC_AlphaBeta_t *u_ab,
                            const FOC_Vbus_t *vbus)
{
    if ((svpwm == NULL) || (u_ab == NULL))
    {
        return;
    }

    FOC_SVPWM_CalcCore(svpwm, u_ab, FOC_Vbus_GetInvSafeVoltage(vbus));
}
