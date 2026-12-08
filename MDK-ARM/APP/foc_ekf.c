/**
  ******************************************************************************
  * @file    foc_ekf.c
  * @brief   表贴式 PMSM 4 阶稀疏对称扩展卡尔曼滤波 (EKF) 高速实现
  ******************************************************************************
  */

#include "foc_ekf.h"
#include <math.h>
#include <string.h>

/* 内部数学常量 */
#define FOC_EKF_RAD_TO_DEG      (57.2957795130823208768f)
#define FOC_EKF_ONE_BY_SQRT3    (0.57735026918962576451f)
#define FOC_EKF_TWO_THIRDS      (0.66666666666666666667f)
#define FOC_EKF_ONE_THIRD       (0.33333333333333333333f)

/**
  * @brief  内部辅助：将电角度规范化到 [0, 2*pi)
  */
__STATIC_INLINE float FOC_EkfWrap2Pi(float rad)
{
    while (rad >= FOC_TWO_PI)
    {
        rad -= FOC_TWO_PI;
    }
    while (rad < 0.0f)
    {
        rad += FOC_TWO_PI;
    }
    return rad;
}

/**
  * @brief  内部辅助：软饱和符号函数 clamp(i / i_th, -1, 1)，消除零点死区抖动
  */
__STATIC_INLINE float FOC_EkfSoftSign(float val, float inv_th)
{
    float s = val * inv_th;
    if (s > 1.0f)
    {
        return 1.0f;
    }
    if (s < -1.0f)
    {
        return -1.0f;
    }
    return s;
}

/**
  * @brief  更新电机物理参数并预计算精确零阶保持指数离散系数
  */
void FOC_EKF_SetMotorParams(FOC_EKF_t *ekf,
                            float rs_ohm,
                            float ls_h,
                            float flux_wb,
                            float v_dead_phase)
{
    float ratio;

    if (ekf == NULL)
    {
        return;
    }

    if (rs_ohm < 0.005f)
    {
        rs_ohm = 0.005f;
    }
    if (ls_h < 0.000005f)
    {
        ls_h = 0.000005f;
    }
    if (flux_wb < 0.0001f)
    {
        flux_wb = 0.0001f;
    }
    if (v_dead_phase < 0.0f)
    {
        v_dead_phase = 0.0f;
    }

    ekf->rs_ohm       = rs_ohm;
    ekf->ls_h         = ls_h;
    ekf->flux_wb      = flux_wb;
    ekf->v_dead_phase = v_dead_phase;

    /* 精确指数零阶保持离散化：
     *   a_d = exp(-Rs * Ts / Ls)
     *   b_d = (1 - a_d) / Rs    （当 ratio 极小时退化为 Ts / Ls）
     */
    ratio = (rs_ohm * ekf->dt_sec) / ls_h;
    if (ratio < 0.001f)
    {
        ekf->a_d = 1.0f - ratio;
        ekf->b_d = ekf->dt_sec / ls_h;
    }
    else
    {
        ekf->a_d = expf(-ratio);
        ekf->b_d = (1.0f - ekf->a_d) / rs_ohm;
    }

    ekf->k_flux = ekf->b_d * flux_wb;
}

/**
  * @brief  复位 EKF 状态与协方差矩阵 P
  */
void FOC_EKF_Reset(FOC_EKF_t *ekf, float init_theta, float init_omega_e)
{
    if (ekf == NULL)
    {
        return;
    }

    ekf->i_alpha_est    = 0.0f;
    ekf->i_beta_est     = 0.0f;
    ekf->omega_e_est    = init_omega_e;
    ekf->theta_e_est    = FOC_EkfWrap2Pi(init_theta);
    ekf->theta_e_deg    = ekf->theta_e_est * FOC_EKF_RAD_TO_DEG;
    ekf->speed_rpm_raw  = init_omega_e * ekf->inv_pp_rad_to_rpm;
    ekf->speed_rpm_filt = ekf->speed_rpm_raw;

    ekf->p00 = FOC_EKF_INIT_P_I;
    ekf->p01 = 0.0f;
    ekf->p02 = 0.0f;
    ekf->p03 = 0.0f;
    ekf->p11 = FOC_EKF_INIT_P_I;
    ekf->p12 = 0.0f;
    ekf->p13 = 0.0f;
    ekf->p22 = FOC_EKF_INIT_P_OMEGA;
    ekf->p23 = 0.0f;
    ekf->p33 = FOC_EKF_INIT_P_THETA;

    ekf->innov_alpha    = 0.0f;
    ekf->innov_beta     = 0.0f;
    ekf->angle_err_deg  = 0.0f;
    ekf->speed_err_rpm  = 0.0f;
}

/**
  * @brief  初始化 4 阶 EKF 观测器
  */
void FOC_EKF_Init(FOC_EKF_t *ekf, float dt_sec, uint8_t pole_pairs)
{
    if (ekf == NULL)
    {
        return;
    }

    memset(ekf, 0, sizeof(FOC_EKF_t));
    ekf->dt_sec            = (dt_sec > 0.0f) ? dt_sec : FOC_PWM_DT_SEC;
    ekf->pole_pairs        = (pole_pairs > 0U) ? pole_pairs : FOC_EKF_DEFAULT_POLE_PAIRS;
    ekf->inv_pp_rad_to_rpm = 60.0f / (FOC_TWO_PI * (float)ekf->pole_pairs);

    ekf->enable_dt_comp    = 1U;
    ekf->q_i               = FOC_EKF_DEFAULT_Q_I;
    ekf->q_omega           = FOC_EKF_DEFAULT_Q_OMEGA;
    ekf->q_theta           = FOC_EKF_DEFAULT_Q_THETA;
    ekf->r_i               = FOC_EKF_DEFAULT_R_I;

    FOC_EKF_SetMotorParams(ekf,
                           FOC_EKF_DEFAULT_RS_OHM,
                           FOC_EKF_DEFAULT_LS_H,
                           FOC_EKF_DEFAULT_FLUX_WB,
                           FOC_EKF_DEFAULT_VDEAD_V);

    FOC_EKF_Reset(ekf, 0.0f, 0.0f);
}

/**
  * @brief  20 kHz 4 阶稀疏对称 EKF 预测与更新（单次约 3~5 us @ 170 MHz Cortex-M4F + CORDIC）
  */
void FOC_EKF_Update20kHz(FOC_EKF_t *ekf,
                         const FOC_AlphaBeta_t *u_ab_prev,
                         const FOC_AlphaBeta_t *i_ab_meas,
                         const FOC_ABC_t *i_abc_meas)
{
    FOC_SinCos_t sc;
    float u_alpha;
    float u_beta;
    float a_d;
    float b_d;
    float k_flux;
    float dt;
    float w_prev;
    float s_th;
    float c_th;

    /* 先验状态预测 */
    float ia_p;
    float ib_p;
    float w_p;
    float th_p;

    /* 稀疏雅可比非零项 */
    float f02, f03;
    float f12, f13;

    /* 协方差中间量 A = F * P 与先验对称矩阵 P^- */
    float p00, p01, p02, p03, p11, p12, p13, p22, p23, p33;
    float a00, a01, a02, a03;
    float a10, a11, a12, a13;
    float a30, a31, a32, a33;
    float np00, np01, np02, np03, np11, np12, np13, np22, np23, np33;

    /* 新息、2x2 解析求逆与 4x2 卡尔曼增益 */
    float v0, v1;
    float s00, s01, s11, det, inv_det;
    float k00, k01, k10, k11, k20, k21, k30, k31;

    if ((ekf == NULL) || (u_ab_prev == NULL) || (i_ab_meas == NULL))
    {
        return;
    }

    /* =========================================================================
     * 1. 输入电压预处理：三相光滑死区压降补偿（还原绕组真实有效电压）
     * ========================================================================= */
    u_alpha = u_ab_prev->alpha;
    u_beta  = u_ab_prev->beta;

    if ((ekf->enable_dt_comp != 0U) && (i_abc_meas != NULL) && (ekf->v_dead_phase > 0.0f))
    {
        const float inv_th = 1.0f / FOC_EKF_DT_SOFT_I_A;
        float du_a = -ekf->v_dead_phase * FOC_EkfSoftSign(i_abc_meas->a, inv_th);
        float du_b = -ekf->v_dead_phase * FOC_EkfSoftSign(i_abc_meas->b, inv_th);
        float du_c = -ekf->v_dead_phase * FOC_EkfSoftSign(i_abc_meas->c, inv_th);

        /* 等幅 Clark 投影到 Alpha-Beta 静止坐标系 */
        u_alpha += (FOC_EKF_TWO_THIRDS * du_a) - (FOC_EKF_ONE_THIRD * (du_b + du_c));
        u_beta  += FOC_EKF_ONE_BY_SQRT3 * (du_b - du_c);
    }

    ekf->u_alpha_eff = u_alpha;
    ekf->u_beta_eff  = u_beta;

    /* =========================================================================
     * 2. 状态先验预测 x^- = f(x, u)（硬件 CORDIC 算 sin/cos）
     * ========================================================================= */
    a_d    = ekf->a_d;
    b_d    = ekf->b_d;
    k_flux = ekf->k_flux;
    dt     = ekf->dt_sec;
    w_prev = ekf->omega_e_est;

    FOC_CORDIC_SinCos(ekf->theta_e_est, &sc);
    s_th = sc.sin_val;
    c_th = sc.cos_val;

    ia_p = (a_d * ekf->i_alpha_est) + (b_d * u_alpha) + (k_flux * w_prev * s_th);
    ib_p = (a_d * ekf->i_beta_est)  + (b_d * u_beta)  - (k_flux * w_prev * c_th);
    w_p  = w_prev;
    th_p = FOC_EkfWrap2Pi(ekf->theta_e_est + (w_prev * dt));

    /* =========================================================================
     * 3. 稀疏雅可比 F 与对称协方差预测 P^- = F * P * F^T + Q
     *    F = [ a_d   0    f02   f03 ]
     *        [  0   a_d   f12   f13 ]
     *        [  0    0     1     0  ]
     *        [  0    0    dt     1  ]
     * ========================================================================= */
    f02 =  k_flux * s_th;
    f03 =  k_flux * w_prev * c_th;
    f12 = -k_flux * c_th;
    f13 =  k_flux * w_prev * s_th;

    p00 = ekf->p00; p01 = ekf->p01; p02 = ekf->p02; p03 = ekf->p03;
                    p11 = ekf->p11; p12 = ekf->p12; p13 = ekf->p13;
                                    p22 = ekf->p22; p23 = ekf->p23;
                                                    p33 = ekf->p33;

    /* A = F * P（第 2 行直接等于 P 的第 2 行 [p02, p12, p22, p23]，免算） */
    a00 = (a_d * p00) + (f02 * p02) + (f03 * p03);
    a01 = (a_d * p01) + (f02 * p12) + (f03 * p13);
    a02 = (a_d * p02) + (f02 * p22) + (f03 * p23);
    a03 = (a_d * p03) + (f02 * p23) + (f03 * p33);

    a10 = (a_d * p01) + (f12 * p02) + (f13 * p03);
    a11 = (a_d * p11) + (f12 * p12) + (f13 * p13);
    a12 = (a_d * p12) + (f12 * p22) + (f13 * p23);
    a13 = (a_d * p13) + (f12 * p23) + (f13 * p33);

    a30 = (dt * p02) + p03;
    a31 = (dt * p12) + p13;
    a32 = (dt * p22) + p23;
    a33 = (dt * p23) + p33;

    /* P^- = A * F^T + Q（仅算对称上三角 10 元素） */
    np00 = (a00 * a_d) + (a02 * f02) + (a03 * f03) + ekf->q_i;
    np01 = (a01 * a_d) + (a02 * f12) + (a03 * f13);
    np02 = a02;
    np03 = (a02 * dt) + a03;

    np11 = (a11 * a_d) + (a12 * f12) + (a13 * f13) + ekf->q_i;
    np12 = a12;
    np13 = (a12 * dt) + a13;

    np22 = p22 + ekf->q_omega;
    np23 = (p22 * dt) + p23;

    np33 = (a32 * dt) + a33 + ekf->q_theta;

    /* 保持未用变量警告清零（a10/a30/a31 已由对称性省略） */
    (void)a10;
    (void)a30;
    (void)a31;

    /* =========================================================================
     * 4. 观测更新：S = H*P^-*H^T + R (2x2 解析求逆) -> K = P^-*H^T*S^-1
     * ========================================================================= */
    v0 = i_ab_meas->alpha - ia_p;
    v1 = i_ab_meas->beta  - ib_p;
    ekf->innov_alpha = v0;
    ekf->innov_beta  = v1;

    s00 = np00 + ekf->r_i;
    s01 = np01;
    s11 = np11 + ekf->r_i;
    det = (s00 * s11) - (s01 * s01);

    if (det <= 1e-12f)
    {
        /* 极端数值异常兜底：复位协方差防止 NaN 发散 */
        FOC_EKF_Reset(ekf, th_p, w_p);
        return;
    }

    inv_det = 1.0f / det;

    k00 = ((np00 * s11) - (np01 * s01)) * inv_det;
    k01 = ((np01 * s00) - (np00 * s01)) * inv_det;

    k10 = ((np01 * s11) - (np11 * s01)) * inv_det;
    k11 = ((np11 * s00) - (np01 * s01)) * inv_det;

    k20 = ((np02 * s11) - (np12 * s01)) * inv_det;
    k21 = ((np12 * s00) - (np02 * s01)) * inv_det;

    k30 = ((np03 * s11) - (np13 * s01)) * inv_det;
    k31 = ((np13 * s00) - (np03 * s01)) * inv_det;

    /* =========================================================================
     * 5. 状态后验更新 x = x^- + K * v 与协方差更新 P = (I - K*H) * P^-
     * ========================================================================= */
    ekf->i_alpha_est = ia_p + (k00 * v0) + (k01 * v1);
    ekf->i_beta_est  = ib_p + (k10 * v0) + (k11 * v1);
    ekf->omega_e_est = w_p  + (k20 * v0) + (k21 * v1);
    ekf->theta_e_est = FOC_EkfWrap2Pi(th_p + (k30 * v0) + (k31 * v1));

    /* 电角速度安全限幅防极端毛刺拉飞 */
    if (ekf->omega_e_est > FOC_EKF_MAX_OMEGA_E)
    {
        ekf->omega_e_est = FOC_EKF_MAX_OMEGA_E;
    }
    else if (ekf->omega_e_est < -FOC_EKF_MAX_OMEGA_E)
    {
        ekf->omega_e_est = -FOC_EKF_MAX_OMEGA_E;
    }

    ekf->p00 = np00 - ((k00 * np00) + (k01 * np01));
    ekf->p01 = np01 - ((k00 * np01) + (k01 * np11));
    ekf->p02 = np02 - ((k00 * np02) + (k01 * np12));
    ekf->p03 = np03 - ((k00 * np03) + (k01 * np13));

    ekf->p11 = np11 - ((k10 * np01) + (k11 * np11));
    ekf->p12 = np12 - ((k10 * np02) + (k11 * np12));
    ekf->p13 = np13 - ((k10 * np03) + (k11 * np13));

    ekf->p22 = np22 - ((k20 * np02) + (k21 * np12));
    ekf->p23 = np23 - ((k20 * np03) + (k21 * np13));

    ekf->p33 = np33 - ((k30 * np03) + (k31 * np13));

    /* 对角正定下限保护，杜绝长期运行协方差坍缩为负数 */
    if (ekf->p00 < 1e-7f) { ekf->p00 = 1e-7f; }
    if (ekf->p11 < 1e-7f) { ekf->p11 = 1e-7f; }
    if (ekf->p22 < 1e-4f) { ekf->p22 = 1e-4f; }
    if (ekf->p33 < 1e-7f) { ekf->p33 = 1e-7f; }

    /* =========================================================================
     * 6. 输出工程物理量（角度 deg、瞬时转速与滤波转速 RPM）
     * ========================================================================= */
    ekf->theta_e_deg     = ekf->theta_e_est * FOC_EKF_RAD_TO_DEG;
    ekf->speed_rpm_raw   = ekf->omega_e_est * ekf->inv_pp_rad_to_rpm;
    ekf->speed_rpm_filt += FOC_EKF_SPEED_LPF_ALPHA * (ekf->speed_rpm_raw - ekf->speed_rpm_filt);
}

/**
  * @brief  影子模式精度比对：计算 EKF 相对编码器真值的最短环绕电角度误差 (-180° ~ +180°)
  */
void FOC_EKF_CompareWithEncoder(FOC_EKF_t *ekf, float enc_elec_rad, float enc_speed_rpm)
{
    float diff_rad;

    if (ekf == NULL)
    {
        return;
    }

    diff_rad = ekf->theta_e_est - enc_elec_rad;
    while (diff_rad > FOC_PI)
    {
        diff_rad -= FOC_TWO_PI;
    }
    while (diff_rad < -FOC_PI)
    {
        diff_rad += FOC_TWO_PI;
    }

    ekf->angle_err_deg = diff_rad * FOC_EKF_RAD_TO_DEG;
    ekf->speed_err_rpm = ekf->speed_rpm_filt - enc_speed_rpm;
}
