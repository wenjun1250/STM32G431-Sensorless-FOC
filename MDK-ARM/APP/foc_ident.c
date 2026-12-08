/**
  ******************************************************************************
  * @file    foc_ident.c
  * @brief   PMSM 高精度电机参数自动辨识实现（Rs / V_dead / Ls / psi_f / KV）
  ******************************************************************************
  */

#include "foc_ident.h"
#include <math.h>
#include <string.h>

/* 数学常量 */
#define FOC_IDENT_FOUR_BY_PI    (1.27323954473516268615f)   /* 4 / pi：旋转基波等效死区投影系数 */
#define FOC_IDENT_SQRT_1P5      (1.22474487139158904910f)   /* sqrt(3/2)：相峰值磁链转线电压有效值系数 */
#define FOC_IDENT_TWO_PI        (6.28318530717958647692f)

/**
  * @brief  内部辅助：清零阶段累加器与四相位统计
  */
static void FOC_IdentResetAcc(FOC_Ident_t *id)
{
    uint8_t i;

    id->acc_a   = 0.0f;
    id->acc_b   = 0.0f;
    id->acc_c   = 0.0f;
    id->acc_d   = 0.0f;
    id->acc_e   = 0.0f;
    id->acc_cnt = 0U;

    for (i = 0U; i < 4U; i++)
    {
        id->phase_sum[i] = 0.0f;
        id->phase_cnt[i] = 0U;
    }
}

/**
  * @brief  内部辅助：由四相位统计求精确峰峰值 ΔI_pp 与最小瞬时电流 i_min
  */
static uint8_t FOC_IdentCalcFourPhasePP(const FOC_Ident_t *id, float *di_pp_out, float *i_min_out)
{
    float   avg[4];
    float   v_min;
    float   v_max;
    uint8_t i;

    for (i = 0U; i < 4U; i++)
    {
        if (id->phase_cnt[i] == 0U)
        {
            return 0U;
        }
        avg[i] = id->phase_sum[i] / (float)id->phase_cnt[i];
    }

    v_min = avg[0];
    v_max = avg[0];
    for (i = 1U; i < 4U; i++)
    {
        if (avg[i] < v_min)
        {
            v_min = avg[i];
        }
        if (avg[i] > v_max)
        {
            v_max = avg[i];
        }
    }

    *di_pp_out = v_max - v_min;
    *i_min_out = v_min;
    return 1U;
}

/**
  * @brief  内部辅助：计算反电动势矢量模长 |E| (V)
  * @note   同时兼容有感 Id=0 与未来无感开环 I/F（含任意功角 delta 与交叉耦合项）
  */
static float FOC_IdentCalcBemfMag(float ud,
                                  float uq,
                                  float id_a,
                                  float iq_a,
                                  float omega_e,
                                  float rs_ohm,
                                  float ls_h,
                                  float v_dead_phase)
{
    float v_dt_rot = FOC_IDENT_FOUR_BY_PI * v_dead_phase;
    float uq_eff   = uq;
    float ed;
    float eq;

    /* 旋转基波死区电压修正（正转 Iq > 0 时驱动器吃掉 +v_dt_rot，实际绕组电压更低） */
    if (iq_a > 0.05f)
    {
        uq_eff = uq - v_dt_rot;
    }
    else if (iq_a < -0.05f)
    {
        uq_eff = uq + v_dt_rot;
    }

    ed = ud     - (rs_ohm * id_a) + (omega_e * ls_h * iq_a);
    eq = uq_eff - (rs_ohm * iq_a) - (omega_e * ls_h * id_a);

    return sqrtf((ed * ed) + (eq * eq));
}

/**
  * @brief  初始化参数辨识模块
  */
void FOC_Ident_Init(FOC_Ident_t *id, uint8_t pole_pairs)
{
    if (id == NULL)
    {
        return;
    }

    memset(id, 0, sizeof(FOC_Ident_t));
    id->pole_pairs = (pole_pairs > 0U) ? pole_pairs : 7U;
    id->stage      = FOC_IDENT_STAGE_IDLE;
    id->err_code   = FOC_IDENT_ERR_NONE;

    FOC_PID_Init(&id->pid_static_id,
                 FOC_IDENT_RS_PI_KP,
                 FOC_IDENT_RS_PI_KI,
                 0.0f,
                 FOC_PWM_DT_SEC,
                 -FOC_IDENT_RS_MAX_U_V,
                 FOC_IDENT_RS_MAX_U_V);
}

/**
  * @brief  启动一轮完整的 5 阶段高精度参数自动辨识
  */
void FOC_Ident_Start(FOC_Ident_t *id, uint8_t pole_pairs)
{
    if (id == NULL)
    {
        return;
    }

    id->pole_pairs     = (pole_pairs > 0U) ? pole_pairs : 7U;
    id->stage          = FOC_IDENT_STAGE_RS_ALIGN;
    id->err_code       = FOC_IDENT_ERR_NONE;
    id->is_valid       = 0U;
    id->tick           = 0U;

    id->rs_ohm         = 0.0f;
    id->v_dt_d         = 0.0f;
    id->v_dead_phase   = 0.0f;
    id->ls_h           = 0.0f;
    id->ls_uh          = 0.0f;
    id->flux_wb        = 0.0f;
    id->flux_mwb       = 0.0f;
    id->flux_single_wb = 0.0f;
    id->est_kv         = 0.0f;
    id->rec_cur_kp     = 0.0f;
    id->rec_cur_ki     = 0.0f;

    id->ls_bias_u      = 0.0f;
    id->ls_inj_u       = FOC_IDENT_LS_INIT_INJ_V;
    id->ls_di_pp       = 0.0f;
    id->ls_i_min       = 0.0f;
    id->ls_retry_cnt   = 0U;

    FOC_PID_Reset(&id->pid_static_id);
    FOC_IdentResetAcc(id);
}

/**
  * @brief  判断是否处于静态辨识阶段（阶段 1~7）
  */
uint8_t FOC_Ident_IsStaticPhase(const FOC_Ident_t *id)
{
    if (id == NULL)
    {
        return 0U;
    }

    if ((id->stage >= FOC_IDENT_STAGE_RS_ALIGN) && (id->stage <= FOC_IDENT_STAGE_LS_MEAS))
    {
        return 1U;
    }
    return 0U;
}

/**
  * @brief  判断是否处于旋转磁链辨识阶段（阶段 8~11）
  */
uint8_t FOC_Ident_IsFluxPhase(const FOC_Ident_t *id, float *target_rpm_out)
{
    if (id == NULL)
    {
        return 0U;
    }

    if ((id->stage == FOC_IDENT_STAGE_FLUX_SPIN_1) || (id->stage == FOC_IDENT_STAGE_FLUX_MEAS_1))
    {
        if (target_rpm_out != NULL)
        {
            *target_rpm_out = FOC_IDENT_FLUX_RPM1;
        }
        return 1U;
    }

    if ((id->stage == FOC_IDENT_STAGE_FLUX_SPIN_2) || (id->stage == FOC_IDENT_STAGE_FLUX_MEAS_2))
    {
        if (target_rpm_out != NULL)
        {
            *target_rpm_out = FOC_IDENT_FLUX_RPM2;
        }
        return 1U;
    }

    return 0U;
}

/**
  * @brief  20 kHz 静态辨识步进（强制 theta_e = 0.0f，测 Rs、V_dead、Ls）
  */
FOC_IdentStage_t FOC_Ident_StepStatic20kHz(FOC_Ident_t *id,
                                           float i_alpha_raw,
                                           FOC_DQ_t *u_dq_out,
                                           float *theta_out)
{
    if ((id == NULL) || (u_dq_out == NULL) || (theta_out == NULL))
    {
        return FOC_IDENT_STAGE_ERROR;
    }

    /* 静态阶段铁律：强行写死电角度 = 0.0f，绝不读编码器，纯电磁吸合锁死物理零位 */
    *theta_out  = 0.0f;
    u_dq_out->d = 0.0f;
    u_dq_out->q = 0.0f;

    switch (id->stage)
    {
        case FOC_IDENT_STAGE_RS_ALIGN:
        {
            /* 1. 强行电锁死预定位：稳流 Id1 = 1.0 A，静置 300 ms 待机械晃动完全阻尼归零 */
            u_dq_out->d = FOC_PID_Update(&id->pid_static_id, FOC_IDENT_RS_I1_A, i_alpha_raw);
            id->tick++;
            if (id->tick >= FOC_IDENT_RS_ALIGN_TICKS)
            {
                id->tick = 0U;
                FOC_IdentResetAcc(id);
                id->stage = FOC_IDENT_STAGE_RS_MEAS_1;
            }
            break;
        }

        case FOC_IDENT_STAGE_RS_MEAS_1:
        {
            /* 2. 点 1 (1.0 A) 稳态均值采集 100 ms */
            float ud = FOC_PID_Update(&id->pid_static_id, FOC_IDENT_RS_I1_A, i_alpha_raw);
            u_dq_out->d = ud;

            id->acc_a += i_alpha_raw;
            id->acc_b += ud;
            id->acc_cnt++;
            id->tick++;

            if (id->tick >= FOC_IDENT_RS_MEAS1_TICKS)
            {
                float inv_n   = 1.0f / (float)id->acc_cnt;
                id->rs_i1_avg = id->acc_a * inv_n;
                id->rs_u1_avg = id->acc_b * inv_n;
                id->tick      = 0U;
                FOC_IdentResetAcc(id);
                id->stage     = FOC_IDENT_STAGE_RS_SETTLE_2;
            }
            break;
        }

        case FOC_IDENT_STAGE_RS_SETTLE_2:
        {
            /* 3. 切至点 2 (3.0 A) 等待 80 ms 电流稳定 */
            u_dq_out->d = FOC_PID_Update(&id->pid_static_id, FOC_IDENT_RS_I2_A, i_alpha_raw);
            id->tick++;
            if (id->tick >= FOC_IDENT_RS_SETTLE2_TICKS)
            {
                id->tick = 0U;
                FOC_IdentResetAcc(id);
                id->stage = FOC_IDENT_STAGE_RS_MEAS_2;
            }
            break;
        }

        case FOC_IDENT_STAGE_RS_MEAS_2:
        {
            /* 4. 点 2 (3.0 A) 稳态均值采集 100 ms，差分消死区解算 Rs 与单相 V_dead */
            float ud = FOC_PID_Update(&id->pid_static_id, FOC_IDENT_RS_I2_A, i_alpha_raw);
            u_dq_out->d = ud;

            id->acc_a += i_alpha_raw;
            id->acc_b += ud;
            id->acc_cnt++;
            id->tick++;

            if (id->tick >= FOC_IDENT_RS_MEAS2_TICKS)
            {
                float inv_n = 1.0f / (float)id->acc_cnt;
                float di;
                float du;

                id->rs_i2_avg = id->acc_a * inv_n;
                id->rs_u2_avg = id->acc_b * inv_n;

                di = id->rs_i2_avg - id->rs_i1_avg;
                du = id->rs_u2_avg - id->rs_u1_avg;

                if ((di < 0.5f) || (du <= 0.005f))
                {
                    id->err_code = FOC_IDENT_ERR_RS_RANGE;
                    id->stage    = FOC_IDENT_STAGE_ERROR;
                    break;
                }

                id->rs_ohm = du / di;
                id->v_dt_d = id->rs_u1_avg - (id->rs_ohm * id->rs_i1_avg);
                if (id->v_dt_d < 0.0f)
                {
                    id->v_dt_d = 0.0f;
                }

                /* 等幅 Clark/Park 投影修正：静止 theta_e=0 时 V_dt_d = (4/3)*V_dead -> 单相 V_dead = (3/4)*V_dt_d */
                id->v_dead_phase = 0.75f * id->v_dt_d;

                if ((id->rs_ohm < FOC_IDENT_VALID_RS_MIN) || (id->rs_ohm > FOC_IDENT_VALID_RS_MAX))
                {
                    id->err_code = FOC_IDENT_ERR_RS_RANGE;
                    id->stage    = FOC_IDENT_STAGE_ERROR;
                    break;
                }

                if (id->v_dead_phase > FOC_IDENT_VALID_VDEAD_MAX)
                {
                    id->err_code = FOC_IDENT_ERR_VDEAD_RANGE;
                    id->stage    = FOC_IDENT_STAGE_ERROR;
                    break;
                }

                id->tick  = 0U;
                FOC_IdentResetAcc(id);
                id->stage = FOC_IDENT_STAGE_LS_BIAS_SETTLE;
            }
            break;
        }

        case FOC_IDENT_STAGE_LS_BIAS_SETTLE:
        {
            /* 5. 用稳流器精准稳在 2.0 A 并锁存实际静态偏置电压 ls_bias_u，确保后续方波三相绝不过零 */
            float ud = FOC_PID_Update(&id->pid_static_id, FOC_IDENT_LS_BIAS_I_A, i_alpha_raw);
            u_dq_out->d = ud;

            if (id->tick >= (FOC_IDENT_LS_BIAS_SETTLE_TICKS / 2U))
            {
                id->acc_a += ud;
                id->acc_cnt++;
            }
            id->tick++;

            if (id->tick >= FOC_IDENT_LS_BIAS_SETTLE_TICKS)
            {
                id->ls_bias_u    = (id->acc_cnt > 0U) ? (id->acc_a / (float)id->acc_cnt) : ud;
                id->ls_inj_u     = FOC_IDENT_LS_INIT_INJ_V;
                id->ls_retry_cnt = 0U;
                id->tick         = 0U;
                FOC_IdentResetAcc(id);
                id->stage        = FOC_IDENT_STAGE_LS_PROBE;
            }
            break;
        }

        case FOC_IDENT_STAGE_LS_PROBE:
        {
            /* 6. 5 kHz 四相位方波试探 ([+U,+U,-U,-U])：自动调整注入幅值使 ΔI_pp 落在安全甜区且三相不过零 */
            uint32_t phase = id->tick & 3U;
            float    sign  = (phase < 2U) ? 1.0f : -1.0f;

            u_dq_out->d = id->ls_bias_u + (sign * id->ls_inj_u);

            if (id->tick >= FOC_IDENT_LS_PROBE_SKIP_TICKS)
            {
                id->phase_sum[phase] += i_alpha_raw;
                id->phase_cnt[phase]++;
            }
            id->tick++;

            if (id->tick >= FOC_IDENT_LS_PROBE_TICKS)
            {
                float di_pp = 0.0f;
                float i_min = 0.0f;

                if (FOC_IdentCalcFourPhasePP(id, &di_pp, &i_min) == 0U)
                {
                    id->err_code = FOC_IDENT_ERR_LS_RANGE;
                    id->stage    = FOC_IDENT_STAGE_ERROR;
                    break;
                }

                id->ls_di_pp = di_pp;
                id->ls_i_min = i_min;

                /* 若响应过大或接近三相过零区 (Ia < 0.5A)，或响应过小，则自动缩放注入幅值重试 */
                if (((i_min < FOC_IDENT_LS_MIN_INST_I_A) || (di_pp > FOC_IDENT_LS_MAX_DIPP_A) || (di_pp < FOC_IDENT_LS_MIN_DIPP_A)) &&
                    (id->ls_retry_cnt < FOC_IDENT_LS_MAX_RETRIES))
                {
                    float next_u;

                    if (di_pp < 0.05f)
                    {
                        next_u = id->ls_inj_u * 2.0f;
                    }
                    else
                    {
                        next_u = id->ls_inj_u * (FOC_IDENT_LS_TARGET_DIPP_A / di_pp);
                    }

                    if (next_u < FOC_IDENT_LS_MIN_INJ_V)
                    {
                        next_u = FOC_IDENT_LS_MIN_INJ_V;
                    }
                    else if (next_u > FOC_IDENT_LS_MAX_INJ_V)
                    {
                        next_u = FOC_IDENT_LS_MAX_INJ_V;
                    }

                    id->ls_inj_u = next_u;
                    id->ls_retry_cnt++;
                    id->tick = 0U;
                    FOC_IdentResetAcc(id);
                }
                else
                {
                    id->tick = 0U;
                    FOC_IdentResetAcc(id);
                    id->stage = FOC_IDENT_STAGE_LS_MEAS;
                }
            }
            break;
        }

        case FOC_IDENT_STAGE_LS_MEAS:
        {
            /* 7. 5 kHz 四相位精测 100 ms (500 周期均值)，严格 arctanh 公式扣电阻衰减解算 Ls */
            uint32_t phase = id->tick & 3U;
            float    sign  = (phase < 2U) ? 1.0f : -1.0f;

            u_dq_out->d = id->ls_bias_u + (sign * id->ls_inj_u);

            if (id->tick >= FOC_IDENT_LS_MEAS_SKIP_TICKS)
            {
                id->phase_sum[phase] += i_alpha_raw;
                id->phase_cnt[phase]++;
            }
            id->tick++;

            if (id->tick >= FOC_IDENT_LS_MEAS_TICKS)
            {
                float di_pp = 0.0f;
                float i_min = 0.0f;
                float x;
                float ls_calc;

                if (FOC_IdentCalcFourPhasePP(id, &di_pp, &i_min) == 0U)
                {
                    id->err_code = FOC_IDENT_ERR_LS_RANGE;
                    id->stage    = FOC_IDENT_STAGE_ERROR;
                    break;
                }

                id->ls_di_pp = di_pp;
                id->ls_i_min = i_min;

                if (di_pp < 0.05f)
                {
                    id->err_code = FOC_IDENT_ERR_LS_RANGE;
                    id->stage    = FOC_IDENT_STAGE_ERROR;
                    break;
                }

                /* 严格一阶 RL 方波稳态解析解：
                 *   x = (Rs * ΔI_pp) / (2 * U_inj)
                 *   Ls = (Rs * Th) / (2 * arctanh(x))，其中 arctanh(x) = 0.5 * ln((1+x)/(1-x))
                 */
                x = (id->rs_ohm * di_pp) / (2.0f * id->ls_inj_u);
                if (x >= 0.95f)
                {
                    id->err_code = FOC_IDENT_ERR_LS_RANGE;
                    id->stage    = FOC_IDENT_STAGE_ERROR;
                    break;
                }
                else if (x < 0.005f)
                {
                    /* 小 x 时用等价展开 (1 - x^2 / 3) 避免 logf(1+x) 浮点舍入损失 */
                    ls_calc = ((id->ls_inj_u * FOC_IDENT_LS_HALF_PERIOD_S) / di_pp) * (1.0f - ((x * x) * 0.33333334f));
                }
                else
                {
                    float atanh_x = 0.5f * logf((1.0f + x) / (1.0f - x));
                    ls_calc = (id->rs_ohm * FOC_IDENT_LS_HALF_PERIOD_S) / (2.0f * atanh_x);
                }

                if ((ls_calc < FOC_IDENT_VALID_LS_MIN) || (ls_calc > FOC_IDENT_VALID_LS_MAX))
                {
                    id->err_code = FOC_IDENT_ERR_LS_RANGE;
                    id->stage    = FOC_IDENT_STAGE_ERROR;
                    break;
                }

                id->ls_h  = ls_calc;
                id->ls_uh = ls_calc * 1000000.0f;

                /* 静态部分完成，转入旋转磁链辨识阶段 (600 RPM -> 1400 RPM) */
                id->tick  = 0U;
                FOC_IdentResetAcc(id);
                id->stage = FOC_IDENT_STAGE_FLUX_SPIN_1;
            }
            break;
        }

        default:
            break;
    }

    return id->stage;
}

/**
  * @brief  20 kHz 旋转磁链辨识步进（阶段 8~11：双转速反电动势矢量模长差分法）
  */
FOC_IdentStage_t FOC_Ident_StepFlux20kHz(FOC_Ident_t *id,
                                         const FOC_DQ_t *u_dq_cmd,
                                         const FOC_DQ_t *i_dq_filt,
                                         float mech_rad_s)
{
    float omega_e;

    if ((id == NULL) || (u_dq_cmd == NULL) || (i_dq_filt == NULL))
    {
        return FOC_IDENT_STAGE_ERROR;
    }

    omega_e = mech_rad_s * (float)id->pole_pairs;

    switch (id->stage)
    {
        case FOC_IDENT_STAGE_FLUX_SPIN_1:
        {
            /* 8. 等待速度环平滑加速并稳在 600 RPM */
            id->tick++;
            if (id->tick >= FOC_IDENT_FLUX_SETTLE1_TICKS)
            {
                id->tick = 0U;
                FOC_IdentResetAcc(id);
                id->stage = FOC_IDENT_STAGE_FLUX_MEAS_1;
            }
            break;
        }

        case FOC_IDENT_STAGE_FLUX_MEAS_1:
        {
            /* 9. 600 RPM 稳态采样 300 ms，累加 Ud/Uq/Id/Iq/omega_e */
            id->acc_a += u_dq_cmd->d;
            id->acc_b += u_dq_cmd->q;
            id->acc_c += i_dq_filt->d;
            id->acc_d += i_dq_filt->q;
            id->acc_e += omega_e;
            id->acc_cnt++;
            id->tick++;

            if (id->tick >= FOC_IDENT_FLUX_MEAS1_TICKS)
            {
                float inv_n = 1.0f / (float)id->acc_cnt;
                float ud1   = id->acc_a * inv_n;
                float uq1   = id->acc_b * inv_n;
                float id1   = id->acc_c * inv_n;
                float iq1   = id->acc_d * inv_n;
                float we1   = id->acc_e * inv_n;

                id->flux_we1  = we1;
                id->flux_e1_v = FOC_IdentCalcBemfMag(ud1, uq1, id1, iq1, we1,
                                                     id->rs_ohm, id->ls_h, id->v_dead_phase);
                id->tick      = 0U;
                FOC_IdentResetAcc(id);
                id->stage     = FOC_IDENT_STAGE_FLUX_SPIN_2;
            }
            break;
        }

        case FOC_IDENT_STAGE_FLUX_SPIN_2:
        {
            /* 10. 等待速度环平滑升速并稳在 1400 RPM */
            id->tick++;
            if (id->tick >= FOC_IDENT_FLUX_SETTLE2_TICKS)
            {
                id->tick = 0U;
                FOC_IdentResetAcc(id);
                id->stage = FOC_IDENT_STAGE_FLUX_MEAS_2;
            }
            break;
        }

        case FOC_IDENT_STAGE_FLUX_MEAS_2:
        {
            /* 11. 1400 RPM 稳态采样 300 ms，反电动势矢量模长双速差分求精确 psi_f 与 KV */
            id->acc_a += u_dq_cmd->d;
            id->acc_b += u_dq_cmd->q;
            id->acc_c += i_dq_filt->d;
            id->acc_d += i_dq_filt->q;
            id->acc_e += omega_e;
            id->acc_cnt++;
            id->tick++;

            if (id->tick >= FOC_IDENT_FLUX_MEAS2_TICKS)
            {
                float inv_n = 1.0f / (float)id->acc_cnt;
                float ud2   = id->acc_a * inv_n;
                float uq2   = id->acc_b * inv_n;
                float id2   = id->acc_c * inv_n;
                float iq2   = id->acc_d * inv_n;
                float we2   = id->acc_e * inv_n;
                float d_we;
                float d_e;
                float flux_calc;

                id->flux_we2  = we2;
                id->flux_e2_v = FOC_IdentCalcBemfMag(ud2, uq2, id2, iq2, we2,
                                                     id->rs_ohm, id->ls_h, id->v_dead_phase);

                d_we = id->flux_we2 - id->flux_we1;
                d_e  = id->flux_e2_v - id->flux_e1_v;

                if ((d_we < 150.0f) || (d_e <= 0.05f))
                {
                    id->err_code = FOC_IDENT_ERR_FLUX_RANGE;
                    id->stage    = FOC_IDENT_STAGE_ERROR;
                    break;
                }

                flux_calc          = d_e / d_we;
                id->flux_single_wb = (we2 > 50.0f) ? (id->flux_e2_v / we2) : 0.0f;

                if ((flux_calc < FOC_IDENT_VALID_FLUX_MIN) || (flux_calc > FOC_IDENT_VALID_FLUX_MAX))
                {
                    id->err_code = FOC_IDENT_ERR_FLUX_RANGE;
                    id->stage    = FOC_IDENT_STAGE_ERROR;
                    break;
                }

                id->flux_wb    = flux_calc;
                id->flux_mwb   = flux_calc * 1000.0f;
                /* 线电压有效值等效 KV = 60 / (2*pi * Pn * sqrt(3/2) * psi_f) */
                id->est_kv     = 60.0f / (FOC_IDENT_TWO_PI * (float)id->pole_pairs * FOC_IDENT_SQRT_1P5 * flux_calc);

                /* 顺手按 500 Hz 安全带宽计算推荐电流环 PI 参数 */
                id->rec_cur_kp = FOC_IDENT_REC_BW_RAD_S * id->ls_h;
                id->rec_cur_ki = FOC_IDENT_REC_BW_RAD_S * id->rs_ohm;

                id->is_valid   = 1U;
                id->stage      = FOC_IDENT_STAGE_DONE;
            }
            break;
        }

        default:
            break;
    }

    return id->stage;
}
