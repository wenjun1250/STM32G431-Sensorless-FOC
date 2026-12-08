/**
  ******************************************************************************
  * @file    foc_sl_start.c
  * @brief   纯无感三段式启动与相角平滑融合实现（预定位 -> I/F 恒流加速 -> EKF 锁定 -> 无冲击融合）
  ******************************************************************************
  */

#include "foc_sl_start.h"
#include <math.h>
#include <string.h>

#define FOC_SL_RAD_TO_DEG       (57.2957795130823208768f)
#define FOC_SL_RPM_TO_RAD_S     (FOC_TWO_PI / 60.0f)

/**
  * @brief  内部辅助：角度规整到 [0, 2*pi)
  */
__STATIC_INLINE float FOC_SlWrap2Pi(float rad)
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
  * @brief  内部辅助：最短环绕角差 (-pi, +pi]
  */
__STATIC_INLINE float FOC_SlWrapPi(float rad)
{
    while (rad > FOC_PI)
    {
        rad -= FOC_TWO_PI;
    }
    while (rad < -FOC_PI)
    {
        rad += FOC_TWO_PI;
    }
    return rad;
}

/**
  * @brief  初始化纯无感启动模块
  */
void FOC_SlStart_Init(FOC_SlStart_t *sl, uint8_t pole_pairs)
{
    if (sl == NULL)
    {
        return;
    }

    memset(sl, 0, sizeof(FOC_SlStart_t));
    sl->pole_pairs = (pole_pairs > 0U) ? pole_pairs : 7U;
    sl->dir        = 1;
    sl->stage      = FOC_SL_STAGE_IDLE;
}

/**
  * @brief  启动一轮纯无感三段式启动
  */
void FOC_SlStart_Start(FOC_SlStart_t *sl, uint8_t pole_pairs, int8_t dir)
{
    if (sl == NULL)
    {
        return;
    }

    memset(sl, 0, sizeof(FOC_SlStart_t));
    sl->pole_pairs = (pole_pairs > 0U) ? pole_pairs : 7U;
    sl->dir        = (dir < 0) ? -1 : 1;
    sl->stage      = FOC_SL_STAGE_ALIGN;
}

/**
  * @brief  20 kHz 纯无感三段式启动与相角融合状态机步进
  */
FOC_SlStage_t FOC_SlStart_Step20kHz(FOC_SlStart_t *sl,
                                    FOC_EKF_t *ekf,
                                    float *id_ref_out,
                                    float *iq_ref_out,
                                    float *theta_out,
                                    uint8_t *run_ekf_out)
{
    float fdir;

    if ((sl == NULL) || (ekf == NULL) ||
        (id_ref_out == NULL) || (iq_ref_out == NULL) ||
        (theta_out == NULL) || (run_ekf_out == NULL))
    {
        return FOC_SL_STAGE_ERROR;
    }

    fdir         = (float)sl->dir;
    *id_ref_out  = 0.0f;
    *iq_ref_out  = 0.0f;
    *theta_out   = 0.0f;
    *run_ekf_out = 0U;

    switch (sl->stage)
    {
        case FOC_SL_STAGE_ALIGN:
        {
            /* Stage 1：软斜坡预定位（0 -> 1.5A @ 150 ms，再保持 200 ms），吸死转子至 0° 零位 */
            float id_cmd;

            if (sl->tick < FOC_SL_ALIGN_RAMP_TICKS)
            {
                id_cmd = FOC_SL_ALIGN_ID_A * ((float)sl->tick / (float)FOC_SL_ALIGN_RAMP_TICKS);
            }
            else
            {
                id_cmd = FOC_SL_ALIGN_ID_A;
            }

            *id_ref_out      = id_cmd;
            *iq_ref_out      = 0.0f;
            *theta_out       = 0.0f;
            *run_ekf_out     = 0U;
            sl->theta_if_rad = 0.0f;
            sl->theta_if_deg = 0.0f;
            sl->rpm_if       = 0.0f;
            sl->omega_e_if   = 0.0f;

            sl->tick++;
            if (sl->tick >= (FOC_SL_ALIGN_RAMP_TICKS + FOC_SL_ALIGN_HOLD_TICKS))
            {
                /* 预定位完成：同步将 EKF 初始角复位在 0°，正式切入 I/F 恒流加速 */
                FOC_EKF_Reset(ekf, 0.0f, 0.0f);
                sl->tick  = 0U;
                sl->stage = FOC_SL_STAGE_IF_RAMP;
            }
            break;
        }

        case FOC_SL_STAGE_IF_RAMP:
        {
            /* Stage 2：I/F 恒流开环匀加速强拖（Id=0, Iq=±1.0A，0 -> ±400 RPM），后台同步运行 EKF */
            float target_rpm = fdir * FOC_SL_IF_TARGET_RPM;
            float d_rpm      = FOC_SL_IF_ACCEL_RPM_S * FOC_PWM_DT_SEC;

            if (sl->dir > 0)
            {
                sl->rpm_if += d_rpm;
                if (sl->rpm_if >= target_rpm)
                {
                    sl->rpm_if      = target_rpm;
                    sl->tick        = 0U;
                    sl->lock_ok_cnt = 0U;
                    sl->stage       = FOC_SL_STAGE_LOCK_CHECK;
                }
            }
            else
            {
                sl->rpm_if -= d_rpm;
                if (sl->rpm_if <= target_rpm)
                {
                    sl->rpm_if      = target_rpm;
                    sl->tick        = 0U;
                    sl->lock_ok_cnt = 0U;
                    sl->stage       = FOC_SL_STAGE_LOCK_CHECK;
                }
            }

            sl->omega_e_if   = sl->rpm_if * FOC_SL_RPM_TO_RAD_S * (float)sl->pole_pairs;
            sl->theta_if_rad = FOC_SlWrap2Pi(sl->theta_if_rad + (sl->omega_e_if * FOC_PWM_DT_SEC));
            sl->theta_if_deg = sl->theta_if_rad * FOC_SL_RAD_TO_DEG;

            sl->delta_rad    = FOC_SlWrapPi(sl->theta_if_rad - ekf->theta_e_est);
            sl->delta_deg    = sl->delta_rad * FOC_SL_RAD_TO_DEG;

            *id_ref_out      = 0.0f;
            *iq_ref_out      = fdir * FOC_SL_IF_IQ_A;
            *theta_out       = sl->theta_if_rad;
            *run_ekf_out     = 1U;
            break;
        }

        case FOC_SL_STAGE_LOCK_CHECK:
        {
            /* Stage 3：恒速 400 RPM 强拖，纯无感自判 EKF 转速与功角均已稳定收敛 */
            float target_rpm = fdir * FOC_SL_IF_TARGET_RPM;
            float spd_diff;
            float abs_delta_deg;

            sl->rpm_if       = target_rpm;
            sl->omega_e_if   = sl->rpm_if * FOC_SL_RPM_TO_RAD_S * (float)sl->pole_pairs;
            sl->theta_if_rad = FOC_SlWrap2Pi(sl->theta_if_rad + (sl->omega_e_if * FOC_PWM_DT_SEC));
            sl->theta_if_deg = sl->theta_if_rad * FOC_SL_RAD_TO_DEG;

            sl->delta_rad    = FOC_SlWrapPi(sl->theta_if_rad - ekf->theta_e_est);
            sl->delta_deg    = sl->delta_rad * FOC_SL_RAD_TO_DEG;

            spd_diff      = fabsf(ekf->speed_rpm_filt - target_rpm);
            abs_delta_deg = fabsf(sl->delta_deg);

            if ((spd_diff <= FOC_SL_LOCK_SPD_TOL_RPM) &&
                (abs_delta_deg <= FOC_SL_LOCK_DELTA_MAX_DEG) &&
                ((ekf->speed_rpm_filt * fdir) > 150.0f))
            {
                sl->lock_ok_cnt++;
                if (sl->lock_ok_cnt >= FOC_SL_LOCK_CONFIRM_TICKS)
                {
                    /* EKF 已稳稳锁定！计算融合初始功角与等效有效力矩电流，进入 150 ms 平滑融合 */
                    float cos_d = cosf(sl->delta_rad);
                    if (cos_d < FOC_SL_BLEND_MIN_COS_SCALE)
                    {
                        cos_d = FOC_SL_BLEND_MIN_COS_SCALE;
                    }

                    sl->blend_delta0   = sl->delta_rad;
                    sl->blend_iq_start = fdir * FOC_SL_IF_IQ_A;
                    sl->blend_iq_end   = fdir * (FOC_SL_IF_IQ_A * cos_d);
                    sl->tick           = 0U;
                    sl->stage          = FOC_SL_STAGE_BLEND;
                }
            }
            else
            {
                sl->lock_ok_cnt = 0U;
            }

            sl->tick++;
            if ((sl->stage == FOC_SL_STAGE_LOCK_CHECK) && (sl->tick >= FOC_SL_LOCK_TIMEOUT_TICKS))
            {
                /* 超时未锁定（可能机械堵转或相线断路），报错安全急停 */
                sl->stage = FOC_SL_STAGE_ERROR;
            }

            *id_ref_out  = 0.0f;
            *iq_ref_out  = fdir * FOC_SL_IF_IQ_A;
            *theta_out   = sl->theta_if_rad;
            *run_ekf_out = 1U;
            break;
        }

        case FOC_SL_STAGE_BLEND:
        {
            /* Stage 4：150 ms 无冲击相角与电流平滑融合，彻底消除功角跳变引起的转矩猛窜 */
            float alpha = (float)sl->tick / (float)FOC_SL_BLEND_TICKS;
            float rem_delta;
            float ctrl_theta;
            float iq_cmd;

            if (alpha > 1.0f)
            {
                alpha = 1.0f;
            }

            rem_delta  = (1.0f - alpha) * sl->blend_delta0;
            ctrl_theta = FOC_SlWrap2Pi(ekf->theta_e_est + rem_delta);
            iq_cmd     = sl->blend_iq_start + (alpha * (sl->blend_iq_end - sl->blend_iq_start));

            sl->theta_if_rad = ctrl_theta;
            sl->theta_if_deg = ctrl_theta * FOC_SL_RAD_TO_DEG;
            sl->delta_rad    = rem_delta;
            sl->delta_deg    = rem_delta * FOC_SL_RAD_TO_DEG;

            *id_ref_out  = 0.0f;
            *iq_ref_out  = iq_cmd;
            *theta_out   = ctrl_theta;
            *run_ekf_out = 1U;

            sl->tick++;
            if (sl->tick >= FOC_SL_BLEND_TICKS)
            {
                /* 融合完毕：输出无缝交权建议初值（供速度环预装载防冲击） */
                sl->handoff_iq_a = sl->blend_iq_end;
                sl->handoff_rpm  = ekf->speed_rpm_filt;
                sl->stage        = FOC_SL_STAGE_DONE;
            }
            break;
        }

        case FOC_SL_STAGE_DONE:
            *theta_out   = ekf->theta_e_est;
            *iq_ref_out  = sl->handoff_iq_a;
            *run_ekf_out = 1U;
            break;

        default:
            break;
    }

    return sl->stage;
}
