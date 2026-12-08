/**
  ******************************************************************************
  * @file    foc_align.c
  * @brief   增量式编码器开机自动极性辨识与电角度零偏双向对齐校准实现（20 kHz 非阻塞）
  ******************************************************************************
  */

#include "foc_align.h"

/* 各阶段持续节拍数（基于 20 kHz = 50 us/tick） */
#define ALIGN_TICKS_RAMP_UP         (4000U)     /* 200 ms：Ud 从 0 缓升至目标值 */
#define ALIGN_TICKS_LOCK_HOLD       (8000U)     /* 400 ms：总计 200ms 缓升 + 200ms 吸稳 */
#define ALIGN_TICKS_SWEEP_1ELEC     (10000U)    /* 500 ms：拖动 1 个电周期 (2*pi) */
#define ALIGN_TICKS_SETTLE          (4000U)     /* 200 ms：到位停稳等待消除惯性晃动 */
#define ALIGN_TICKS_SWEEP_QUARTER   (3000U)     /* 150 ms：拖动 1/4 电周期 (pi/2) */

/**
  * @brief  内部辅助：安全钳位对齐电压
  */
static float FOC_AlignClampUd(float ud_v)
{
    if (ud_v < 0.1f)
    {
        return FOC_ALIGN_DEFAULT_UD_V;
    }
    if (ud_v > FOC_ALIGN_MAX_UD_V)
    {
        return FOC_ALIGN_MAX_UD_V;
    }
    return ud_v;
}

/**
  * @brief  内部辅助：在 [0, 4095] 圆周上对两个单圈计数值求中点（自动处理 4095 <-> 0 跨零回绕）
  */
static int32_t FOC_AlignCircularAverage(int32_t cnt_a, int32_t cnt_b)
{
    int32_t diff = cnt_b - cnt_a;

    if (diff > FOC_ENC_HALF_CPR)
    {
        diff -= (int32_t)FOC_ENC_CPR;
    }
    else if (diff < -FOC_ENC_HALF_CPR)
    {
        diff += (int32_t)FOC_ENC_CPR;
    }

    return (int32_t)((uint32_t)(cnt_a + (diff / 2)) & FOC_ENC_CPR_MASK);
}

/**
  * @brief  初始化自动校准模块
  */
void FOC_Align_Init(FOC_Align_t *align, float align_ud_v)
{
    if (align == NULL)
    {
        return;
    }

    align->state             = FOC_ALIGN_IDLE;
    align->error_code        = FOC_ALIGN_ERR_NONE;
    align->align_ud_v        = FOC_AlignClampUd(align_ud_v);
    align->tick_in_state     = 0U;

    align->out_ud_v          = 0.0f;
    align->out_uq_v          = 0.0f;
    align->out_theta_rad     = 0.0f;

    align->start_total_cnt   = 0;
    align->sweep_moved_cnt   = 0;
    align->detected_dir      = FOC_ENC_DIR_NORMAL;
    align->zero_from_pos     = 0;
    align->zero_from_neg     = 0;
    align->final_zero_offset = 0;
}

/**
  * @brief  启动自动极性辨识与双向零偏校准
  */
void FOC_Align_Start(FOC_Align_t *align, FOC_Encoder_t *enc)
{
    if ((align == NULL) || (enc == NULL))
    {
        return;
    }

    /* 校准前先统一从 NORMAL 基准方向出发，避免上次极性干扰本次判断 */
    FOC_Encoder_SetDir(enc, FOC_ENC_DIR_NORMAL);
    FOC_Encoder_ResetTotal(enc);

    align->state             = FOC_ALIGN_LOCK_START;
    align->error_code        = FOC_ALIGN_ERR_NONE;
    align->tick_in_state     = 0U;

    align->out_ud_v          = 0.0f;
    align->out_uq_v          = 0.0f;
    align->out_theta_rad     = 0.0f;
    align->start_total_cnt   = 0;
    align->sweep_moved_cnt   = 0;
    align->detected_dir      = FOC_ENC_DIR_NORMAL;
    align->zero_from_pos     = 0;
    align->zero_from_neg     = 0;
    align->final_zero_offset = 0;
}

/**
  * @brief  20 kHz 中断步进执行校准状态机
  */
FOC_AlignState_t FOC_Align_Step20kHz(FOC_Align_t *align,
                                     FOC_Encoder_t *enc,
                                     FOC_DQ_t *u_dq,
                                     float *theta)
{
    if ((align == NULL) || (enc == NULL) || (u_dq == NULL) || (theta == NULL))
    {
        return FOC_ALIGN_ERROR;
    }

    switch (align->state)
    {
        case FOC_ALIGN_LOCK_START:
        {
            /* 阶段 1：0° 缓升 Ud 吸稳起点（前 200ms 线性爬坡，后 200ms 保持） */
            align->out_uq_v      = 0.0f;
            align->out_theta_rad = 0.0f;

            if (align->tick_in_state < ALIGN_TICKS_RAMP_UP)
            {
                align->out_ud_v = align->align_ud_v *
                                  ((float)(align->tick_in_state + 1U) / (float)ALIGN_TICKS_RAMP_UP);
            }
            else
            {
                align->out_ud_v = align->align_ud_v;
            }

            align->tick_in_state++;
            if (align->tick_in_state >= ALIGN_TICKS_LOCK_HOLD)
            {
                align->start_total_cnt = enc->total_cnt;
                align->tick_in_state   = 0U;
                align->state           = FOC_ALIGN_SWEEP_FWD;
            }
            break;
        }

        case FOC_ALIGN_SWEEP_FWD:
        {
            /* 阶段 2：匀速正向拖动 1 个电周期 (0 -> +2*pi) */
            float progress;

            align->tick_in_state++;
            progress             = (float)align->tick_in_state / (float)ALIGN_TICKS_SWEEP_1ELEC;
            align->out_ud_v      = align->align_ud_v;
            align->out_uq_v      = 0.0f;
            align->out_theta_rad = FOC_TWO_PI * progress;

            if (align->tick_in_state >= ALIGN_TICKS_SWEEP_1ELEC)
            {
                align->out_theta_rad = 0.0f; /* 2*pi 等价于 0° */
                align->tick_in_state = 0U;
                align->state         = FOC_ALIGN_CHECK_DIR;
            }
            break;
        }

        case FOC_ALIGN_CHECK_DIR:
        {
            /* 阶段 3：到位停稳 200ms 后读取位移，自动判极性与健康自检 */
            align->out_ud_v      = align->align_ud_v;
            align->out_uq_v      = 0.0f;
            align->out_theta_rad = 0.0f;
            align->tick_in_state++;

            if (align->tick_in_state >= ALIGN_TICKS_SETTLE)
            {
                int32_t moved     = (int32_t)(enc->total_cnt - align->start_total_cnt);
                int32_t abs_moved = (moved >= 0) ? moved : -moved;
                int32_t min_valid = (int32_t)(((float)FOC_ENC_CPR / (float)enc->pole_pairs) *
                                              FOC_ALIGN_MIN_MOVE_RATIO);

                align->sweep_moved_cnt = moved;

                /* 若位移远小于理论 1 电周期脉冲数（7 极对理论约 585 步），判定编码器异常或堵转 */
                if (abs_moved < min_valid)
                {
                    align->out_ud_v   = 0.0f;
                    align->out_uq_v   = 0.0f;
                    align->error_code = FOC_ALIGN_ERR_NO_MOVEMENT;
                    align->state      = FOC_ALIGN_ERROR;
                }
                else
                {
                    /* theta 递增时：编码器递增 -> NORMAL (+1)；编码器递减 -> REVERSE (-1) */
                    align->detected_dir = (moved > 0) ? FOC_ENC_DIR_NORMAL : FOC_ENC_DIR_REVERSE;
                    FOC_Encoder_SetDir(enc, align->detected_dir);

                    align->tick_in_state = 0U;
                    align->state         = FOC_ALIGN_SWEEP_REV;
                }
            }
            break;
        }

        case FOC_ALIGN_SWEEP_REV:
        {
            /* 阶段 4：匀速反转回原起点齿 (+2*pi -> 0) */
            float progress;

            align->tick_in_state++;
            progress             = (float)align->tick_in_state / (float)ALIGN_TICKS_SWEEP_1ELEC;
            align->out_ud_v      = align->align_ud_v;
            align->out_uq_v      = 0.0f;
            align->out_theta_rad = FOC_TWO_PI * (1.0f - progress);

            if (align->tick_in_state >= ALIGN_TICKS_SWEEP_1ELEC)
            {
                align->out_theta_rad = 0.0f;
                align->tick_in_state = 0U;
                align->state         = FOC_ALIGN_SETTLE_POS;
            }
            break;
        }

        case FOC_ALIGN_SETTLE_POS:
        {
            /* 阶段 5：停稳 200ms，记录“从正方向逼近 0°”的机械计数值 zero_a */
            align->out_ud_v      = align->align_ud_v;
            align->out_uq_v      = 0.0f;
            align->out_theta_rad = 0.0f;
            align->tick_in_state++;

            if (align->tick_in_state >= ALIGN_TICKS_SETTLE)
            {
                align->zero_from_pos = enc->mech_cnt;
                align->tick_in_state = 0U;
                align->state         = FOC_ALIGN_SWEEP_NEG_OUT;
            }
            break;
        }

        case FOC_ALIGN_SWEEP_NEG_OUT:
        {
            /* 阶段 6：继续往负方向轻退 90° (0 -> -pi/2) */
            float progress;

            align->tick_in_state++;
            progress             = (float)align->tick_in_state / (float)ALIGN_TICKS_SWEEP_QUARTER;
            align->out_ud_v      = align->align_ud_v;
            align->out_uq_v      = 0.0f;
            align->out_theta_rad = -(FOC_PI * 0.5f) * progress;

            if (align->tick_in_state >= ALIGN_TICKS_SWEEP_QUARTER)
            {
                align->tick_in_state = 0U;
                align->state         = FOC_ALIGN_SWEEP_NEG_BACK;
            }
            break;
        }

        case FOC_ALIGN_SWEEP_NEG_BACK:
        {
            /* 阶段 7：从负方向匀速回到同一 0° 磁极齿 (-pi/2 -> 0) */
            float progress;

            align->tick_in_state++;
            progress             = (float)align->tick_in_state / (float)ALIGN_TICKS_SWEEP_QUARTER;
            align->out_ud_v      = align->align_ud_v;
            align->out_uq_v      = 0.0f;
            align->out_theta_rad = -(FOC_PI * 0.5f) * (1.0f - progress);

            if (align->tick_in_state >= ALIGN_TICKS_SWEEP_QUARTER)
            {
                align->out_theta_rad = 0.0f;
                align->tick_in_state = 0U;
                align->state         = FOC_ALIGN_SETTLE_NEG;
            }
            break;
        }

        case FOC_ALIGN_SETTLE_NEG:
        {
            /* 阶段 8：停稳 200ms，记录“从负方向逼近 0°”的 zero_b，圆周平均写入零偏 */
            align->out_ud_v      = align->align_ud_v;
            align->out_uq_v      = 0.0f;
            align->out_theta_rad = 0.0f;
            align->tick_in_state++;

            if (align->tick_in_state >= ALIGN_TICKS_SETTLE)
            {
                align->zero_from_neg     = enc->mech_cnt;
                align->final_zero_offset = FOC_AlignCircularAverage(align->zero_from_pos,
                                                                    align->zero_from_neg);

                /* 写入最终零偏，立即更新电角度并清零多圈累计计数 */
                FOC_Encoder_SetZeroOffset(enc, align->final_zero_offset);
                FOC_Encoder_ResetTotal(enc);
                FOC_Encoder_Update(enc);

                align->out_ud_v      = 0.0f;
                align->out_uq_v      = 0.0f;
                align->out_theta_rad = 0.0f;
                align->tick_in_state = 0U;
                align->state         = FOC_ALIGN_DONE;
            }
            break;
        }

        case FOC_ALIGN_IDLE:
        case FOC_ALIGN_DONE:
        case FOC_ALIGN_ERROR:
        default:
            align->out_ud_v      = 0.0f;
            align->out_uq_v      = 0.0f;
            align->out_theta_rad = 0.0f;
            break;
    }

    u_dq->d = align->out_ud_v;
    u_dq->q = align->out_uq_v;
    *theta  = align->out_theta_rad;

    return align->state;
}
