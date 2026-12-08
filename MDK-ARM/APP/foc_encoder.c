/**
  ******************************************************************************
  * @file    foc_encoder.c
  * @brief   增量式 AB 正交编码器数据获取与角度/转速解算实现（TIM3 硬件 4 倍频）
  ******************************************************************************
  */

#include "foc_encoder.h"

/**
  * @brief  将硬件原始计数按设定方向映射为 [0, 4095] 单圈机械计数
  */
__STATIC_INLINE int32_t FOC_EncApplyDir(uint16_t raw_cnt, FOC_EncDir_t dir)
{
    uint32_t cnt = (uint32_t)raw_cnt & FOC_ENC_CPR_MASK;

    if (dir == FOC_ENC_DIR_REVERSE)
    {
        /* (4096 - cnt) & 4095：保证 cnt=0 时仍为 0，cnt=1->4095，严格落在 [0, 4095] */
        cnt = (FOC_ENC_CPR - cnt) & FOC_ENC_CPR_MASK;
    }

    return (int32_t)cnt;
}

/**
  * @brief  初始化增量式编码器并启动硬件 TIM 编码器模式
  */
void FOC_Encoder_Init(FOC_Encoder_t *enc,
                      TIM_HandleTypeDef *htim,
                      uint8_t pole_pairs,
                      FOC_EncDir_t dir)
{
    if ((enc == NULL) || (htim == NULL))
    {
        return;
    }

    enc->htim            = htim;
    enc->pole_pairs      = (pole_pairs > 0U) ? pole_pairs : FOC_ENC_DEFAULT_POLE_PAIRS;
    enc->dir             = (dir == FOC_ENC_DIR_REVERSE) ? FOC_ENC_DIR_REVERSE : FOC_ENC_DIR_NORMAL;
    enc->zero_offset     = 0;

    enc->delta_cnt       = 0;
    enc->total_cnt       = 0;
    enc->speed_rad_s      = 0.0f;
    enc->speed_rpm        = 0.0f;
    enc->speed_lpf_alpha  = FOC_ENC_DEFAULT_SPEED_LPF;
    enc->speed_last_total = 0;
    enc->speed_win_idx    = 0U;
    for (uint8_t i = 0U; i < FOC_ENC_SPEED_WIN_LEN; i++)
    {
        enc->speed_win_buf[i] = 0;
    }

    /* 启动定时器正交编码器双通道（TIM3 CH1 + CH2） */
    HAL_TIM_Encoder_Start(enc->htim, TIM_CHANNEL_ALL);

    /* 读取初始计数值，同步 last_mech_cnt 避免首次更新产生跳变 */
    enc->raw_cnt        = (uint16_t)__HAL_TIM_GET_COUNTER(enc->htim);
    enc->mech_cnt       = FOC_EncApplyDir(enc->raw_cnt, enc->dir);
    enc->last_mech_cnt  = enc->mech_cnt;

    enc->mech_angle_rad  = (float)enc->mech_cnt * FOC_ENC_CNT_TO_RAD;
    enc->total_angle_rad = 0.0f;

    /* 计算初始电角度 */
    {
        uint32_t elec_cnt = ((uint32_t)((enc->mech_cnt - enc->zero_offset) * (int32_t)enc->pole_pairs)) & FOC_ENC_CPR_MASK;
        enc->elec_angle_rad = (float)elec_cnt * FOC_ENC_CNT_TO_RAD;
    }
}

/**
  * @brief  读取 TIMx->CNT 并实时更新单圈机械角、多圈累计位置与电角度
  */
void FOC_Encoder_Update(FOC_Encoder_t *enc)
{
    int32_t  mech_cnt;
    int32_t  delta;
    uint32_t elec_cnt;

    if ((enc == NULL) || (enc->htim == NULL))
    {
        return;
    }

    /* 1. 直接读取硬件计数器 TIMx->CNT（单周期指令，零通信开销） */
    enc->raw_cnt = (uint16_t)__HAL_TIM_GET_COUNTER(enc->htim);
    mech_cnt     = FOC_EncApplyDir(enc->raw_cnt, enc->dir);

    /* 2. 计算相邻两次采样之间的脉冲变化量，并处理 4095 <-> 0 跨零点回绕 */
    delta = mech_cnt - enc->last_mech_cnt;
    if (delta > FOC_ENC_HALF_CPR)
    {
        /* 反转跨零点：如 5 -> 4090，原始差值 +4085，修正后 -11 */
        delta -= (int32_t)FOC_ENC_CPR;
    }
    else if (delta < -FOC_ENC_HALF_CPR)
    {
        /* 正转跨零点：如 4090 -> 5，原始差值 -4085，修正后 +11 */
        delta += (int32_t)FOC_ENC_CPR;
    }

    enc->mech_cnt       = mech_cnt;
    enc->last_mech_cnt  = mech_cnt;
    enc->delta_cnt      = delta;
    enc->total_cnt     += (int64_t)delta;

    /* 3. 计算单圈机械角度 [0, 2*pi) 与多圈累计机械角度 */
    enc->mech_angle_rad  = (float)mech_cnt * FOC_ENC_CNT_TO_RAD;
    enc->total_angle_rad = (float)enc->total_cnt * FOC_ENC_CNT_TO_RAD;

    /* 4. 计算电角度 [0, 2*pi)：
     *    elec_cnt = ((mech_cnt - zero_offset) * pole_pairs) mod 4096
     *    由于 4096 = 2^12，补码转无符号后按位与 0x0FFF 即可一步得到严格 [0, 4095] 的正余数
     */
    elec_cnt = ((uint32_t)((mech_cnt - enc->zero_offset) * (int32_t)enc->pole_pairs)) & FOC_ENC_CPR_MASK;
    enc->elec_angle_rad = (float)elec_cnt * FOC_ENC_CNT_TO_RAD;
}

/**
  * @brief  滑动窗口 M 法测速 + 一阶低通滤波（1 kHz 下 5 ms 窗口，兼顾低速分辨率与低相位滞后）
  */
void FOC_Encoder_CalcSpeed(FOC_Encoder_t *enc, float dt_sec)
{
    int64_t oldest_total;
    int32_t d_cnt;
    float   raw_rad_s;

    if ((enc == NULL) || (dt_sec <= 0.0f))
    {
        return;
    }

    oldest_total = enc->speed_win_buf[enc->speed_win_idx];
    d_cnt        = (int32_t)(enc->total_cnt - oldest_total);

    enc->speed_win_buf[enc->speed_win_idx] = enc->total_cnt;
    enc->speed_win_idx++;
    if (enc->speed_win_idx >= FOC_ENC_SPEED_WIN_LEN)
    {
        enc->speed_win_idx = 0U;
    }
    enc->speed_last_total = enc->total_cnt;

    raw_rad_s = ((float)d_cnt * FOC_ENC_CNT_TO_RAD) / (dt_sec * (float)FOC_ENC_SPEED_WIN_LEN);

    /* 一阶低通滤波：y(k) = y(k-1) + alpha * (x(k) - y(k-1)) */
    enc->speed_rad_s += enc->speed_lpf_alpha * (raw_rad_s - enc->speed_rad_s);
    enc->speed_rpm    = enc->speed_rad_s * FOC_ENC_RAD_S_TO_RPM;
}

/**
  * @brief  将当前机械位置设为 0° 电角度零点
  */
void FOC_Encoder_SetZero(FOC_Encoder_t *enc)
{
    if (enc == NULL)
    {
        return;
    }

    FOC_Encoder_Update(enc);
    enc->zero_offset    = enc->mech_cnt;
    enc->elec_angle_rad = 0.0f;
}

/**
  * @brief  手动写入已知的电角度零位偏移
  */
void FOC_Encoder_SetZeroOffset(FOC_Encoder_t *enc, int32_t offset)
{
    if (enc == NULL)
    {
        return;
    }

    enc->zero_offset = (int32_t)((uint32_t)offset & FOC_ENC_CPR_MASK);
}

/**
  * @brief  运行时切换编码器极性方向，并立即重同步 last_mech_cnt 避免产生虚假增量跳变
  */
void FOC_Encoder_SetDir(FOC_Encoder_t *enc, FOC_EncDir_t dir)
{
    if ((enc == NULL) || (enc->htim == NULL))
    {
        return;
    }

    enc->dir           = (dir == FOC_ENC_DIR_REVERSE) ? FOC_ENC_DIR_REVERSE : FOC_ENC_DIR_NORMAL;
    enc->raw_cnt       = (uint16_t)__HAL_TIM_GET_COUNTER(enc->htim);
    enc->mech_cnt      = FOC_EncApplyDir(enc->raw_cnt, enc->dir);
    enc->last_mech_cnt = enc->mech_cnt;
    enc->delta_cnt     = 0;
}

/**
  * @brief  清零多圈累计计数
  */
void FOC_Encoder_ResetTotal(FOC_Encoder_t *enc)
{
    if (enc == NULL)
    {
        return;
    }

    enc->total_cnt        = 0;
    enc->speed_last_total = 0;
    enc->total_angle_rad  = 0.0f;
    enc->speed_win_idx    = 0U;
    for (uint8_t i = 0U; i < FOC_ENC_SPEED_WIN_LEN; i++)
    {
        enc->speed_win_buf[i] = 0;
    }
}
