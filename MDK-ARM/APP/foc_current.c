/**
  ******************************************************************************
  * @file    foc_current.c
  * @brief   双下桥相电流采样、1024 次静止零偏校准与 Clark/Park 电流解算实现
  ******************************************************************************
  */

#include "foc_current.h"

/**
  * @brief  初始化双下桥相电流采样模块
  */
void FOC_Current_Init(FOC_Current_t *cur, ADC_HandleTypeDef *hadc, float polarity)
{
    if ((cur == NULL) || (hadc == NULL))
    {
        return;
    }

    cur->hadc              = hadc;
    cur->polarity          = (polarity < 0.0f) ? FOC_CUR_POLARITY_INVERT : FOC_CUR_POLARITY_NORMAL;
    cur->dq_lpf_alpha      = FOC_CUR_DEFAULT_DQ_LPF;

    cur->offset_calibrated = 0U;
    cur->offset_a          = FOC_CUR_DEFAULT_OFFSET;
    cur->offset_c          = FOC_CUR_DEFAULT_OFFSET;

    cur->raw_a             = 0U;
    cur->raw_c             = 0U;
    cur->i_abc.a           = 0.0f;
    cur->i_abc.b           = 0.0f;
    cur->i_abc.c           = 0.0f;
    cur->i_ab.alpha        = 0.0f;
    cur->i_ab.beta         = 0.0f;
    cur->i_dq_raw.d        = 0.0f;
    cur->i_dq_raw.q        = 0.0f;
    cur->i_dq_filt.d       = 0.0f;
    cur->i_dq_filt.q       = 0.0f;

    /* 关键配置：将 ADC 注入中断设为“整序列转换完成 (JEOS)”触发，
     * 确保 4 个注入通道 (JDR1=IA, JDR2=IC, JDR3=VBUS, JDR4=POT) 全部采完后
     * 每个 PWM 周期只进 1 次 20 kHz 中断（避免 ADC_EOC_SINGLE_CONV 触发 4 次 80 kHz 中断）
     */
    hadc->Init.EOCSelection = ADC_EOC_SEQ_CONV;

    /* 若 ADC 尚未使能且此前未校准，可执行一次单端自校准 */
    if ((hadc->Instance->CR & ADC_CR_ADEN) == 0UL)
    {
        (void)HAL_ADCEx_Calibration_Start(hadc, ADC_SINGLE_ENDED);
    }
}

/**
  * @brief  功率桥关断状态下，严格采集 1024 次零电流样本计算 A/C 两相精确零偏
  */
HAL_StatusTypeDef FOC_Current_CalibrateOffsetBlocking(FOC_Current_t *cur)
{
    uint32_t sum_a = 0UL;
    uint32_t sum_c = 0UL;
    uint32_t i;

    if ((cur == NULL) || (cur->hadc == NULL))
    {
        return HAL_ERROR;
    }

    for (i = 0UL; i < FOC_CUR_OFFSET_SAMPLES; i++)
    {
        HAL_StatusTypeDef status;
        uint32_t tick_start;

        status = HAL_ADCEx_InjectedStart(cur->hadc);
        if (status != HAL_OK)
        {
            return status;
        }

        /* 等待整序列转换完成标志 JEOS */
        tick_start = HAL_GetTick();
        while (__HAL_ADC_GET_FLAG(cur->hadc, ADC_FLAG_JEOS) == RESET)
        {
            if ((HAL_GetTick() - tick_start) > FOC_CUR_POLL_TIMEOUT_MS)
            {
                return HAL_TIMEOUT;
            }
        }

        __HAL_ADC_CLEAR_FLAG(cur->hadc, (ADC_FLAG_JEOC | ADC_FLAG_JEOS));
        CLEAR_BIT(cur->hadc->State, HAL_ADC_STATE_INJ_BUSY);
        if ((cur->hadc->State & HAL_ADC_STATE_REG_BUSY) == 0UL)
        {
            SET_BIT(cur->hadc->State, HAL_ADC_STATE_READY);
        }

        /* 累加 Rank 1 (IA = JDR1) 与 Rank 2 (IC = JDR2) */
        sum_a += (HAL_ADCEx_InjectedGetValue(cur->hadc, ADC_INJECTED_RANK_1) & 0x0FFFUL);
        sum_c += (HAL_ADCEx_InjectedGetValue(cur->hadc, ADC_INJECTED_RANK_2) & 0x0FFFUL);
    }

    /* 精确浮点均值（除以 1024.0f，保留亚 LSB 精度） */
    cur->offset_a          = (float)sum_a * (1.0f / (float)FOC_CUR_OFFSET_SAMPLES);
    cur->offset_c          = (float)sum_c * (1.0f / (float)FOC_CUR_OFFSET_SAMPLES);
    cur->offset_calibrated = 1U;

    return HAL_OK;
}

/**
  * @brief  由 JDR1 / JDR2 原始值解算三相电流、Clark(AC) 与 Park(Id/Iq)（20 kHz 中断内调用）
  */
void FOC_Current_UpdateFromRaw(FOC_Current_t *cur,
                               uint16_t raw_a,
                               uint16_t raw_c,
                               const FOC_SinCos_t *elec_sc)
{
    float ia;
    float ic;
    float scale;

    if (cur == NULL)
    {
        return;
    }

    cur->raw_a = raw_a & 0x0FFFU;
    cur->raw_c = raw_c & 0x0FFFU;

    /* 1. 减去各自静态零偏，乘以极性与 A/LSB 换算系数，并用基尔霍夫定律重建 Ib */
    scale = cur->polarity * FOC_CUR_RAW_TO_AMP;
    ia    = ((float)cur->raw_a - cur->offset_a) * scale;
    ic    = ((float)cur->raw_c - cur->offset_c) * scale;

    cur->i_abc.a = ia;
    cur->i_abc.c = ic;
    cur->i_abc.b = -(ia + ic);

    /* 2. 双下桥等幅值 Clark 变换（直接由 Ia, Ic 算出 Ialpha, Ibeta） */
    FOC_Clark_AC(ia, ic, &cur->i_ab);

    /* 3. 复用 CORDIC 预计算好的 sin/cos 执行高速 Park 变换，并做一阶低通滤波 */
    if (elec_sc != NULL)
    {
        FOC_Park_Fast(&cur->i_ab, elec_sc, &cur->i_dq_raw);

        cur->i_dq_filt.d += cur->dq_lpf_alpha * (cur->i_dq_raw.d - cur->i_dq_filt.d);
        cur->i_dq_filt.q += cur->dq_lpf_alpha * (cur->i_dq_raw.q - cur->i_dq_filt.q);
    }
}

/**
  * @brief  手动设置电流采样极性系数 (+1.0f / -1.0f)
  */
void FOC_Current_SetPolarity(FOC_Current_t *cur, float polarity)
{
    if (cur == NULL)
    {
        return;
    }

    cur->polarity = (polarity < 0.0f) ? FOC_CUR_POLARITY_INVERT : FOC_CUR_POLARITY_NORMAL;
}
