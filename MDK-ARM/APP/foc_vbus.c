/**
  ******************************************************************************
  * @file    foc_vbus.c
  * @brief   母线电压 ADC 采样、一阶滤波与 SVPWM 安全电压供给实现（ADC2 注入组 JDR3）
  ******************************************************************************
  */

#include "foc_vbus.h"

/**
  * @brief  初始化母线电压采样对象，并对 STM32G4 ADC 执行单端自校准
  */
HAL_StatusTypeDef FOC_Vbus_Init(FOC_Vbus_t *vbus,
                                ADC_HandleTypeDef *hadc,
                                uint32_t injected_rank)
{
    HAL_StatusTypeDef status = HAL_OK;

    if ((vbus == NULL) || (hadc == NULL))
    {
        return HAL_ERROR;
    }

    vbus->hadc            = hadc;
    vbus->injected_rank   = injected_rank;
    vbus->lpf_alpha       = FOC_VBUS_DEFAULT_LPF_ALPHA;
    vbus->min_safe_v      = FOC_VBUS_MIN_SAFE_V;
    vbus->uvlo_v          = FOC_VBUS_DEFAULT_UVLO_V;
    vbus->ovlo_v          = FOC_VBUS_DEFAULT_OVLO_V;
    vbus->initialized     = 0U;

    vbus->raw_adc         = 0U;
    vbus->adc_pin_v       = 0.0f;
    vbus->vbus_raw_v      = 0.0f;
    vbus->vbus_filt_v     = 0.0f;
    vbus->vbus_safe_v     = FOC_VBUS_MIN_SAFE_V;
    vbus->inv_vbus_safe   = 1.0f / FOC_VBUS_MIN_SAFE_V;
    vbus->is_undervoltage = 1U;
    vbus->is_overvoltage  = 0U;

    /* STM32G4 ADC 上电后在未使能状态下执行一次单端自校准，可显著降低零点偏置误差 */
    if ((hadc->Instance->CR & ADC_CR_ADEN) == 0UL)
    {
        status = HAL_ADCEx_Calibration_Start(hadc, ADC_SINGLE_ENDED);
    }

    return status;
}

/**
  * @brief  由 12 位 ADC 原始值换算母线电压，并更新滤波值与 SVPWM 防除零安全量
  */
void FOC_Vbus_UpdateFromRaw(FOC_Vbus_t *vbus, uint16_t raw_adc)
{
    float safe_v;

    if (vbus == NULL)
    {
        return;
    }

    /* 1. 保存 12 位原始码值，并换算 PC5 引脚电压与瞬时母线电压 */
    vbus->raw_adc    = raw_adc & 0x0FFFU;
    vbus->adc_pin_v  = (float)vbus->raw_adc * FOC_VBUS_RAW_TO_PIN_V;
    vbus->vbus_raw_v = (float)vbus->raw_adc * FOC_VBUS_RAW_TO_BUS_V;

    /* 2. 一阶低通滤波（首次采样直接赋初值，避免从 0V 缓慢爬升） */
    if (vbus->initialized == 0U)
    {
        vbus->vbus_filt_v = vbus->vbus_raw_v;
        vbus->initialized = 1U;
    }
    else
    {
        vbus->vbus_filt_v += vbus->lpf_alpha * (vbus->vbus_raw_v - vbus->vbus_filt_v);
    }

    /* 3. 欠压 / 过压状态判断（基于滤波后母线电压，防误触发） */
    vbus->is_undervoltage = (vbus->vbus_filt_v < vbus->uvlo_v) ? 1U : 0U;
    vbus->is_overvoltage  = (vbus->vbus_filt_v > vbus->ovlo_v) ? 1U : 0U;

    /* 4. 防除零下限钳位（对应 SVPWM 工程要点：Udc < UDC_MIN 时钳位为 UDC_MIN） */
    safe_v = (vbus->vbus_filt_v < vbus->min_safe_v) ? vbus->min_safe_v : vbus->vbus_filt_v;
    vbus->vbus_safe_v   = safe_v;
    vbus->inv_vbus_safe = 1.0f / safe_v;
}

/**
  * @brief  软件触发 ADC 注入序列采样并等待全序列转换完成（JEOS）
  * @note   因为 CubeMX 中 EOCSelection = ADC_EOC_SINGLE_CONV，而注入组共 4 通道
  *         (Rank1=IA, Rank2=IC, Rank3=V_BUS, Rank4=POT)，直接等待 ADC_FLAG_JEOS
  *         可确保 4 个注入通道全部转换完成后再读取 JDR3，避免提前读到旧值。
  */
HAL_StatusTypeDef FOC_Vbus_SampleBlocking(FOC_Vbus_t *vbus)
{
    HAL_StatusTypeDef status;
    uint32_t tick_start;
    uint16_t raw_val;

    if ((vbus == NULL) || (vbus->hadc == NULL))
    {
        return HAL_ERROR;
    }

    /* 启动一次软件触发的注入组转换（内部会清 JEOC/JEOS 并置位 JADSTART） */
    status = HAL_ADCEx_InjectedStart(vbus->hadc);
    if (status != HAL_OK)
    {
        return status;
    }

    /* 等待整个注入序列转换结束标志 JEOS（4 通道 @ 42.5 MHz 仅约 1.5 us） */
    tick_start = HAL_GetTick();
    while (__HAL_ADC_GET_FLAG(vbus->hadc, ADC_FLAG_JEOS) == RESET)
    {
        if ((HAL_GetTick() - tick_start) > FOC_VBUS_POLL_TIMEOUT_MS)
        {
            return HAL_TIMEOUT;
        }
    }

    /* 清除 JEOC / JEOS 标志并同步 HAL 句柄状态 */
    __HAL_ADC_CLEAR_FLAG(vbus->hadc, (ADC_FLAG_JEOC | ADC_FLAG_JEOS));
    CLEAR_BIT(vbus->hadc->State, HAL_ADC_STATE_INJ_BUSY);
    if ((vbus->hadc->State & HAL_ADC_STATE_REG_BUSY) == 0UL)
    {
        SET_BIT(vbus->hadc->State, HAL_ADC_STATE_READY);
    }

    /* 读取对应注入通道结果寄存器（ADC_INJECTED_RANK_3 -> ADC2->JDR3） */
    raw_val = (uint16_t)HAL_ADCEx_InjectedGetValue(vbus->hadc, vbus->injected_rank);
    FOC_Vbus_UpdateFromRaw(vbus, raw_val);

    return HAL_OK;
}

/**
  * @brief  设置欠压 / 过压报警阈值
  */
void FOC_Vbus_SetLimits(FOC_Vbus_t *vbus, float uvlo_v, float ovlo_v)
{
    if (vbus == NULL)
    {
        return;
    }

    vbus->uvlo_v = uvlo_v;
    vbus->ovlo_v = ovlo_v;
}
