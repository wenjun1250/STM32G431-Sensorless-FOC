/**
  ******************************************************************************
  * @file    foc_pwm.c
  * @brief   三相逆变桥功率级驱动实现（STM32G431 TIM1 CH1~CH3 + EG2104 SD1~SD3）
  ******************************************************************************
  */

#include "foc_pwm.h"

/**
  * @brief  内部辅助：拉低全部 4 路 EG2104 使能脚（瞬间高阻关断）
  */
__STATIC_INLINE void FOC_PwmDriversOff(void)
{
    HAL_GPIO_WritePin(FOC_SD1_GPIO_PORT, FOC_SD1_GPIO_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(FOC_SD2_GPIO_PORT, FOC_SD2_GPIO_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(FOC_SD3_GPIO_PORT, FOC_SD3_GPIO_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(FOC_SD4_GPIO_PORT, FOC_SD4_GPIO_PIN, GPIO_PIN_RESET);
}

/**
  * @brief  内部辅助：仅拉高 A/B/C 三相 EG2104 使能脚，D 相 SD4 强制保持低电平
  */
__STATIC_INLINE void FOC_PwmDriversOnABC(void)
{
    HAL_GPIO_WritePin(FOC_SD4_GPIO_PORT, FOC_SD4_GPIO_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(FOC_SD1_GPIO_PORT, FOC_SD1_GPIO_PIN, GPIO_PIN_SET);
    HAL_GPIO_WritePin(FOC_SD2_GPIO_PORT, FOC_SD2_GPIO_PIN, GPIO_PIN_SET);
    HAL_GPIO_WritePin(FOC_SD3_GPIO_PORT, FOC_SD3_GPIO_PIN, GPIO_PIN_SET);
}

/**
  * @brief  初始化三相功率级驱动，确保默认处于全关断安全态
  */
void FOC_PWM_Init(FOC_PWM_t *pwm, TIM_HandleTypeDef *htim)
{
    if ((pwm == NULL) || (htim == NULL))
    {
        return;
    }

    pwm->htim             = htim;
    pwm->arr              = (uint16_t)htim->Init.Period;
    pwm->half_arr         = (uint16_t)(pwm->arr >> 1U);
    pwm->channels_started = 0U;
    pwm->enabled          = 0U;

    /* 1. 立即拉低全部 EG2104 使能脚 */
    FOC_PwmDriversOff();

    /* 2. 预置 50% 中性零矢量比较值，防止后续上电瞬间产生冲击 */
    htim->Instance->CCR1 = pwm->half_arr;
    htim->Instance->CCR2 = pwm->half_arr;
    htim->Instance->CCR3 = pwm->half_arr;

    /* 3. 确保高级定时器主输出 MOE 处于关闭状态 */
    __HAL_TIM_MOE_DISABLE_UNCONDITIONALLY(htim);
}

/**
  * @brief  启动 TIM1 20 kHz 更新中断（时基启动，但功率桥仍保持关闭）
  */
HAL_StatusTypeDef FOC_PWM_StartLoopIT(FOC_PWM_t *pwm)
{
    if ((pwm == NULL) || (pwm->htim == NULL))
    {
        return HAL_ERROR;
    }

    __HAL_TIM_CLEAR_IT(pwm->htim, TIM_IT_UPDATE);
    return HAL_TIM_Base_Start_IT(pwm->htim);
}

/**
  * @brief  安全使能三相功率桥输出（CH1~CH3 + SD1~SD3）
  */
HAL_StatusTypeDef FOC_PWM_Enable(FOC_PWM_t *pwm)
{
    HAL_StatusTypeDef status = HAL_OK;

    if ((pwm == NULL) || (pwm->htim == NULL))
    {
        return HAL_ERROR;
    }

    if (pwm->enabled != 0U)
    {
        return HAL_OK;
    }

    /* 1. 先把三相比较寄存器置为 50% 中性零矢量（线电压 0V） */
    pwm->htim->Instance->CCR1 = pwm->half_arr;
    pwm->htim->Instance->CCR2 = pwm->half_arr;
    pwm->htim->Instance->CCR3 = pwm->half_arr;

    /* 2. 首次使能时启动 TIM1 CH1/CH2/CH3（不启动 CH4）；后续再次使能直接重开 MOE */
    if (pwm->channels_started == 0U)
    {
        status |= HAL_TIM_PWM_Start(pwm->htim, TIM_CHANNEL_1);
        status |= HAL_TIM_PWM_Start(pwm->htim, TIM_CHANNEL_2);
        status |= HAL_TIM_PWM_Start(pwm->htim, TIM_CHANNEL_3);
        if (status != HAL_OK)
        {
            FOC_PWM_Disable(pwm);
            return HAL_ERROR;
        }
        pwm->channels_started = 1U;
    }
    else
    {
        __HAL_TIM_MOE_ENABLE(pwm->htim);
    }

    /* 3. 开启 A/B/C 三相 EG2104 驱动使能（SD4 保持关闭） */
    FOC_PwmDriversOnABC();
    pwm->enabled = 1U;

    return HAL_OK;
}

/**
  * @brief  双重安全关断三相功率桥（EG2104 硬件高阻 + TIM1 MOE 强制关闭）
  */
void FOC_PWM_Disable(FOC_PWM_t *pwm)
{
    /* 第 1 优先级：第一时间拉低全部 EG2104 SD1~SD4 */
    FOC_PwmDriversOff();

    if (pwm == NULL)
    {
        return;
    }

    pwm->enabled = 0U;

    if (pwm->htim != NULL)
    {
        /* 第 2 层保护：立即清除 TIM1 主输出 MOE（PC0~PC2 强制归零） */
        __HAL_TIM_MOE_DISABLE_UNCONDITIONALLY(pwm->htim);

        /* 恢复中性比较值，防止下次开启带入旧占空比 */
        pwm->htim->Instance->CCR1 = pwm->half_arr;
        pwm->htim->Instance->CCR2 = pwm->half_arr;
        pwm->htim->Instance->CCR3 = pwm->half_arr;
    }
}
