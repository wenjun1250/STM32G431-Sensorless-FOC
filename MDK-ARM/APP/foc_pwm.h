/**
  ******************************************************************************
  * @file    foc_pwm.h
  * @brief   三相逆变桥功率级驱动模块（适配 STM32G431 TIM1 + 3×EG2104 半桥驱动）
  * @note    硬件对应（浩盛单路电机开发板 V2.0）：
  *            - PC0 (TIM1_CH1) -> U14 (EG2104) IN (A 相),  PB0 -> SD1 (高有效使能)
  *            - PC1 (TIM1_CH2) -> U15 (EG2104) IN (B 相),  PA1 -> SD2 (高有效使能)
  *            - PC2 (TIM1_CH3) -> U16 (EG2104) IN (C 相),  PA2 -> SD3 (高有效使能)
  *            - PC3 (TIM1_CH4) -> U17 (EG2104) IN (D 相),  PA0 -> SD4 (本模块强制保持低电平关断)
  *          安全机制：
  *            - 上电默认全关断（SD1~SD4 = LOW，MOE 关闭，CCR1~3 = ARR/2）
  *            - 使能时先写入 50% 中性零矢量再开 PWM 与 SD1~SD3，避免上电电流冲击
  *            - 急停/关断函数 FOC_PWM_Disable() 可在中断与主循环安全调用，双重切断 SD1~SD3 与 TIM1 MOE
  ******************************************************************************
  */

#ifndef __FOC_PWM_H
#define __FOC_PWM_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include "foc_svpwm.h"

/* TIM1 控制周期常量（170 MHz / (2 * 4250) = 20 kHz, RCR = 1 -> 20 kHz 更新中断） */
#define FOC_PWM_FREQ_HZ             (20000.0f)
#define FOC_PWM_DT_SEC              (1.0f / FOC_PWM_FREQ_HZ)    /* 0.00005f s (50 us) */

/* EG2104 硬件使能引脚定义（高电平使能，低电平关断高阻态） */
#define FOC_SD1_GPIO_PORT           GPIOB
#define FOC_SD1_GPIO_PIN            GPIO_PIN_0      /* A 相 U14 SD1 */

#define FOC_SD2_GPIO_PORT           GPIOA
#define FOC_SD2_GPIO_PIN            GPIO_PIN_1      /* B 相 U15 SD2 */

#define FOC_SD3_GPIO_PORT           GPIOA
#define FOC_SD3_GPIO_PIN            GPIO_PIN_2      /* C 相 U16 SD3 */

#define FOC_SD4_GPIO_PORT           GPIOA
#define FOC_SD4_GPIO_PIN            GPIO_PIN_0      /* D 相 U17 SD4（三相无刷不使用，始终保持低电平） */

/**
  * @brief  三相功率级驱动对象结构体
  */
typedef struct
{
    TIM_HandleTypeDef *htim;             /* 绑定的高级定时器句柄（&htim1） */
    uint16_t           arr;              /* 定时器 ARR 值（默认 4250） */
    uint16_t           half_arr;         /* 50% 中性比较值 ARR / 2（默认 2125） */
    volatile uint8_t   channels_started; /* 1: 已执行过 HAL_TIM_PWM_Start(CH1~CH3) */
    volatile uint8_t   enabled;          /* 1: 功率桥已使能输出；0: 功率桥已关断 */
} FOC_PWM_t;

/**
  * @brief  初始化功率级驱动（强制关闭 SD1~SD4，预置 50% 中性 CCR）
  * @param  pwm   功率级驱动对象指针
  * @param  htim  高级定时器句柄（如 &htim1）
  */
void FOC_PWM_Init(FOC_PWM_t *pwm, TIM_HandleTypeDef *htim);

/**
  * @brief  启动 TIM1 20 kHz 更新中断（仅开启时基与中断，不使能功率桥输出）
  * @param  pwm   功率级驱动对象指针
  * @retval HAL_OK / HAL_ERROR
  */
HAL_StatusTypeDef FOC_PWM_StartLoopIT(FOC_PWM_t *pwm);

/**
  * @brief  安全使能三相功率桥输出（50% 中性预置 -> 开启 CH1~CH3 与 MOE -> 置高 SD1~SD3）
  * @note   D 相 SD4 始终保持低电平关闭
  * @param  pwm   功率级驱动对象指针
  * @retval HAL_OK / HAL_ERROR
  */
HAL_StatusTypeDef FOC_PWM_Enable(FOC_PWM_t *pwm);

/**
  * @brief  立即安全关断三相功率桥（双重关断：拉低 SD1~SD4 + 立即清除 TIM1 MOE）
  * @note   可在主循环或 20 kHz 中断中直接调用；不会停止 TIM1 20 kHz 中断时基
  * @param  pwm   功率级驱动对象指针
  */
void FOC_PWM_Disable(FOC_PWM_t *pwm);

/**
  * @brief  将 SVPWM 计算出的三相比较值写入硬件定时器（仅在 enabled == 1 时生效）
  */
__STATIC_INLINE void FOC_PWM_SetCompare(const FOC_PWM_t *pwm, const FOC_SVPWM_t *svpwm)
{
    if ((pwm == NULL) || (svpwm == NULL) || (pwm->htim == NULL))
    {
        return;
    }

    if (pwm->enabled != 0U)
    {
        pwm->htim->Instance->CCR1 = svpwm->ccr1;
        pwm->htim->Instance->CCR2 = svpwm->ccr2;
        pwm->htim->Instance->CCR3 = svpwm->ccr3;
    }
}

/**
  * @brief  查询功率桥当前是否已使能
  */
__STATIC_INLINE uint8_t FOC_PWM_IsEnabled(const FOC_PWM_t *pwm)
{
    return (pwm != NULL) ? pwm->enabled : 0U;
}

#ifdef __cplusplus
}
#endif

#endif /* __FOC_PWM_H */
