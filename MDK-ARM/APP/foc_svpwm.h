/**
  ******************************************************************************
  * @file    foc_svpwm.h
  * @brief   七段式空间矢量脉宽调制 (7-Segment SVPWM) 模块（适配 STM32G431 TIM1）
  * @note    硬件与定时器匹配（浩盛单路电机开发板 V2.0）：
  *            - TIM1 计数模式：中央对齐模式 1 (Center-Aligned Mode 1)
  *            - TIM1 峰值 ARR = 4250（170 MHz -> 20 kHz PWM），完整周期 Ts = 2 * ARR = 8500
  *            - TIM1 输出模式：PWM Mode 2，高极性（CNT >= CCR 为高电平，等效占空比 = 1 - CCR/ARR）
  *            - 输出通道：PC0 (TIM1_CH1 = A相)、PC1 (TIM1_CH2 = B相)、PC2 (TIM1_CH3 = C相)
  *
  *          6 步工程计算流程：
  *            1) 比较法扇区判断：A, B, C -> 编码值 N = A + 2B + 4C (3/1/5/4/6/2 -> I~VI)
  *            2) 母线电压防除零钳位并计算时间量纲中间量 P, Q
  *            3) 查表算相邻有效矢量作用时间 Tx(单1先)、Ty(双1后)，并做过调制限幅
  *            4) 七段式时间分配：T0 = Ts - Tx - Ty, Ta = T0/4, Tb = Ta + Tx/2, Tc = Tb + Ty/2
  *            5) 按扇区映射三相比较值 Tcmp1(A), Tcmp2(B), Tcmp3(C) -> CCR1~CCR3
  *            6) 写入 TIM1->CCR1~CCR3 输出三相中心对齐七段式 PWM
  ******************************************************************************
  */

#ifndef __FOC_SVPWM_H
#define __FOC_SVPWM_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include "foc_clark.h"
#include "foc_vbus.h"

/* 单精度浮点常量（Cortex-M4F 硬件 FPU） */
#define FOC_SVPWM_SQRT3             (1.73205080756887729353f)   /* sqrt(3) */
#define FOC_SVPWM_DEFAULT_ARR       (4250U)                     /* 默认 TIM1 ARR (20 kHz @ 170 MHz) */
#define FOC_SVPWM_DEFAULT_MAX_MOD   (0.94f)                     /* 默认最大调制比（留 6% = 3us 波谷 000 窗口供双下桥电流采样与 EG2104 自举充电） */

/**
  * @brief  七段式 SVPWM 对象结构体（保存配置、计算中间量与最终 CCR 输出）
  */
typedef struct
{
    /* --- 配置参数 --- */
    uint16_t pwm_arr;       /* 定时器自动重装载值 ARR（本板默认 4250） */
    float    ts;            /* 一个完整三角波周期计数值 Ts = 2 * ARR（本板默认 8500.0f） */
    float    inv_arr;       /* 1.0f / ARR，用于快速换算等效占空比 */
    float    max_mod;       /* 最大调制比上限 (0 < max_mod <= 1.0f) */
    float    ts_limit;      /* 有效矢量总时间上限 Ts * max_mod，用于过调制等比例限幅 */
    float    udc_min;       /* 母线电压防除零下限钳位 UDC_MIN (V) */

    /* --- 中间计算结果（便于 VOFA+ / 仿真调试观察） --- */
    uint8_t  sector_code;   /* 比较法编码值 N = A + 2B + 4C ∈ {3,1,5,4,6,2}（零矢量时为 0） */
    uint8_t  sector;        /* 人类可读扇区号 1 ~ 6（零矢量时为 0） */
    float    p;             /* 中间量 P = (3 * Ts / (2 * Udc)) * Ualpha */
    float    q;             /* 中间量 Q = (sqrt(3) * Ts / (2 * Udc)) * Ubeta */
    float    tx;            /* 单1矢量（先作用）时间（限幅后） */
    float    ty;            /* 双1矢量（后作用）时间（限幅后） */
    float    t0;            /* 零矢量总时间 T0 = Ts - Tx - Ty >= 0 */
    float    ta;            /* 升序切换时刻 Ta = T0 / 4 */
    float    tb;            /* 升序切换时刻 Tb = Ta + Tx / 2 */
    float    tc;            /* 升序切换时刻 Tc = Tb + Ty / 2 */

    /* --- 最终 PWM 比较值与等效占空比 --- */
    uint16_t ccr1;          /* A 相比较值 Tcmp1 -> TIM1->CCR1 (0 ~ ARR) */
    uint16_t ccr2;          /* B 相比较值 Tcmp2 -> TIM1->CCR2 (0 ~ ARR) */
    uint16_t ccr3;          /* C 相比较值 Tcmp3 -> TIM1->CCR3 (0 ~ ARR) */
    float    duty_a;        /* A 相高电平等效占空比 1 - CCR1/ARR (0.0 ~ 1.0) */
    float    duty_b;        /* B 相高电平等效占空比 1 - CCR2/ARR (0.0 ~ 1.0) */
    float    duty_c;        /* C 相高电平等效占空比 1 - CCR3/ARR (0.0 ~ 1.0) */
} FOC_SVPWM_t;

/**
  * @brief  初始化七段式 SVPWM 模块
  * @param  svpwm    SVPWM 对象指针
  * @param  pwm_arr  定时器 ARR 值（如 htim1.Init.Period = 4250）
  * @param  max_mod  最大调制比上限（范围 (0, 1.0f]，推荐 FOC_SVPWM_DEFAULT_MAX_MOD = 0.96f）
  */
void FOC_SVPWM_Init(FOC_SVPWM_t *svpwm, uint16_t pwm_arr, float max_mod);

/**
  * @brief  根据 (Ualpha, Ubeta) 与母线电压 Udc 计算七段式 SVPWM 比较值 CCR1~CCR3
  * @param  svpwm  SVPWM 对象指针
  * @param  u_ab   逆 Park 变换输出的静止坐标系目标电压 (Ualpha, Ubeta) (V)
  * @param  udc    当前母线电压 Udc (V)（内部自带 UDC_MIN 防除零保护）
  */
void FOC_SVPWM_Calc(FOC_SVPWM_t *svpwm, const FOC_AlphaBeta_t *u_ab, float udc);

/**
  * @brief  直接复用 FOC_Vbus_t 预计算的安全倒数 (1/Udc_safe) 计算 SVPWM（高频中断免除法版本）
  * @param  svpwm  SVPWM 对象指针
  * @param  u_ab   逆 Park 变换输出的静止坐标系目标电压 (Ualpha, Ubeta) (V)
  * @param  vbus   母线电压模块对象指针（已含滤波与防除零倒数）
  */
void FOC_SVPWM_CalcFromVbus(FOC_SVPWM_t *svpwm,
                            const FOC_AlphaBeta_t *u_ab,
                            const FOC_Vbus_t *vbus);

/**
  * @brief  将计算好的 CCR1~CCR3 写入高级定时器（仅操作 CH1~CH3，不触碰 CH4）
  * @param  svpwm  SVPWM 对象指针
  * @param  htim   定时器句柄（如 &htim1）
  */
__STATIC_INLINE void FOC_SVPWM_ApplyToTIM(const FOC_SVPWM_t *svpwm, TIM_HandleTypeDef *htim)
{
    if ((svpwm == NULL) || (htim == NULL))
    {
        return;
    }

    htim->Instance->CCR1 = svpwm->ccr1;
    htim->Instance->CCR2 = svpwm->ccr2;
    htim->Instance->CCR3 = svpwm->ccr3;
}

/**
  * @brief  向三相写入 50% 中性零矢量比较值（CCR1=CCR2=CCR3=ARR/2，三相线电压为 0V）
  */
__STATIC_INLINE void FOC_SVPWM_ApplyNeutralToTIM(const FOC_SVPWM_t *svpwm, TIM_HandleTypeDef *htim)
{
    uint16_t half_arr;

    if ((svpwm == NULL) || (htim == NULL))
    {
        return;
    }

    half_arr = (uint16_t)(svpwm->pwm_arr >> 1U);
    htim->Instance->CCR1 = half_arr;
    htim->Instance->CCR2 = half_arr;
    htim->Instance->CCR3 = half_arr;
}

#ifdef __cplusplus
}
#endif

#endif /* __FOC_SVPWM_H */
