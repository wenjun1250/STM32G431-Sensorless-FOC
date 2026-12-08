/**
  ******************************************************************************
  * @file    foc_current.h
  * @brief   双下桥相电流采样、1024 次静止零偏校准与 Clark/Park 电流解算模块（适配 ADC2 注入组）
  * @note    硬件对应（浩盛单路电机开发板 V2.0）：
  *            - A 相下桥采样电阻 R28 = 5 mΩ -> U25A (COS722MR 反相差分放大 10 倍 + 1.65V 偏置) -> PA6 (ADC2_IN3  = JDR1)
  *            - C 相下桥采样电阻 R29 = 5 mΩ -> U25B (COS722MR 反相差分放大 10 倍 + 1.65V 偏置) -> PA4 (ADC2_IN17 = JDR2)
  *            - B 相无采样电阻，由基尔霍夫定律重建：Ib = -(Ia + Ic)
  *            - 换算公式（以流入电机绕组中性点为正方向）：
  *                Vout = 1.65 + I * 0.005 * 10
  *                I    = polarity * (raw_adc - offset) * (3.3 / (4095 * 0.005 * 10))
  *                单步分辨率 ≈ 16.117 mA/LSB，满量程 ±33 A
  *          采样时机：
  *            - TIM1 为中央对齐 PWM Mode 2，三角波波谷 (CNT = 0) 为 000 零矢量（三下桥全通）
  *            - 在 TIM1 波谷更新中断触发 ADC2 注入序列，4 通道全部完成 (JEOS) 后进入
  *              HAL_ADCEx_InjectedConvCpltCallback 读取 JDR1/JDR2/JDR3
  ******************************************************************************
  */

#ifndef __FOC_CURRENT_H
#define __FOC_CURRENT_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include "foc_clark.h"
#include "foc_park.h"

/* 硬件下桥采样参数（R28 = R29 = 5 mΩ，运放增益 = 10k / 1k = 10） */
#define FOC_CUR_ADC_VREF            (3.3f)      /* ADC 参考电压 (V) */
#define FOC_CUR_ADC_MAX             (4095.0f)   /* 12 位 ADC 满量程计数值 */
#define FOC_CUR_SHUNT_OHM           (0.005f)    /* 下桥采样电阻 5 mΩ */
#define FOC_CUR_AMP_GAIN            (10.0f)     /* 运放差分放大倍数 10 倍 */

/* 单步 ADC 码值对应相电流 (A/LSB)：3.3 / (4095 * 0.05) ≈ 0.01611722 A/LSB */
#define FOC_CUR_RAW_TO_AMP          (FOC_CUR_ADC_VREF / (FOC_CUR_ADC_MAX * FOC_CUR_SHUNT_OHM * FOC_CUR_AMP_GAIN))

/* 电流极性手动配置（通过 VOFA+ 观察波形与 Uq/duty_a 对比后手动决定是否取反） */
#define FOC_CUR_POLARITY_NORMAL     (1.0f)      /* 不取反：I = +(raw - offset) * K */
#define FOC_CUR_POLARITY_INVERT     (-1.0f)     /* 取反  ：I = -(raw - offset) * K */
#define FOC_CUR_DEFAULT_POLARITY    FOC_CUR_POLARITY_NORMAL

/* 上电静止零偏校准采样次数（严格 1024 次求平均，耗时约 3 ms） */
#define FOC_CUR_OFFSET_SAMPLES      (1024U)
#define FOC_CUR_DEFAULT_OFFSET      (2048.0f)   /* 理论 1.65V 对应中点码值 */

/* Id / Iq 一阶低通滤波默认系数（20 kHz 下 0.1f 截止频率约 350 Hz） */
#define FOC_CUR_DEFAULT_DQ_LPF      (0.1f)

/* 阻塞零偏校准单次等待超时时间 (ms) */
#define FOC_CUR_POLL_TIMEOUT_MS     (10U)

/**
  * @brief  双下桥相电流采样与解算对象结构体
  */
typedef struct
{
    /* --- 硬件绑定与配置参数 --- */
    ADC_HandleTypeDef *hadc;            /* 绑定的 ADC 句柄（&hadc2） */
    float              polarity;        /* 电流极性系数 (+1.0f 或 -1.0f，手动可改) */
    float              dq_lpf_alpha;    /* Id / Iq 一阶低通滤波系数 (0 < alpha <= 1) */

    /* --- 静态零偏校准结果 --- */
    uint8_t            offset_calibrated; /* 1: 已完成 1024 次静态零偏校准 */
    float              offset_a;        /* A 相零电流 ADC 均值（约 2048） */
    float              offset_c;        /* C 相零电流 ADC 均值（约 2048） */

    /* --- 实时原始码值与三相 / 两相 / dq 电流 --- */
    uint16_t           raw_a;           /* A 相原始 ADC 值 (ADC2->JDR1) */
    uint16_t           raw_c;           /* C 相原始 ADC 值 (ADC2->JDR2) */
    FOC_ABC_t          i_abc;           /* 三相电流 Ia, Ib, Ic (A)，其中 Ib = -(Ia + Ic) */
    FOC_AlphaBeta_t    i_ab;            /* Clark 变换后的 Ialpha, Ibeta (A) */
    FOC_DQ_t           i_dq_raw;        /* Park 变换后的瞬时 Id, Iq (A) */
    FOC_DQ_t           i_dq_filt;       /* 一阶低通滤波后的 Id, Iq (A) */
} FOC_Current_t;

/**
  * @brief  初始化相电流采样模块，并将 ADC2 注入中断模式设为整序列完成触发 (JEOS)
  * @param  cur       相电流对象指针
  * @param  hadc      绑定的 ADC 句柄（如 &hadc2）
  * @param  polarity  手动极性系数（FOC_CUR_POLARITY_NORMAL 或 FOC_CUR_POLARITY_INVERT）
  */
void FOC_Current_Init(FOC_Current_t *cur, ADC_HandleTypeDef *hadc, float polarity);

/**
  * @brief  上电功率桥关断状态下，阻塞采集 1024 次零电流样本计算 A/C 两相精确零偏
  * @note   必须在使能三相功率桥 (FOC_PWM_Enable) 和开启 TIM1 中断之前调用！
  * @param  cur  相电流对象指针
  * @retval HAL_OK / HAL_TIMEOUT / HAL_ERROR
  */
HAL_StatusTypeDef FOC_Current_CalibrateOffsetBlocking(FOC_Current_t *cur);

/**
  * @brief  由 JDR1 / JDR2 原始码值解算三相电流、Clark 变换及 Park 变换（20 kHz 中断调用）
  * @param  cur      相电流对象指针
  * @param  raw_a    A 相 12 位原始码值 (ADC2->JDR1)
  * @param  raw_c    C 相 12 位原始码值 (ADC2->JDR2)
  * @param  elec_sc  当前电角度的 sin/cos（由 CORDIC 预计算；若传 NULL 则跳过 Park 变换）
  */
void FOC_Current_UpdateFromRaw(FOC_Current_t *cur,
                               uint16_t raw_a,
                               uint16_t raw_c,
                               const FOC_SinCos_t *elec_sc);

/**
  * @brief  使用已选定反馈源（编码器或 EKF）的 sin/cos 完成 Park 变换与 Id/Iq 滤波
  */
__STATIC_INLINE void FOC_Current_UpdatePark(FOC_Current_t *cur, const FOC_SinCos_t *elec_sc)
{
    if ((cur == NULL) || (elec_sc == NULL))
    {
        return;
    }

    FOC_Park_Fast(&cur->i_ab, elec_sc, &cur->i_dq_raw);
    cur->i_dq_filt.d += cur->dq_lpf_alpha * (cur->i_dq_raw.d - cur->i_dq_filt.d);
    cur->i_dq_filt.q += cur->dq_lpf_alpha * (cur->i_dq_raw.q - cur->i_dq_filt.q);
}

/**
  * @brief  手动设置电流采样极性（+1.0f 或 -1.0f）
  */
void FOC_Current_SetPolarity(FOC_Current_t *cur, float polarity);

#ifdef __cplusplus
}
#endif

#endif /* __FOC_CURRENT_H */
