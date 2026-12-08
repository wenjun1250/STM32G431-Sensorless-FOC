/**
  ******************************************************************************
  * @file    foc_vbus.h
  * @brief   母线电压 ADC 采样、一阶滤波与 SVPWM 安全电压供给模块（适配 ADC2 注入组）
  * @note    硬件对应（浩盛单路电机开发板 V2.0）：
  *            - DCBUS 经 R83 (100 kΩ / 1%) 与 R56 (4.7 kΩ / 1%) 分压
  *            - 经 D15 (1N5819WT) 钳位、U24A (COS722MR) 电压跟随、R88/C77 滤波后接入 PC5 (V_BUS)
  *            - CubeMX 配置：PC5 -> ADC2_IN11，注入组 Rank 3 (ADC2->JDR3)，12 位右对齐
  *            - 换算公式：
  *                Vadc = raw_adc * (3.3 / 4095)
  *                Udc  = Vadc * (R83 + R56) / R56 ≈ raw_adc * 0.01795184 (V)
  *            - 兼容两种工作模式：
  *                1) 调试期主循环：调用 FOC_Vbus_SampleBlocking() 触发单次注入采样
  *                2) 20 kHz FOC 中断期：直接在 ADC 注入完成回调中调用 FOC_Vbus_UpdateFromRaw(JDR3)
  ******************************************************************************
  */

#ifndef __FOC_VBUS_H
#define __FOC_VBUS_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

/* 硬件分压与 ADC 基准参数（浩盛单路电机开发板 V2.0：PC5 = ADC2_IN11 = JDR3） */
#define FOC_VBUS_ADC_VREF           (3.3f)          /* STM32G431 ADC 参考电压 (V) */
#define FOC_VBUS_ADC_MAX            (4095.0f)       /* 12 位 ADC 满量程计数值 */
#define FOC_VBUS_R_TOP_KOHM         (100.0f)        /* 上分压电阻 R83 = 100 kΩ (1%) */
#define FOC_VBUS_R_BOT_KOHM         (4.7f)          /* 下分压电阻 R56 = 4.7 kΩ (1%) */

/* 分压比放大系数：(R83 + R56) / R56 = 104.7 / 4.7 ≈ 22.276596 */
#define FOC_VBUS_DIV_GAIN           ((FOC_VBUS_R_TOP_KOHM + FOC_VBUS_R_BOT_KOHM) / FOC_VBUS_R_BOT_KOHM)

/* 单步 ADC 计数值对应的引脚电压与母线电压（编译期折叠为常量，运行时免除法） */
#define FOC_VBUS_RAW_TO_PIN_V       (FOC_VBUS_ADC_VREF / FOC_VBUS_ADC_MAX)
#define FOC_VBUS_RAW_TO_BUS_V       (FOC_VBUS_RAW_TO_PIN_V * FOC_VBUS_DIV_GAIN)

/* SVPWM 防除零安全下限与默认欠压/过压阈值（防除零下限 UDC_MIN = 5.0V） */
#define FOC_VBUS_MIN_SAFE_V         (5.0f)          /* 参与 SVPWM 计算的最小安全母线电压 (V) */
#define FOC_VBUS_DEFAULT_UVLO_V     (8.0f)          /* 默认欠压判断阈值 (V) */
#define FOC_VBUS_DEFAULT_OVLO_V     (30.0f)         /* 默认过压判断阈值 (V) */
#define FOC_VBUS_DEFAULT_LPF_ALPHA  (0.1f)          /* 一阶低通滤波系数 (0 < alpha <= 1) */

/* 阻塞采样等待超时时间 (ms) */
#define FOC_VBUS_POLL_TIMEOUT_MS    (10U)

/**
  * @brief  母线电压采样对象结构体
  */
typedef struct
{
    /* --- 硬件绑定与配置参数 --- */
    ADC_HandleTypeDef *hadc;            /* 绑定的 ADC 句柄（如 &hadc2） */
    uint32_t           injected_rank;   /* 注入组通道序号（如 ADC_INJECTED_RANK_3） */
    float              lpf_alpha;       /* 一阶低通滤波系数 (0 < alpha <= 1) */
    float              min_safe_v;      /* 防除零下限钳位电压 UDC_MIN (V) */
    float              uvlo_v;          /* 欠压报警阈值 (V) */
    float              ovlo_v;          /* 过压报警阈值 (V) */
    uint8_t            initialized;     /* 首次采样标志（首帧直赋初值，避免滤波从 0 缓慢爬升） */

    /* --- 实时采样与解算数据 --- */
    uint16_t           raw_adc;         /* 12 位 ADC 原始值 (0 ~ 4095) */
    float              adc_pin_v;       /* PC5 引脚电压 Vadc (V) */
    float              vbus_raw_v;      /* 未滤波瞬时母线电压 Udc_raw (V) */
    float              vbus_filt_v;     /* 一阶低通滤波后的母线电压 Udc (V) */
    float              vbus_safe_v;     /* 经下限钳位 (>= min_safe_v) 的安全母线电压，供 SVPWM */
    float              inv_vbus_safe;   /* 1.0f / vbus_safe_v，供 SVPWM 直接做乘法 */

    /* --- 电源状态标志 --- */
    uint8_t            is_undervoltage; /* 1: 欠压 (vbus_filt_v < uvlo_v) */
    uint8_t            is_overvoltage;  /* 1: 过压 (vbus_filt_v > ovlo_v) */
} FOC_Vbus_t;

/**
  * @brief  初始化母线电压采样模块，并执行一次 STM32G4 ADC 硬件自校准
  * @param  vbus           母线电压对象指针
  * @param  hadc           绑定的 ADC 句柄（如 &hadc2）
  * @param  injected_rank  母线电压所在的注入组 Rank（本板为 ADC_INJECTED_RANK_3）
  * @retval HAL_OK: 初始化与校准成功；HAL_ERROR: 参数无效或校准失败
  */
HAL_StatusTypeDef FOC_Vbus_Init(FOC_Vbus_t *vbus,
                                ADC_HandleTypeDef *hadc,
                                uint32_t injected_rank);

/**
  * @brief  根据 12 位 ADC 原始值更新母线电压、滤波值、安全倒数与欠/过压标志
  * @note   执行耗时极短，适合直接在 20 kHz ADC 注入完成中断中传入 ADC2->JDR3 调用
  * @param  vbus     母线电压对象指针
  * @param  raw_adc  12 位 ADC 原始采样值 (0 ~ 4095)
  */
void FOC_Vbus_UpdateFromRaw(FOC_Vbus_t *vbus, uint16_t raw_adc);

/**
  * @brief  软件触发一次 ADC 注入序列采样（阻塞等待 JEOS 完成）并更新母线电压
  * @note   适合上电自检或无中断时的主循环单独调试；开启 20 kHz ADC 中断后请改用 FOC_Vbus_UpdateFromRaw()
  * @param  vbus  母线电压对象指针
  * @retval HAL_OK / HAL_TIMEOUT / HAL_ERROR
  */
HAL_StatusTypeDef FOC_Vbus_SampleBlocking(FOC_Vbus_t *vbus);

/**
  * @brief  设置欠压 / 过压保护阈值
  */
void FOC_Vbus_SetLimits(FOC_Vbus_t *vbus, float uvlo_v, float ovlo_v);

/**
  * @brief  获取经防除零钳位后的安全母线电压 Udc_safe (V)，直接供 SVPWM 使用
  */
__STATIC_INLINE float FOC_Vbus_GetSafeVoltage(const FOC_Vbus_t *vbus)
{
    return (vbus != NULL) ? vbus->vbus_safe_v : FOC_VBUS_MIN_SAFE_V;
}

/**
  * @brief  获取安全母线电压倒数 (1.0f / Udc_safe)，供 SVPWM 直接相乘免除法
  */
__STATIC_INLINE float FOC_Vbus_GetInvSafeVoltage(const FOC_Vbus_t *vbus)
{
    return (vbus != NULL) ? vbus->inv_vbus_safe : (1.0f / FOC_VBUS_MIN_SAFE_V);
}

#ifdef __cplusplus
}
#endif

#endif /* __FOC_VBUS_H */
