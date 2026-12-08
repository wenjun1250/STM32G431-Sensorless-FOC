/**
  ******************************************************************************
  * @file    foc_cordic.h
  * @brief   STM32G431 硬件 CORDIC 三角函数加速模块（sin / cos）
  ******************************************************************************
  */

#ifndef __FOC_CORDIC_H
#define __FOC_CORDIC_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include "stm32g4xx_ll_cordic.h"

/* 常用数学常量（单精度浮点后缀 f，确保走 Cortex-M4F 硬件单精度 FPU） */
#define FOC_PI              (3.14159265358979323846f)
#define FOC_TWO_PI          (6.28318530717958647692f)
#define FOC_INV_PI          (0.31830988618379067154f)   /* 1 / pi，用乘法代替浮点除法加速 */
#define FOC_INV_TWO_PI      (0.15915494309189533577f)   /* 1 / (2*pi) */

/**
  * @brief  电角度的正弦与余弦值（同一控制周期内可复用于正向 Park / 逆向 Park 变换）
  */
typedef struct
{
    float sin_val;
    float cos_val;
} FOC_SinCos_t;

/**
  * @brief  初始化 STM32G431 硬件 CORDIC 协处理器（配置为单写双读 Cosine+Sine 模式）
  * @note   需在系统启动阶段调用一次，之后每次计算 sin/cos 仅需约 6 个硬件时钟周期（170 MHz 下约 35 ns）
  */
void FOC_CORDIC_Init(void);

/**
  * @brief  同步计算电角度的 sin(theta) 与 cos(theta)（一站式阻塞读取）
  * @param  theta_rad  电角度，单位：弧度 (rad)，支持任意实数范围（内部自动归一化至 [-pi, pi)）
  * @param  out        输出结构体指针，返回 sin_val 与 cos_val
  */
void FOC_CORDIC_SinCos(float theta_rad, FOC_SinCos_t *out);

/**
  * @brief  拆步非阻塞接口（第 1 步）：写入电角度立即触发硬件 CORDIC，不等待直接返回
  * @note   适合在 FOC 20 kHz 中断开头拿到电角度后立刻调用，期间 CPU 可并行执行 ADC 换算 / Clark 变换
  * @param  theta_rad  电角度，单位：弧度 (rad)
  */
void FOC_CORDIC_SinCos_Start(float theta_rad);

/**
  * @brief  拆步非阻塞接口（第 2 步）：读取硬件 CORDIC 已算好的 cos(theta) 与 sin(theta)
  * @note   需与 FOC_CORDIC_SinCos_Start() 配对使用；若中间 CPU 运算已超过 6 个周期，此处可实现 0 空等直读
  * @param  out  输出结构体指针，返回 sin_val 与 cos_val
  */
void FOC_CORDIC_SinCos_Read(FOC_SinCos_t *out);

#ifdef __cplusplus
}
#endif

#endif /* __FOC_CORDIC_H */
