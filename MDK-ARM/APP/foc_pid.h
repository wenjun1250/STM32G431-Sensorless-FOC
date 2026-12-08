/**
  ******************************************************************************
  * @file    foc_pid.h
  * @brief   通用抗积分饱和 PID 控制器模块（支持电流环 PI + 前馈 / 速度环 PI / 位置环 PID）
  * @note    特性：
  *            - 全单精度浮点 (Cortex-M4F 硬件 FPU)，初始化预计算 inv_dt，运行期零除法
  *            - 采用条件积分法 (Conditional Integration / Clamping) 抗积分饱和
  *            - 支持运行时动态更新输出上下限（适配随母线电压 Udc 变化的动态电压限幅）
  *            - 支持可选前馈叠加 (FOC_PID_UpdateFF)，便于电流环解耦前馈对比实验
  ******************************************************************************
  */

#ifndef __FOC_PID_H
#define __FOC_PID_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

/**
  * @brief  通用 PID 控制器对象结构体
  */
typedef struct
{
    /* --- 控制器参数 --- */
    float kp;           /* 比例系数 */
    float ki;           /* 连续域积分系数 (单位: 输出单位 / (误差单位 * s)) */
    float kd;           /* 连续域微分系数 (电流环 / 速度环置 0.0f 即可) */
    float dt;           /* 控制周期 (s)，例如 20 kHz 电流环为 0.00005f */
    float inv_dt;       /* 1.0f / dt（预计算，避免微分项运行时除法） */
    float out_min;      /* 最终输出下限 */
    float out_max;      /* 最终输出上限 */
    float int_min;      /* 积分项下限 */
    float int_max;      /* 积分项上限 */

    /* --- 运行态与观测分量 --- */
    float err;          /* 本次误差 ref - fbk */
    float prev_err;     /* 上次误差 */
    float p_term;       /* 比例项输出 */
    float i_term;       /* 积分项累加值 */
    float d_term;       /* 微分项输出 */
    float out;          /* 最终限幅后输出 */
} FOC_PID_t;

/**
  * @brief  初始化 PID 控制器参数并清零内部状态
  * @param  pid      PID 对象指针
  * @param  kp       比例系数
  * @param  ki       连续域积分系数
  * @param  kd       连续域微分系数（纯 PI 传 0.0f）
  * @param  dt       采样/控制周期 (s)，必须 > 0
  * @param  out_min  输出下限
  * @param  out_max  输出上限
  */
void FOC_PID_Init(FOC_PID_t *pid,
                  float kp,
                  float ki,
                  float kd,
                  float dt,
                  float out_min,
                  float out_max);

/**
  * @brief  复位 PID 内部积分项与历史误差（模式切换或急停时调用）
  */
void FOC_PID_Reset(FOC_PID_t *pid);

/**
  * @brief  运行时动态更新输出上下限（同步约束积分项上下限，供动态母线限幅使用）
  */
void FOC_PID_SetOutputLimits(FOC_PID_t *pid, float out_min, float out_max);

/**
  * @brief  执行一次带前馈与条件抗积分饱和的 PID 计算
  * @param  pid  PID 对象指针
  * @param  ref  目标给定值
  * @param  fbk  实际反馈值
  * @param  ff   前馈补偿量（无前馈传 0.0f）
  * @retval 限幅后的控制输出
  */
float FOC_PID_UpdateFF(FOC_PID_t *pid, float ref, float fbk, float ff);

/**
  * @brief  执行一次标准无前馈 PID 计算
  */
__STATIC_INLINE float FOC_PID_Update(FOC_PID_t *pid, float ref, float fbk)
{
    return FOC_PID_UpdateFF(pid, ref, fbk, 0.0f);
}

#ifdef __cplusplus
}
#endif

#endif /* __FOC_PID_H */
