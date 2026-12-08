/**
  ******************************************************************************
  * @file    foc_pid.c
  * @brief   通用抗积分饱和 PID 控制器实现（单精度硬件 FPU）
  ******************************************************************************
  */

#include "foc_pid.h"

/**
  * @brief  内部辅助：单精度区间钳位
  */
__STATIC_INLINE float FOC_PidClamp(float val, float min_v, float max_v)
{
    if (val > max_v)
    {
        return max_v;
    }
    if (val < min_v)
    {
        return min_v;
    }
    return val;
}

/**
  * @brief  初始化 PID 控制器
  */
void FOC_PID_Init(FOC_PID_t *pid,
                  float kp,
                  float ki,
                  float kd,
                  float dt,
                  float out_min,
                  float out_max)
{
    if (pid == NULL)
    {
        return;
    }

    pid->kp     = kp;
    pid->ki     = ki;
    pid->kd     = kd;
    pid->dt     = (dt > 0.0f) ? dt : 0.00005f;
    pid->inv_dt = 1.0f / pid->dt;

    if (out_min > out_max)
    {
        float tmp = out_min;
        out_min   = out_max;
        out_max   = tmp;
    }

    pid->out_min = out_min;
    pid->out_max = out_max;
    pid->int_min = out_min;
    pid->int_max = out_max;

    FOC_PID_Reset(pid);
}

/**
  * @brief  清零 PID 内部状态
  */
void FOC_PID_Reset(FOC_PID_t *pid)
{
    if (pid == NULL)
    {
        return;
    }

    pid->err      = 0.0f;
    pid->prev_err = 0.0f;
    pid->p_term   = 0.0f;
    pid->i_term   = 0.0f;
    pid->d_term   = 0.0f;
    pid->out      = 0.0f;
}

/**
  * @brief  动态更新输出与积分限幅
  */
void FOC_PID_SetOutputLimits(FOC_PID_t *pid, float out_min, float out_max)
{
    if ((pid == NULL) || (out_min > out_max))
    {
        return;
    }

    pid->out_min = out_min;
    pid->out_max = out_max;
    pid->int_min = out_min;
    pid->int_max = out_max;
    pid->i_term  = FOC_PidClamp(pid->i_term, pid->int_min, pid->int_max);
}

/**
  * @brief  执行一次带前馈与条件抗积分饱和的 PID 运算
  */
float FOC_PID_UpdateFF(FOC_PID_t *pid, float ref, float fbk, float ff)
{
    float err;
    float p_term;
    float d_term;
    float unsat_out;
    uint8_t sat_high;
    uint8_t sat_low;

    if (pid == NULL)
    {
        return 0.0f;
    }

    /* 1. 计算误差、比例项与微分项（纯 PI 时 kd == 0 跳过微分运算） */
    err    = ref - fbk;
    p_term = pid->kp * err;
    d_term = (pid->kd != 0.0f) ? (pid->kd * (err - pid->prev_err) * pid->inv_dt) : 0.0f;

    /* 2. 条件积分法（Anti-Windup）：输出已顶到上限且误差继续为正（或顶到下限且误差继续为负）时暂停积分 */
    unsat_out = p_term + pid->i_term + d_term + ff;
    sat_high  = ((unsat_out >= pid->out_max) && (err > 0.0f)) ? 1U : 0U;
    sat_low   = ((unsat_out <= pid->out_min) && (err < 0.0f)) ? 1U : 0U;

    if ((sat_high == 0U) && (sat_low == 0U))
    {
        pid->i_term += (pid->ki * pid->dt) * err;
        pid->i_term  = FOC_PidClamp(pid->i_term, pid->int_min, pid->int_max);
    }

    /* 3. 合成并限幅最终输出 */
    pid->err      = err;
    pid->prev_err = err;
    pid->p_term   = p_term;
    pid->d_term   = d_term;
    pid->out      = FOC_PidClamp(p_term + pid->i_term + d_term + ff, pid->out_min, pid->out_max);

    return pid->out;
}
