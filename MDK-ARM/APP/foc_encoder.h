/**
  ******************************************************************************
  * @file    foc_encoder.h
  * @brief   增量式 AB 正交编码器数据获取与角度/转速解算模块（适配 KTH7823 + TIM3）
  * @note    硬件对应（浩盛单路电机开发板 V2.0，小板插 CN2）：
  *            - PB4 (TIM3_CH1) -> 编码器 A 相
  *            - PB5 (TIM3_CH2) -> 编码器 B 相
  *            - KTH7823 默认 1024 线 (PPT=1023)，TIM3 TI12 四倍频后单圈 4096 步 (ARR = 4095)
  ******************************************************************************
  */

#ifndef __FOC_ENCODER_H
#define __FOC_ENCODER_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include "foc_cordic.h"

/* 编码器单圈分辨率参数（KTH7823 默认 1024 线 × TIM3 四倍频 = 4096 步/圈） */
#define FOC_ENC_PPR                 (1024U)                     /* 物理线数（脉冲周期/圈） */
#define FOC_ENC_CPR                 (FOC_ENC_PPR * 4U)          /* 4 倍频单圈计数 = 4096（对应 TIM3 ARR = 4095） */
#define FOC_ENC_CPR_MASK            (FOC_ENC_CPR - 1U)          /* 0x0FFF，4096 为 2 的整数次幂，用位与替代取模 */
#define FOC_ENC_HALF_CPR            ((int32_t)(FOC_ENC_CPR / 2U))

/* 换算常量（单精度浮点后缀 f，走 Cortex-M4F 硬件 FPU） */
#define FOC_ENC_CNT_TO_RAD          (FOC_TWO_PI / (float)FOC_ENC_CPR)   /* 单步脉冲对应弧度 (2*pi / 4096) */
#define FOC_ENC_RAD_S_TO_RPM        (60.0f / FOC_TWO_PI)                /* rad/s 转 RPM 系数 */

/* 默认电机极对数与测速滑动窗口 / 低通滤波参数 */
#define FOC_ENC_DEFAULT_POLE_PAIRS  (7U)
#define FOC_ENC_SPEED_WIN_LEN       (3U)        /* 1 kHz 下 3 ms 滑动窗口差分 (4.88 RPM/脉冲，兼顾精度与低延迟) */
#define FOC_ENC_DEFAULT_SPEED_LPF   (0.35f)     /* 总测速延迟约 ~3.0 ms，避免轻惯量转子在高频段相位裕度不足 */

/**
  * @brief  编码器计数方向定义
  */
typedef enum
{
    FOC_ENC_DIR_NORMAL  = 1,    /* TIM3 递增方向与电机规定正转方向一致 */
    FOC_ENC_DIR_REVERSE = -1    /* TIM3 递增方向与电机规定正转方向相反（软件取反） */
} FOC_EncDir_t;

/**
  * @brief  增量式编码器对象结构体
  */
typedef struct
{
    /* --- 硬件绑定与配置参数 --- */
    TIM_HandleTypeDef *htim;            /* 绑定的定时编码器句柄（如 &htim3） */
    uint8_t            pole_pairs;      /* 电机极对数 Pn */
    FOC_EncDir_t       dir;             /* 方向极性 (+1 / -1) */
    int32_t            zero_offset;     /* d 轴 0° 电角度对应的机械计数值 (0 ~ 4095) */

    /* --- 原始采样与角度状态 --- */
    uint16_t           raw_cnt;         /* 定时器原始寄存器值 TIMx->CNT (0 ~ 4095) */
    int32_t            mech_cnt;        /* 方向校正后的单圈机械计数 (0 ~ 4095) */
    int32_t            last_mech_cnt;   /* 上一次单圈机械计数（用于跨零点增量计算） */
    int32_t            delta_cnt;       /* 本次更新相对上次的脉冲变化量（已处理 4095<->0 回绕） */
    int64_t            total_cnt;       /* 跨圈累计总脉冲数（供速度计算与位置闭环使用） */

    float              mech_angle_rad;  /* 单圈机械角度 [0, 2*pi) (rad) */
    float              elec_angle_rad;  /* 实时电角度 [0, 2*pi) (rad)，可直接传入 FOC_Park / FOC_InvPark */
    float              total_angle_rad; /* 多圈累计机械角度 (rad) */

    /* --- 转速状态（由 FOC_Encoder_CalcSpeed 周期更新） --- */
    float              speed_rad_s;     /* 滤波后的机械角速度 (rad/s) */
    float              speed_rpm;       /* 滤波后的机械转速 (RPM) */
    float              speed_lpf_alpha; /* 一阶低通滤波系数 (0 < alpha <= 1) */
    int64_t            speed_last_total;/* 上一次测速时记录的 total_cnt */
    int64_t            speed_win_buf[FOC_ENC_SPEED_WIN_LEN]; /* 滑动窗口历史 total_cnt 环形缓存 */
    uint8_t            speed_win_idx;   /* 滑动窗口当前写入索引 */
} FOC_Encoder_t;

/**
  * @brief  初始化增量式编码器模块并启动硬件定时器编码器接口
  * @param  enc         编码器对象指针
  * @param  htim        TIM 编码器句柄（如 &htim3）
  * @param  pole_pairs  电机极对数（如 7）
  * @param  dir         计数方向（FOC_ENC_DIR_NORMAL 或 FOC_ENC_DIR_REVERSE）
  */
void FOC_Encoder_Init(FOC_Encoder_t *enc,
                      TIM_HandleTypeDef *htim,
                      uint8_t pole_pairs,
                      FOC_EncDir_t dir);

/**
  * @brief  高速更新编码器计数、单圈/多圈机械角与电角度（建议在 20 kHz FOC 中断中调用）
  * @note   直接读取硬件 TIMx->CNT 寄存器并用位与运算取模，执行耗时极短
  * @param  enc  编码器对象指针
  */
void FOC_Encoder_Update(FOC_Encoder_t *enc);

/**
  * @brief  基于累计脉冲差（M 法）计算机械转速并进行一阶低通滤波
  * @note   建议以 500 Hz ~ 2 kHz（如 dt_sec = 0.001f）调用，避免在 20 kHz 下直接差分产生严重速度量化噪声
  * @param  enc     编码器对象指针
  * @param  dt_sec  本次调用距上次测速的时间间隔，单位：秒 (s)，必须 > 0
  */
void FOC_Encoder_CalcSpeed(FOC_Encoder_t *enc, float dt_sec);

/**
  * @brief  将当前转子所处机械位置设为 0° 电角度零偏（用于开机强拖对齐校准）
  * @param  enc  编码器对象指针
  */
void FOC_Encoder_SetZero(FOC_Encoder_t *enc);

/**
  * @brief  手动设置电角度零位偏移计数值 (0 ~ 4095)
  * @param  enc     编码器对象指针
  * @param  offset  零位偏移计数值
  */
void FOC_Encoder_SetZeroOffset(FOC_Encoder_t *enc, int32_t offset);

/**
  * @brief  运行时切换编码器计数方向，并同步刷新 last_mech_cnt 避免累计计数跳变
  * @param  enc  编码器对象指针
  * @param  dir  新方向极性（FOC_ENC_DIR_NORMAL 或 FOC_ENC_DIR_REVERSE）
  */
void FOC_Encoder_SetDir(FOC_Encoder_t *enc, FOC_EncDir_t dir);

/**
  * @brief  清零多圈累计位置计数（用于位置环回零）
  * @param  enc  编码器对象指针
  */
void FOC_Encoder_ResetTotal(FOC_Encoder_t *enc);

#ifdef __cplusplus
}
#endif

#endif /* __FOC_ENCODER_H */
