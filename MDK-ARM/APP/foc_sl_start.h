/**
  ******************************************************************************
  * @file    foc_sl_start.h
  * @brief   纯无感三段式启动与相角平滑融合模块（预定位 -> I/F 恒流加速 -> EKF 锁定 -> 无冲击融合）
  * @note    彻底无需任何编码器信号，拔掉 KTH7823 排线即可独立完成开机启动与无缝切入 EKF 闭环：
  *            Stage 1 (ALIGN)      : 软斜坡注入 d 轴预定位电流 (0 -> 1.5A, 350 ms)，吸死转子至已知 0°
  *            Stage 2 (IF_RAMP)    : 20 kHz 电流闭环恒流强拖 (Iq = ±1.0A)，匀加速扫频至 400 RPM
  *            Stage 3 (LOCK_CHECK) : 恒速保持并监测 EKF 转速与功角收敛（连续 60 ms 稳定即通过）
  *            Stage 4 (BLEND)      : 150 ms 内将控制角从 θ_if 平滑收敛至 θ_ekf，同步收窄 Iq 至等效有效力矩，
  *                                   实现零角度跳变、零力矩冲击无缝交权给纯 EKF 无感闭环
  ******************************************************************************
  */

#ifndef __FOC_SL_START_H
#define __FOC_SL_START_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include "foc_cordic.h"
#include "foc_pwm.h"
#include "foc_ekf.h"

/* ======================== 纯无感启动参数配置（适配 4006 外转子电机） ======================== */
/* 1. 预定位阶段 (Stage 1) */
#define FOC_SL_ALIGN_ID_A               (1.50f)     /* 预定位稳态 d 轴吸合电流 (A) */
#define FOC_SL_ALIGN_RAMP_TICKS         (3000U)     /* d 轴电流软斜坡爬升时间：150 ms @ 20 kHz */
#define FOC_SL_ALIGN_HOLD_TICKS         (4000U)     /* d 轴恒流静置阻尼时间：200 ms @ 20 kHz */

/* 2. I/F 恒流开环加速阶段 (Stage 2) */
#define FOC_SL_IF_IQ_A                  (1.00f)     /* I/F 恒流强拖电流幅值 (A)，兼顾空载平顺与轻载启动裕量 */
#define FOC_SL_IF_TARGET_RPM            (400.0f)    /* I/F 加速目标切换转速 (RPM)，此时反电动势充沛 EKF 极稳 */
#define FOC_SL_IF_ACCEL_RPM_S           (500.0f)    /* I/F 开环匀加速度 (RPM/s)，约 0.8 s 达标 */

/* 3. EKF 锁定判稳阶段 (Stage 3，完全不依赖编码器) */
#define FOC_SL_LOCK_SPD_TOL_RPM         (90.0f)     /* EKF 估计转速与 I/F 转速允许偏差窗口 (RPM) */
#define FOC_SL_LOCK_DELTA_MAX_DEG       (115.0f)    /* I/F 功角同步有效上限 (deg) */
#define FOC_SL_LOCK_CONFIRM_TICKS       (1200U)     /* 连续稳定确认时间：60 ms @ 20 kHz */
#define FOC_SL_LOCK_TIMEOUT_TICKS       (16000U)    /* 锁定超时保护：800 ms（防堵转/缺相瞎切） */

/* 4. 相角与电流平滑融合阶段 (Stage 4) */
#define FOC_SL_BLEND_TICKS              (3000U)     /* 融合过渡时间：150 ms @ 20 kHz */
#define FOC_SL_BLEND_MIN_COS_SCALE      (0.22f)     /* 融合终点最小力矩电流折算系数（防过小掉速） */

/**
  * @brief  纯无感启动状态机阶段枚举
  */
typedef enum
{
    FOC_SL_STAGE_IDLE = 0,          /* 空闲 */
    FOC_SL_STAGE_ALIGN,             /* 1. 软斜坡 d 轴预定位 (0 -> 1.5A, 350 ms) */
    FOC_SL_STAGE_IF_RAMP,           /* 2. I/F 恒流开环匀加速强拖 (0 -> ±400 RPM) */
    FOC_SL_STAGE_LOCK_CHECK,        /* 3. 恒速强拖等待 EKF 锁定收敛 (纯无感自判) */
    FOC_SL_STAGE_BLEND,             /* 4. 150 ms 功角与电流无冲击平滑融合交权 */
    FOC_SL_STAGE_DONE,              /* 5. 启动与融合完成，可无缝切入纯 EKF 无感闭环 */
    FOC_SL_STAGE_ERROR              /* 6. 启动失败（超时未锁定 / 堵转保护） */
} FOC_SlStage_t;

/**
  * @brief  纯无感启动控制对象结构体（可直接加入 Keil Watch 观察）
  */
typedef struct
{
    volatile FOC_SlStage_t stage;           /* 当前启动阶段 */
    int8_t                 dir;             /* 启动方向：+1 正转，-1 反转 */
    uint8_t                pole_pairs;      /* 电机极对数 */
    uint32_t               tick;            /* 当前阶段计数 (20 kHz) */
    uint32_t               lock_ok_cnt;     /* EKF 连续满足锁定判据的拍数 */

    /* --- I/F 开环虚拟状态 --- */
    float                  rpm_if;          /* 当前 I/F 机械转速 (RPM) */
    float                  omega_e_if;      /* 当前 I/F 电角速度 (rad/s) */
    float                  theta_if_rad;    /* 当前 I/F 虚拟电角度 [0, 2*pi) (rad) */
    float                  theta_if_deg;    /* 当前 I/F 虚拟电角度 [0, 360) (deg) */

    /* --- 融合交权状态与诊断 --- */
    float                  delta_rad;       /* 实时功角差 wrap(theta_if - theta_ekf) (rad) */
    float                  delta_deg;       /* 实时功角差 (deg)，融合期平滑收敛至 0° */
    float                  blend_delta0;    /* 进入融合瞬间锁存的初始功角差 (rad) */
    float                  blend_iq_start;  /* 融合起始电流 (A) */
    float                  blend_iq_end;    /* 融合终点平滑收窄电流 (A)，作为速度环积分预装载初值 */
    float                  handoff_iq_a;    /* 交权瞬间推荐预载到 pid_speed.i_term 的力矩电流 (A) */
    float                  handoff_rpm;     /* 交权瞬间推荐同步到 speed_ramp_rpm 的转速 (RPM) */
} FOC_SlStart_t;

/**
  * @brief  初始化纯无感启动模块
  * @param  sl          对象指针
  * @param  pole_pairs  电机极对数（如 7）
  */
void FOC_SlStart_Init(FOC_SlStart_t *sl, uint8_t pole_pairs);

/**
  * @brief  启动一轮纯无感三段式启动（支持正反转方向自动识别）
  * @param  sl          对象指针
  * @param  pole_pairs  电机极对数
  * @param  dir         启动方向：>= 0 正转 (+1)，< 0 反转 (-1)
  */
void FOC_SlStart_Start(FOC_SlStart_t *sl, uint8_t pole_pairs, int8_t dir);

/**
  * @brief  20 kHz 执行一次纯无感启动状态机步进
  * @param  sl           对象指针
  * @param  ekf          实时运行中的 4 阶 EKF 观测器对象（用于锁定判据与融合过渡）
  * @param  id_ref_out   输出本拍目标 d 轴电流 (A)
  * @param  iq_ref_out   输出本拍目标 q 轴电流 (A)
  * @param  theta_out    输出本拍用于电流环 Park / InvPark 的控制电角度 [0, 2*pi) (rad)
  * @param  run_ekf_out  输出是否应在当前拍更新 EKF（预定位期为 0，I/F 起转为 1）
  * @retval 当前启动阶段（FOC_SL_STAGE_DONE 表示可立即无扰切入纯 EKF 无感闭环）
  */
FOC_SlStage_t FOC_SlStart_Step20kHz(FOC_SlStart_t *sl,
                                    FOC_EKF_t *ekf,
                                    float *id_ref_out,
                                    float *iq_ref_out,
                                    float *theta_out,
                                    uint8_t *run_ekf_out);

#ifdef __cplusplus
}
#endif

#endif /* __FOC_SL_START_H */
