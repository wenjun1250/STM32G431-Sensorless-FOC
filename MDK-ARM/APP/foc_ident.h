/**
  ******************************************************************************
  * @file    foc_ident.h
  * @brief   PMSM 高精度电机参数自动辨识模块（Rs / V_dead / Ls / flux / KV）
  * @note    针对低阻低感表贴式无刷电机 + EG2104 死区硬件设计的 5 阶段抗死区辨识流程：
  *            1) 静态电锁死预定位（强制 theta_e = 0.0f，绝不读编码器，保守弱 PI 稳流）
  *            2) 双电流点差分测相电阻 Rs 与单相死区压降 V_dead = 3/4 * V_dt_d
  *            3) 直流偏置 (2.0A，三相远离零点) + 5 kHz 四相位自适应方波注入 + arctanh 扣电阻测电感 Ls
  *            4) 双中高速稳态 (600 / 1400 RPM) + 反电动势矢量模长差分法测磁链 psi_f 与实测 KV
  *            5) 参数物理边界校验，自动导出供 EKF 无感观测器与电流环自整定使用
  ******************************************************************************
  */

#ifndef __FOC_IDENT_H
#define __FOC_IDENT_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include "foc_pid.h"
#include "foc_clark.h"
#include "foc_park.h"
#include "foc_pwm.h"

/* ======================== 辨识测试激励与时序参数 ======================== */
/* 1. 静态电阻与死区测试参数（强制 theta_e = 0.0f，纯电磁吸合锁死） */
#define FOC_IDENT_RS_I1_A               (1.0f)      /* 低电流测试点 Id1 (A) */
#define FOC_IDENT_RS_I2_A               (3.0f)      /* 高电流测试点 Id2 (A) */
#define FOC_IDENT_RS_PI_KP              (0.02f)     /* 保守稳流器比例系数 (V/A)，适配未知电机绝不震荡 */
#define FOC_IDENT_RS_PI_KI              (30.0f)     /* 保守稳流器积分系数 (V/(A*s)) */
#define FOC_IDENT_RS_MAX_U_V            (3.0f)      /* 静态测试电压安全上限 (V) */

#define FOC_IDENT_RS_ALIGN_TICKS        (6000U)     /* 预定位静置等待：300 ms @ 20 kHz */
#define FOC_IDENT_RS_MEAS1_TICKS        (2000U)     /* 点 1 采样均值：100 ms @ 20 kHz */
#define FOC_IDENT_RS_SETTLE2_TICKS      (1600U)     /* 点 2 电流稳态等待：80 ms @ 20 kHz */
#define FOC_IDENT_RS_MEAS2_TICKS        (2000U)     /* 点 2 采样均值：100 ms @ 20 kHz */

/* 2. 电感测试参数（直流偏置 2.0A 防三相过零 + 5 kHz 四相位方波注入） */
#define FOC_IDENT_LS_BIAS_I_A           (2.0f)      /* 直流偏置中心电流 (A)，Ia=2A, Ib=Ic=-1A 严格远离零点 */
#define FOC_IDENT_LS_BIAS_SETTLE_TICKS  (1600U)     /* 直流偏置稳流锁存：80 ms @ 20 kHz */
#define FOC_IDENT_LS_HALF_PERIOD_S      (0.000100f) /* 5 kHz 方波半周期 Th = 2 * 50 us = 100 us */
#define FOC_IDENT_LS_INIT_INJ_V         (0.50f)     /* 初试注入幅值 (V) */
#define FOC_IDENT_LS_MIN_INJ_V          (0.15f)     /* 最小注入幅值 (V) */
#define FOC_IDENT_LS_MAX_INJ_V          (2.50f)     /* 最大注入幅值 (V) */
#define FOC_IDENT_LS_TARGET_DIPP_A      (0.90f)     /* 目标峰峰值电流甜区中心 (A) */
#define FOC_IDENT_LS_MIN_DIPP_A         (0.45f)     /* 峰峰值下限（低于此自动加压） */
#define FOC_IDENT_LS_MAX_DIPP_A         (1.40f)     /* 峰峰值上限（高于此自动减压防过零） */
#define FOC_IDENT_LS_MIN_INST_I_A       (0.50f)     /* 最小瞬时 Ia 保护门限（保证 Ib/Ic <= -0.25A 不过零） */
#define FOC_IDENT_LS_MAX_RETRIES        (4U)        /* 自适应幅值最多重试次数 */
#define FOC_IDENT_LS_PROBE_SKIP_TICKS   (40U)       /* 试探阶段跳过前 10 个周期 (2 ms) */
#define FOC_IDENT_LS_PROBE_TICKS        (440U)      /* 试探阶段总拍数 (22 ms = 110 周期) */
#define FOC_IDENT_LS_MEAS_SKIP_TICKS    (40U)       /* 精测阶段跳过前 10 个周期 (2 ms) */
#define FOC_IDENT_LS_MEAS_TICKS         (2040U)     /* 精测阶段总拍数 (102 ms = 510 周期) */

/* 3. 磁链测试参数（双中高速稳态 + 反电动势矢量模长差分法） */
#define FOC_IDENT_FLUX_RPM1             (600.0f)    /* 低速稳态测量点 (RPM) */
#define FOC_IDENT_FLUX_RPM2             (1400.0f)   /* 高速稳态测量点 (RPM) */
#define FOC_IDENT_FLUX_SETTLE1_TICKS    (14000U)    /* 爬坡稳定至 600 RPM：700 ms @ 20 kHz */
#define FOC_IDENT_FLUX_MEAS1_TICKS      (6000U)     /* 600 RPM 稳态采样：300 ms @ 20 kHz */
#define FOC_IDENT_FLUX_SETTLE2_TICKS    (16000U)    /* 爬坡稳定至 1400 RPM：800 ms @ 20 kHz */
#define FOC_IDENT_FLUX_MEAS2_TICKS      (6000U)     /* 1400 RPM 稳态采样：300 ms @ 20 kHz */

/* 4. 辨识结果物理合法性边界 */
#define FOC_IDENT_VALID_RS_MIN          (0.01f)     /* 10 mΩ */
#define FOC_IDENT_VALID_RS_MAX          (20.0f)     /* 20 Ω */
#define FOC_IDENT_VALID_LS_MIN          (0.000005f) /* 5 uH */
#define FOC_IDENT_VALID_LS_MAX          (0.050f)    /* 50 mH */
#define FOC_IDENT_VALID_FLUX_MIN        (0.0002f)   /* 0.2 mWb */
#define FOC_IDENT_VALID_FLUX_MAX        (0.200f)    /* 200 mWb */
#define FOC_IDENT_VALID_VDEAD_MAX       (1.0f)      /* 1.0 V */

/* 推荐电流环带宽（用于计算推荐 Kp / Ki 参考值：500 Hz） */
#define FOC_IDENT_REC_BW_RAD_S          (3141.59265f)

/**
  * @brief  参数自动辨识状态机阶段枚举
  */
typedef enum
{
    FOC_IDENT_STAGE_IDLE = 0,       /* 空闲 */
    FOC_IDENT_STAGE_RS_ALIGN,       /* 1. 强行 theta_e=0 电锁死预定位 (300 ms) */
    FOC_IDENT_STAGE_RS_MEAS_1,      /* 2. Id1=1.0A 稳态均值采集 (100 ms) */
    FOC_IDENT_STAGE_RS_SETTLE_2,    /* 3. Id2=3.0A 切换等待稳态 (80 ms) */
    FOC_IDENT_STAGE_RS_MEAS_2,      /* 4. Id2=3.0A 稳态均值采集并解算 Rs & V_dead (100 ms) */
    FOC_IDENT_STAGE_LS_BIAS_SETTLE, /* 5. 稳流至 2.0A 锁存直流偏置电压 U_bias (80 ms) */
    FOC_IDENT_STAGE_LS_PROBE,       /* 6. 5 kHz 四相位方波试探与自适应幅值调节 */
    FOC_IDENT_STAGE_LS_MEAS,        /* 7. 5 kHz 四相位方波精测并由 arctanh 解算 Ls (100 ms) */
    FOC_IDENT_STAGE_FLUX_SPIN_1,    /* 8. 有感速度环稳定至 600 RPM (700 ms) */
    FOC_IDENT_STAGE_FLUX_MEAS_1,    /* 9. 600 RPM 稳态反电动势矢量采样 (300 ms) */
    FOC_IDENT_STAGE_FLUX_SPIN_2,    /* 10. 有感速度环稳定至 1400 RPM (800 ms) */
    FOC_IDENT_STAGE_FLUX_MEAS_2,    /* 11. 1400 RPM 稳态反电动势矢量采样并解算 psi_f & KV (300 ms) */
    FOC_IDENT_STAGE_DONE,           /* 12. 全部辨识成功并通过边界校验 */
    FOC_IDENT_STAGE_ERROR           /* 13. 辨识异常失败 */
} FOC_IdentStage_t;

/**
  * @brief  辨识错误诊断码枚举
  */
typedef enum
{
    FOC_IDENT_ERR_NONE = 0,
    FOC_IDENT_ERR_RS_RANGE,         /* 电阻测算值越界或两电流点差值不足 */
    FOC_IDENT_ERR_LS_RANGE,         /* 电感测算值越界或方波响应异常 */
    FOC_IDENT_ERR_FLUX_RANGE,       /* 磁链测算值越界或两转速点差值不足 */
    FOC_IDENT_ERR_VDEAD_RANGE       /* 死区压降测算值越界 */
} FOC_IdentErr_t;

/**
  * @brief  电机参数辨识对象结构体（可直接加入 Keil Watch 观察）
  */
typedef struct
{
    /* --- 状态与诊断 --- */
    volatile FOC_IdentStage_t stage;        /* 当前辨识阶段 */
    volatile FOC_IdentErr_t   err_code;     /* 错误码（正常为 0） */
    volatile uint8_t          is_valid;     /* 1: 已完成且所有参数通过物理合法性校验 */
    uint8_t                   pole_pairs;   /* 电机极对数（用于算 omega_e 与 KV） */
    uint32_t                  tick;         /* 当前阶段已运行 20 kHz 拍数 */

    /* --- 静态稳流内部保守 PI --- */
    FOC_PID_t                 pid_static_id;

    /* --- 最终辨识核心参数 --- */
    float                     rs_ohm;       /* 相电阻 Rs (Ω) */
    float                     v_dt_d;       /* 静止 d 轴等效总死区压降 (V) */
    float                     v_dead_phase; /* 还原后的单相死区压降 V_dead = 3/4 * V_dt_d (V) */
    float                     ls_h;         /* 相电感 Ls (H) */
    float                     ls_uh;        /* 相电感 Ls (µH，便于观察) */
    float                     flux_wb;      /* 永磁磁链 psi_f (Wb，双速矢量差分) */
    float                     flux_mwb;     /* 永磁磁链 psi_f (mWb，便于 VOFA+ 观察) */
    float                     flux_single_wb;/* 高速单点参考磁链 |E2|/we2 (Wb，供交叉验算) */
    float                     est_kv;       /* 实测等效 KV (RPM / V_LL_rms) */
    float                     rec_cur_kp;   /* 推荐电流环 Kp @ 500 Hz 带宽 (V/A) */
    float                     rec_cur_ki;   /* 推荐电流环 Ki @ 500 Hz 带宽 (V/(A*s)) */

    /* --- 过程观测诊断中间量（便于复核每一步精度） --- */
    float                     rs_i1_avg;
    float                     rs_u1_avg;
    float                     rs_i2_avg;
    float                     rs_u2_avg;

    float                     ls_bias_u;    /* 锁存的 2.0A 直流偏置电压 (V) */
    float                     ls_inj_u;     /* 最终自适应确定的 5 kHz 方波幅值 (V) */
    float                     ls_di_pp;     /* 实测四相位峰峰值电流 ΔI_pp (A) */
    float                     ls_i_min;     /* 实测四相位最小电流（验证未过零） (A) */
    uint8_t                   ls_retry_cnt; /* 自适应幅值重试计数 */

    float                     flux_we1;
    float                     flux_e1_v;
    float                     flux_we2;
    float                     flux_e2_v;

    /* --- 内部累加器 --- */
    float                     acc_a;
    float                     acc_b;
    float                     acc_c;
    float                     acc_d;
    float                     acc_e;
    float                     phase_sum[4];
    uint32_t                  phase_cnt[4];
    uint32_t                  acc_cnt;
} FOC_Ident_t;

/**
  * @brief  初始化参数辨识模块
  * @param  id          辨识对象指针
  * @param  pole_pairs  电机极对数（如 7）
  */
void FOC_Ident_Init(FOC_Ident_t *id, uint8_t pole_pairs);

/**
  * @brief  启动一轮完整 5 阶段参数自动辨识
  * @param  id          辨识对象指针
  * @param  pole_pairs  电机极对数
  */
void FOC_Ident_Start(FOC_Ident_t *id, uint8_t pole_pairs);

/**
  * @brief  判断是否处于静态辨识阶段（阶段 1~7：必须强行 theta_e = 0.0f，绝不走速度环）
  * @retval 1: 静态辨识阶段（由 FOC_Ident_StepStatic20kHz 接管 u_dq 与 theta=0）
  *         0: 旋转磁链阶段或空闲/结束（旋转阶段由外部速度环驱动，调用 FOC_Ident_StepFlux20kHz）
  */
uint8_t FOC_Ident_IsStaticPhase(const FOC_Ident_t *id);

/**
  * @brief  判断是否处于旋转磁链辨识阶段（阶段 8~11）
  * @param  target_rpm_out  可选输出：返回当前旋转阶段期望的目标转速 (600 / 1400 RPM)
  * @retval 1: 处于旋转磁链辨识阶段；0: 否
  */
uint8_t FOC_Ident_IsFluxPhase(const FOC_Ident_t *id, float *target_rpm_out);

/**
  * @brief  20 kHz 静态辨识步进（阶段 1~7：电锁死测 Rs、V_dead、Ls）
  * @note   必须传入未滤波的原始瞬时 Alpha 电流 (i_ab->alpha，在 theta_e=0 时严格等于 Ia 与瞬时 Id)
  * @param  id           辨识对象指针
  * @param  i_alpha_raw  本拍未滤波瞬时 Alpha/A 相电流 (A)
  * @param  u_dq_out     输出本拍目标电压 (Ud, Uq=0)
  * @param  theta_out    输出电角度（始终强行写死为 0.0f）
  * @retval 当前辨识阶段
  */
FOC_IdentStage_t FOC_Ident_StepStatic20kHz(FOC_Ident_t *id,
                                           float i_alpha_raw,
                                           FOC_DQ_t *u_dq_out,
                                           float *theta_out);

/**
  * @brief  20 kHz 旋转磁链辨识采样步进（阶段 8~11：由闭环速度环驱动至 600 / 1400 RPM）
  * @param  id          辨识对象指针
  * @param  u_dq_cmd    本拍电流环经圆形限幅后的实际目标电压 (Ud, Uq) (V)
  * @param  i_dq_filt   本拍滤波后的 (Id, Iq) (A)
  * @param  mech_rad_s  编码器滤波后的机械角速度 (rad/s)
  * @retval 当前辨识阶段（完成后返回 FOC_IDENT_STAGE_DONE，异常返回 FOC_IDENT_STAGE_ERROR）
  */
FOC_IdentStage_t FOC_Ident_StepFlux20kHz(FOC_Ident_t *id,
                                         const FOC_DQ_t *u_dq_cmd,
                                         const FOC_DQ_t *i_dq_filt,
                                         float mech_rad_s);

#ifdef __cplusplus
}
#endif

#endif /* __FOC_IDENT_H */
