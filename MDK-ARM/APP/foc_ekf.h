/**
  ******************************************************************************
  * @file    foc_ekf.h
  * @brief   表贴式 PMSM 4 阶扩展卡尔曼滤波 (EKF) 无感转子位置与转速观测器
  * @note    工程优化要点：
  *            1) 状态向量 x = [I_alpha, I_beta, omega_e, theta_e]^T，观测 y = [I_alpha, I_beta]^T
  *            2) 采用零阶保持精确指数离散化 (a_d = exp(-Rs*Ts/Ls), b_d = (1-a_d)/Rs)，
  *               避免 4006 低电感 (44 uH) 下欧拉离散化带来的 ~10% 增益系统误差
  *            3) 内置三相光滑死区电压补偿 (V_dead)，显著提升 EG2104 硬件在低速下的观测精度
  *            4) 手写展开对称协方差 P (10 独立元素) + 2x2 解析求逆 + STM32G4 硬件 CORDIC，
  *               20 kHz 中断单次执行仅 ~3~5 us，无矩阵库冗余开销且杜绝协方差失对称发散
  ******************************************************************************
  */

#ifndef __FOC_EKF_H
#define __FOC_EKF_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include "foc_cordic.h"
#include "foc_clark.h"
#include "foc_pwm.h"

/* ======================== 默认电机实测模型参数 (4006 M=3 实测真参) ======================== */
#define FOC_EKF_DEFAULT_RS_OHM          (0.1954f)       /* 回路等效相电阻 Rs (Ω) */
#define FOC_EKF_DEFAULT_LS_H            (0.00004427f)   /* 相电感 Ls (44.27 uH) */
#define FOC_EKF_DEFAULT_FLUX_WB         (0.002490f)     /* 永磁磁链 psi_f (2.490 mWb，跨速域实测微调消除 +2% 速度偏置) */
#define FOC_EKF_DEFAULT_VDEAD_V         (0.1717f)       /* 单相死区压降 V_dead (V) */
#define FOC_EKF_DEFAULT_POLE_PAIRS      (7U)            /* 极对数 Pn */

/* 死区补偿软饱和阈值电流 (A)：避开零点硬符号抖动 */
#define FOC_EKF_DT_SOFT_I_A             (0.15f)

/* ======================== EKF 噪声协方差默认配置 (可在 Keil Watch 或 VOFA+ 在线微调) ======================== */
#define FOC_EKF_DEFAULT_Q_I             (0.05f)         /* 电流状态过程噪声方差 (A^2) */
#define FOC_EKF_DEFAULT_Q_OMEGA         (40.0f)         /* 电角速度过程噪声方差 ((rad/s)^2)，抑制转速毛刺并保留快动态 */
#define FOC_EKF_DEFAULT_Q_THETA         (0.00001f)      /* 电角度过程噪声方差 (1e-5 rad^2)，强制 dθ/dt=ω 消除稳态速度偏置 */
#define FOC_EKF_DEFAULT_R_I             (1.00f)         /* 电流观测噪声方差 (A^2)，抑开关采样毛刺 */

/* 初始协方差对角初值（确保启动快速拉入锁定） */
#define FOC_EKF_INIT_P_I                (1.0f)
#define FOC_EKF_INIT_P_OMEGA            (1000.0f)
#define FOC_EKF_INIT_P_THETA            (10.0f)

/* 估计转速限幅与展示滤波 */
#define FOC_EKF_MAX_OMEGA_E             (4000.0f)       /* 最大允许电角速度限幅 (rad/s, 约 5450 RPM @ 7pp) */
#define FOC_EKF_SPEED_LPF_ALPHA         (0.01f)         /* 20 kHz 下的速度输出低通系数 (fc ≈ 32 Hz) */

/**
  * @brief  4 阶 PMSM 扩展卡尔曼滤波器对象结构体
  */
typedef struct
{
    /* --- 电机物理模型与预计算离散系数 --- */
    float    rs_ohm;            /* 相电阻 Rs (Ω) */
    float    ls_h;              /* 相电感 Ls (H) */
    float    flux_wb;           /* 永磁磁链 psi_f (Wb) */
    float    v_dead_phase;      /* 单相死区压降 V_dead (V) */
    uint8_t  pole_pairs;        /* 极对数 Pn */
    float    dt_sec;            /* 采样周期 Ts (50 us) */

    float    a_d;               /* 精确指数衰减因子 exp(-Rs*Ts/Ls) */
    float    b_d;               /* 精确零阶保持输入增益 (1 - a_d) / Rs */
    float    k_flux;            /* 预计算反电势增益 b_d * psi_f */
    float    inv_pp_rad_to_rpm; /* 预计算电角速度转机械 RPM 系数：60 / (2*pi*Pn) */

    /* --- 死区补偿与噪声参数 (支持运行时动态调优) --- */
    uint8_t  enable_dt_comp;    /* 1: 开启三相光滑死区压降补偿 (默认开启)；0: 关闭对比 */
    float    q_i;               /* 电流过程噪声 Q[0,0] = Q[1,1] */
    float    q_omega;           /* 电角速度过程噪声 Q[2,2] */
    float    q_theta;           /* 电角度过程噪声 Q[3,3] */
    float    r_i;               /* 电流观测噪声 R[0,0] = R[1,1] */

    /* --- 4 阶状态估计值 x = [i_alpha, i_beta, omega_e, theta_e]^T --- */
    float    i_alpha_est;       /* 估计 Alpha 电流 (A) */
    float    i_beta_est;        /* 估计 Beta 电流 (A) */
    float    omega_e_est;       /* 估计瞬时电角速度 (rad/s) */
    float    theta_e_est;       /* 估计电角度 [0, 2*pi) (rad) */

    /* --- 对称协方差矩阵 P 上三角 10 个独立元素 --- */
    float    p00, p01, p02, p03;
    float         p11, p12, p13;
    float              p22, p23;
    float                   p33;

    /* --- 工程输出与精度监控量 --- */
    float    theta_e_deg;       /* 估计电角度 [0, 360) (deg) */
    float    speed_rpm_raw;     /* 估计瞬时机械转速 (RPM) */
    float    speed_rpm_filt;    /* 低通平滑后估计机械转速 (RPM) */
    float    u_alpha_eff;       /* 死区补偿后的有效 Alpha 电压 (V) */
    float    u_beta_eff;        /* 死区补偿后的有效 Beta 电压 (V) */
    float    innov_alpha;       /* Alpha 电流新息残差 (观测 - 预测) */
    float    innov_beta;        /* Beta 电流新息残差 (观测 - 预测) */
    float    angle_err_deg;     /* 影子模式：wrap(theta_ekf - theta_enc) 电角度误差 (-180 ~ +180°) */
    float    speed_err_rpm;     /* 影子模式：speed_ekf - speed_enc 转速误差 (RPM) */
} FOC_EKF_t;

/**
  * @brief  初始化 4 阶 EKF 观测器（加载默认实测真参并复位协方差矩阵）
  * @param  ekf         EKF 对象指针
  * @param  dt_sec      采样周期 (s)，如 0.00005f (20 kHz)
  * @param  pole_pairs  电机极对数（如 7）
  */
void FOC_EKF_Init(FOC_EKF_t *ekf, float dt_sec, uint8_t pole_pairs);

/**
  * @brief  动态更新电机物理参数并重新预计算精确离散化系数（M=3 自动辨识后调用）
  * @param  ekf           EKF 对象指针
  * @param  rs_ohm        相电阻 (Ω)
  * @param  ls_h          相电感 (H)
  * @param  flux_wb       永磁磁链 (Wb)
  * @param  v_dead_phase  单相死区压降 (V)
  */
void FOC_EKF_SetMotorParams(FOC_EKF_t *ekf,
                            float rs_ohm,
                            float ls_h,
                            float flux_wb,
                            float v_dead_phase);

/**
  * @brief  复位 EKF 状态与协方差矩阵 P（可指定初始电角度帮助冷启动）
  * @param  ekf          EKF 对象指针
  * @param  init_theta   初始电角度 (rad)
  * @param  init_omega_e 初始电角速度 (rad/s)
  */
void FOC_EKF_Reset(FOC_EKF_t *ekf, float init_theta, float init_omega_e);

/**
  * @brief  20 kHz 执行一次完整的 4 阶 EKF 预测与更新步进
  * @param  ekf         EKF 对象指针
  * @param  u_ab_prev   上一拍施加给 SVPWM 的指令电压 (Ualpha, Ubeta) (V)
  * @param  i_ab_meas   本拍实测 Clark 电流 (Ialpha, Ibeta) (A)
  * @param  i_abc_meas  本拍实测三相电流 (Ia, Ib, Ic) (A)，用于三相光滑死区补偿（可为 NULL）
  */
void FOC_EKF_Update20kHz(FOC_EKF_t *ekf,
                         const FOC_AlphaBeta_t *u_ab_prev,
                         const FOC_AlphaBeta_t *i_ab_meas,
                         const FOC_ABC_t *i_abc_meas);

/**
  * @brief  影子模式精度比对：计算 EKF 估计值与编码器真值的最短环绕电角度误差 (-180° ~ +180°)
  * @param  ekf            EKF 对象指针
  * @param  enc_elec_rad   编码器实测真实电角度 [0, 2*pi) (rad)
  * @param  enc_speed_rpm  编码器实测机械转速 (RPM)
  */
void FOC_EKF_CompareWithEncoder(FOC_EKF_t *ekf, float enc_elec_rad, float enc_speed_rpm);

#ifdef __cplusplus
}
#endif

#endif /* __FOC_EKF_H */
