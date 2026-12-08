/**
  ******************************************************************************
  * @file    foc_align.h
  * @brief   增量式编码器开机自动极性辨识与电角度零偏双向对齐校准模块（20 kHz 非阻塞状态机）
  * @note    校准全流程（总耗时约 2.2 s，在 TIM1 20 kHz 中断中逐步推进，无死等阻塞）：
  *            1) LOCK_START   : 缓升 Ud 至 align_ud，在 theta = 0° 吸稳并记录起点计数
  *            2) SWEEP_FWD    : 保持 Ud，将虚拟电角度匀速从 0 -> +2*pi 拖动 1 个电周期
  *            3) CHECK_DIR    : 停稳后读取位移 diff，自动判定编码器极性 (+1/-1) 与是否堵转/断线
  *            4) SWEEP_REV    : 将虚拟电角度从 +2*pi -> 0 拖回同一磁极齿，停稳记下正向逼近零点 zero_a
  *            5) SWEEP_NEG    : 退至 -pi/2 再从负侧匀速回到 0，停稳记下负向逼近零点 zero_b
  *            6) DONE         : 对 zero_a 与 zero_b 做跨零圆周平均写入 zero_offset，抵消齿槽/静摩擦偏差，
  *                              同时清零多圈累计位置，输出电压归零，准备切入有感 FOC！
  ******************************************************************************
  */

#ifndef __FOC_ALIGN_H
#define __FOC_ALIGN_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include "foc_encoder.h"
#include "foc_park.h"
#include "foc_pwm.h"

/* 默认对齐校准参数（适配 4006 KV380 + EG2104 硬件） */
#define FOC_ALIGN_DEFAULT_UD_V          (0.80f)     /* 对齐锁定 d 轴电压 (V)，需大于 EG2104 死区压降 */
#define FOC_ALIGN_MAX_UD_V              (1.50f)     /* 对齐电压安全硬上限 (V) */
#define FOC_ALIGN_MIN_MOVE_RATIO        (0.35f)     /* 判极性最小有效位移比例（实测位移 < 35% 理论值则判故障） */

/**
  * @brief  自动校准状态机状态枚举
  */
typedef enum
{
    FOC_ALIGN_IDLE = 0,         /* 未启动 */
    FOC_ALIGN_LOCK_START,       /* 阶段 1：0° 缓升电压吸稳起点 */
    FOC_ALIGN_SWEEP_FWD,        /* 阶段 2：0 -> +2*pi 匀速正向拖动 1 个电周期 */
    FOC_ALIGN_CHECK_DIR,        /* 阶段 3：停稳并自动判极性 (+1/-1) 与断线检测 */
    FOC_ALIGN_SWEEP_REV,        /* 阶段 4：+2*pi -> 0 拖回原磁极齿 */
    FOC_ALIGN_SETTLE_POS,       /* 阶段 5：停稳记录正向逼近零点 zero_a */
    FOC_ALIGN_SWEEP_NEG_OUT,    /* 阶段 6：0 -> -pi/2 略微反转 */
    FOC_ALIGN_SWEEP_NEG_BACK,   /* 阶段 7：-pi/2 -> 0 从负侧回到 0° */
    FOC_ALIGN_SETTLE_NEG,       /* 阶段 8：停稳记录负向逼近零点 zero_b 并计算圆周平均 */
    FOC_ALIGN_DONE,             /* 校准成功完成（可直接切入有感 FOC） */
    FOC_ALIGN_ERROR             /* 校准失败（编码器无信号/电机堵转/未上电） */
} FOC_AlignState_t;

/**
  * @brief  校准失败原因码
  */
typedef enum
{
    FOC_ALIGN_ERR_NONE = 0,
    FOC_ALIGN_ERR_NO_MOVEMENT,  /* 拖动 1 个电周期后编码器几乎无变化（断线/堵转/电压不足） */
    FOC_ALIGN_ERR_PARAM         /* 参数无效 */
} FOC_AlignError_t;

/**
  * @brief  自动校准对象结构体
  */
typedef struct
{
    /* --- 配置与状态 --- */
    FOC_AlignState_t state;             /* 当前状态机阶段 */
    FOC_AlignError_t error_code;        /* 失败原因码 */
    float            align_ud_v;        /* 对齐 d 轴目标电压 (V) */
    uint32_t         tick_in_state;     /* 当前阶段已运行的 20 kHz 节拍计数 */

    /* --- 实时输出给 InvPark 的电压与虚拟电角度 --- */
    float            out_ud_v;          /* 当前应施加的 Ud (V) */
    float            out_uq_v;          /* 当前应施加的 Uq (恒为 0V) */
    float            out_theta_rad;     /* 当前应施加的虚拟电角度 (rad) */

    /* --- 过程观测与最终标定结果 --- */
    int64_t          start_total_cnt;   /* 起点累计脉冲 */
    int32_t          sweep_moved_cnt;   /* 拖动 1 个电周期实测脉冲位移（理论约 ±585） */
    FOC_EncDir_t     detected_dir;      /* 自动辨识出的编码器极性 */
    int32_t          zero_from_pos;     /* 正向逼近 0° 测得机械计数 */
    int32_t          zero_from_neg;     /* 负向逼近 0° 测得机械计数 */
    int32_t          final_zero_offset; /* 最终写入编码器的双向平均零偏 (0 ~ 4095) */
} FOC_Align_t;

/**
  * @brief  初始化自动校准模块
  * @param  align       校准对象指针
  * @param  align_ud_v  对齐锁定 d 轴电压 (V)（推荐 FOC_ALIGN_DEFAULT_UD_V = 0.80f）
  */
void FOC_Align_Init(FOC_Align_t *align, float align_ud_v);

/**
  * @brief  启动一次完整的自动极性 + 零偏校准流程
  * @param  align  校准对象指针
  * @param  enc    待校准的编码器对象指针
  */
void FOC_Align_Start(FOC_Align_t *align, FOC_Encoder_t *enc);

/**
  * @brief  在 20 kHz FOC 中断中步进执行校准状态机
  * @note   每次调用会更新 out_ud_v / out_uq_v / out_theta_rad；
  *         返回 FOC_ALIGN_DONE 后，enc->dir 与 enc->zero_offset 已自动写入完成
  * @param  align  校准对象指针
  * @param  enc    编码器对象指针（调用本函数前请先执行 FOC_Encoder_Update(enc)）
  * @param  u_dq   输出给逆 Park 的目标 (Ud, Uq)
  * @param  theta  输出给逆 Park 的指令电角度 (rad)
  * @retval 当前校准状态（FOC_ALIGN_DONE 表示已完成，FOC_ALIGN_ERROR 表示失败）
  */
FOC_AlignState_t FOC_Align_Step20kHz(FOC_Align_t *align,
                                     FOC_Encoder_t *enc,
                                     FOC_DQ_t *u_dq,
                                     float *theta);

/**
  * @brief  查询是否已校准完成
  */
__STATIC_INLINE uint8_t FOC_Align_IsDone(const FOC_Align_t *align)
{
    return ((align != NULL) && (align->state == FOC_ALIGN_DONE)) ? 1U : 0U;
}

/**
  * @brief  查询是否校准失败
  */
__STATIC_INLINE uint8_t FOC_Align_HasError(const FOC_Align_t *align)
{
    return ((align != NULL) && (align->state == FOC_ALIGN_ERROR)) ? 1U : 0U;
}

#ifdef __cplusplus
}
#endif

#endif /* __FOC_ALIGN_H */
