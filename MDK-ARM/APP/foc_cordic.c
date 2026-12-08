/**
  ******************************************************************************
  * @file    foc_cordic.c
  * @brief   STM32G431 硬件 CORDIC 三角函数加速实现（单写双读 Q1.31 模式）
  ******************************************************************************
  */

#include "foc_cordic.h"

/* Q1.31 转换比例常量 */
#define FOC_Q31_SCALE         (2147483648.0f)              /* 2^31: 将 [-1.0, 1.0) 映射至 Q1.31 [-2^31, 2^31-1] */
#define FOC_Q31_TO_FLOAT      (4.6566128730773926e-10f)    /* 2^-31: 将 Q1.31 输出还原为 [-1.0, 1.0) 浮点数 */

/**
  * @brief  将任意弧度电角度归一化到 [-pi, pi) 并转为 CORDIC 所需的 Q1.31 格式
  * @note   换算流程：任意弧度 -> 归一化到 [-pi, pi) -> 除以 pi 得到 [-1, 1) -> 乘以 2^31 得 Q1.31
  *         对应关系（物理弧度 -> 除以 pi 后的归一化值 -> Q1.31 十六进制补码）：
  *           -pi -> -1.0         -> 0x80000000 (-2147483648)
  *             0 ->  0.0         -> 0x00000000 (          0)
  *           +pi -> +1.0 - 2^-31 -> 0x7FFFFFFF (+2147483647)
  */
__STATIC_INLINE int32_t FOC_RadToQ31(float theta_rad)
{
    /* 第 1 步：去掉整圈数，将任意弧度先折叠到 (-2pi, 2pi)
     *   例如 3.25 圈去掉 3 圈余 +0.25 圈；-3.25 圈向零截断去掉 -3 圈余 -0.25 圈
     *   因此减去整圈后 theta 的范围是 (-2pi, 2pi)
     */
    int32_t turns = (int32_t)(theta_rad * FOC_INV_TWO_PI);         // 弧度/2π 数据变为圈数，取整得到已经旋转的整数圈
    float theta = theta_rad - ((float)turns * FOC_TWO_PI);         // 圈数减去整数圈得到小数圈属于 (-1,1)，一圈是2pi，所以此时范围为(-2pi, 2pi)

    /* 将 (-2pi, 2pi) 严格折叠到 [-pi, pi)（左闭右开，实现对称化）
     *   -2π ─────────────── -π ─────────────── 0 ─────────────── π ─────────────── 2π
     *                        │◄────────── 已经在 [-π, π) ────────►│
     *     │◄──── 需要 +2π ────►│                                    │◄──── 需要 -2π ────►│
     */
    if (theta >= FOC_PI)
    {
        theta -= FOC_TWO_PI;
    }
    else if (theta < -FOC_PI)
    {
        theta += FOC_TWO_PI;
    }

    /* 第 2 步：除以 pi，得到 [-1.0, 1.0)
     *   注：乘倒数 FOC_INV_PI 等价于 theta / pi，在 Cortex-M4F 上只需 1 周期（除法需 14 周期）
     */
    float norm_pi = theta * FOC_INV_PI;

    /* 边界防溢出保护：避免浮点舍入导致 norm_pi 恰好为 +1.0f，乘 2^31 后超出 int32_t 正上限 */
    if (norm_pi >= 1.0f)
    {
        norm_pi -= 2.0f;
    }
    else if (norm_pi < -1.0f)
    {
        norm_pi += 2.0f;
    }

    /* 第 3 步：乘以 2^31，转化为 Q1.31 有符号定点数写入 CORDIC */
    return (int32_t)(norm_pi * FOC_Q31_SCALE);
}

/**
  * @brief  初始化 STM32G431 硬件 CORDIC 协处理器
  */
void FOC_CORDIC_Init(void)
{
    /* 1. 使能 CORDIC 外设时钟并执行一次复位，确保第二参数 ARG2 (模长 m) 复位为默认 0x7FFFFFFF (1.0) */
    __HAL_RCC_CORDIC_CLK_ENABLE();
    __HAL_RCC_CORDIC_FORCE_RESET();
    __HAL_RCC_CORDIC_RELEASE_RESET();

    /* 2. 配置 CORDIC：
     *    - 功能：COSINE（主输出 cos(theta)，次输出 sin(theta)，一次运算同时得出两个结果）
     *    - 精度：6 个时钟周期（170 MHz 下约 35 ns，有效精度约 20 bit / 误差 < 1e-6，满足 FOC 要求）
     *    - 写次数：1 次 32-bit 写入（仅写角度，模长固定复用默认 1.0）
     *    - 读次数：2 次 32-bit 读取（第 1 次读 cos，第 2 次读 sin）
     *    - 位宽：输入输出均为 32-bit Q1.31 格式
     */
    LL_CORDIC_Config(CORDIC,
                     LL_CORDIC_FUNCTION_COSINE,
                     LL_CORDIC_PRECISION_6CYCLES,
                     LL_CORDIC_SCALE_0,
                     LL_CORDIC_NBWRITE_1,
                     LL_CORDIC_NBREAD_2,
                     LL_CORDIC_INSIZE_32BITS,
                     LL_CORDIC_OUTSIZE_32BITS);
}

/**
  * @brief  拆步非阻塞第 1 步：写入角度并触发硬件 CORDIC 运算
  */
void FOC_CORDIC_SinCos_Start(float theta_rad)
{
    int32_t angle_q31 = FOC_RadToQ31(theta_rad);         // 将弧度转化为 Q1.31 数据，准备进行 CORDIC 计算

    /* 写入 Q1.31 角度，硬件立即启动 CORDIC 迭代 */
    LL_CORDIC_WriteData(CORDIC, (uint32_t)angle_q31);
}

/**
  * @brief  拆步非阻塞第 2 步：读取硬件 CORDIC 计算结果（cos 与 sin）
  */
void FOC_CORDIC_SinCos_Read(FOC_SinCos_t *out)
{
    int32_t cos_q31;
    int32_t sin_q31;

    /* 若此前 CPU 已并行执行其他运算超过 6 周期，RRDY 早已置 1，此处直接通过零等待 */
    while (LL_CORDIC_IsActiveFlag_RRDY(CORDIC) == 0U)
    {
    }

    /* 按顺序读取：第 1 个为 cos(theta)，第 2 个为 sin(theta) */
    cos_q31 = (int32_t)LL_CORDIC_ReadData(CORDIC);
    sin_q31 = (int32_t)LL_CORDIC_ReadData(CORDIC);

    out->cos_val = (float)cos_q31 * FOC_Q31_TO_FLOAT;
    out->sin_val = (float)sin_q31 * FOC_Q31_TO_FLOAT;
}

/**
  * @brief  硬件 CORDIC 同步计算 sin(theta) 与 cos(theta)（一站式封装）
  */
void FOC_CORDIC_SinCos(float theta_rad, FOC_SinCos_t *out)
{
    FOC_CORDIC_SinCos_Start(theta_rad);
    FOC_CORDIC_SinCos_Read(out);
}
