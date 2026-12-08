/**
  ******************************************************************************
  * @file    vofa_uart.h
  * @brief   VOFA+ 上位机双向通信模块：JustFloat 高频波形发送 + 控件文本命令中断接收解析
  * @note    1) 发送协议 (JustFloat 小端字节流)：
  *               [float ch0][float ch1]...[float chN-1][0x00, 0x00, 0x80, 0x7F]
  *          2) 接收协议 (VOFA+ 控件文本指令，以 \r 或 \n 结尾)：
  *               - C=<float> : 目标电流 Iq_ref (A)，例如 C=0.50000\r\n
  *               - S=<float> : 目标转速 (RPM)，例如 S=500.0\r\n
  *               - P=<float> : 目标位置 (deg)，例如 P=360.0\r\n
  *               - M=<int>   : 模式选择 (0=电流环, 1=速度环, 2=位置环, 其他=待机急停)，例如 M=1\r\n
  *             兼容 \r\n、\n 以及误带方括号的 \r[\n]，并采用低优先级 RXNE 环形缓冲区防止 1.152Mbps 丢包
  ******************************************************************************
  */

#ifndef __VOFA_UART_H
#define __VOFA_UART_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

/* 最大支持的波形通道数 */
#define VOFA_MAX_CHANNELS       (12U)

/* 阻塞发送超时时间（ms），仅在未开启 UART TX DMA 时生效 */
#define VOFA_TX_TIMEOUT_MS      (10U)

/* 串口中断接收环形缓冲区大小（必须为 2 的整数次幂） */
#define VOFA_RX_RING_SIZE       (128U)
#define VOFA_RX_LINE_MAX_LEN    (48U)

/**
  * @brief  解析后的 VOFA+ 控件命令结构体
  */
typedef struct
{
    char  key;      /* 大写命令键名：'C' / 'S' / 'P' / 'M' */
    float value;    /* 数值参数 */
} VOFA_Cmd_t;

/**
  * @brief  VOFA+ 串口接收调试观测结构体（直接添加到 Keil Watch 窗口即可一键排查！）
  */
typedef struct
{
    volatile uint32_t rx_irq_cnt;               /* 进入 USART1_IRQHandler 的总次数 */
    volatile uint32_t rx_byte_cnt;              /* 收到的总字节数（>0 说明硬件与上位机发送正常） */
    volatile uint32_t rx_err_cnt;               /* 硬件 ORE/FE/NE 串口错误计数（开 8 字节 FIFO 后应恒为 0） */
    volatile uint32_t cmd_ok_cnt;               /* 成功解析的有效指令数 */
    volatile char     rx_recent[32];            /* 最近收到的原始字节循环快照（ASCII 直观可见） */
    char              last_line[32];            /* 最近一次收到的一整行原始文本 */
    char              last_key;                 /* 最近一次解析成功的命令键 ('C'/'S'/'P'/'M') */
    float             last_value;               /* 最近一次解析成功的数值 */
} VOFA_RxDebug_t;

/* 导出全局接收调试结构体，方便直接拖进 Keil Watch 窗口观察 */
extern VOFA_RxDebug_t g_vofa_rx_dbg;

/**
  * @brief  初始化 VOFA+ 串口模块，绑定 HAL UART 句柄
  * @param  huart  目标串口句柄指针（如 &huart1）
  */
void VOFA_Init(UART_HandleTypeDef *huart);

/**
  * @brief  开启串口 RXNE 接收中断（优先级 2，严格低于 TIM1=0 与 ADC2=1，零影响 20 kHz FOC）
  */
void VOFA_Rx_EnableIT(void);

/**
  * @brief  USART 接收中断底层处理函数（在 stm32g4xx_it.c 的 USART1_IRQHandler 中调用）
  * @note   直接操作 RDR/ISR/ICR 寄存器入环形缓冲区，不与阻塞发送 HAL_UART_Transmit 冲突
  */
void VOFA_Rx_IRQHandler(void);

/**
  * @brief  在主循环中轮询解析环形缓冲区中的 VOFA+ 文本命令
  * @param  cmd  输出解析成功的命令结构体指针
  * @retval 1: 解析到一条完整有效命令；0: 暂无完整命令
  */
uint8_t VOFA_Cmd_Poll(VOFA_Cmd_t *cmd);

/**
  * @brief  按 VOFA+ JustFloat 协议发送任意数量浮点通道（1 ~ VOFA_MAX_CHANNELS）
  */
uint8_t VOFA_JustFloat_Send(const float *channels, uint8_t ch_count);

/* 常用通道数快捷发送接口 */
uint8_t VOFA_JustFloat_Send1(float ch0);
uint8_t VOFA_JustFloat_Send2(float ch0, float ch1);
uint8_t VOFA_JustFloat_Send3(float ch0, float ch1, float ch2);
uint8_t VOFA_JustFloat_Send4(float ch0, float ch1, float ch2, float ch3);
uint8_t VOFA_JustFloat_Send6(float ch0, float ch1, float ch2, float ch3, float ch4, float ch5);

#ifdef __cplusplus
}
#endif

#endif /* __VOFA_UART_H */
