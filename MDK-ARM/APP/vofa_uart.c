/**
  ******************************************************************************
  * @file    vofa_uart.c
  * @brief   VOFA+ JustFloat 波形发送 + USART1 低优先级 RXNE 环形缓冲与控件指令解析实现
  ******************************************************************************
  */

#include "vofa_uart.h"
#include <string.h>
#include <stdlib.h>

#define VOFA_RX_RING_MASK   (VOFA_RX_RING_SIZE - 1U)

/* JustFloat 协议固定帧尾（小端 0x7F800000，对应 IEEE-754 +Inf） */
static const uint8_t s_vofa_tail[4] = { 0x00U, 0x00U, 0x80U, 0x7FU };

/* 绑定的 HAL 串口句柄 */
static UART_HandleTypeDef *s_vofa_huart = NULL;

/* 发送缓冲区（4 字节对齐，兼容 DMA） */
static uint8_t s_vofa_tx_buf[(VOFA_MAX_CHANNELS * 4U) + 4U] __attribute__((aligned(4)));

/* 接收无锁单生产/单消费环形缓冲区（ISR 写 head，主循环读 tail） */
static uint8_t           s_rx_ring[VOFA_RX_RING_SIZE];
static volatile uint16_t s_rx_head = 0U;
static volatile uint16_t s_rx_tail = 0U;

/* 主循环行拼装缓冲 */
static char              s_line_buf[VOFA_RX_LINE_MAX_LEN];
static uint8_t           s_line_len = 0U;

/* 全局接收调试观测结构体（Keil Watch 直接观察 g_vofa_rx_dbg） */
VOFA_RxDebug_t           g_vofa_rx_dbg;

/**
  * @brief  初始化 VOFA+ 串口模块
  */
void VOFA_Init(UART_HandleTypeDef *huart)
{
    s_vofa_huart = huart;
    s_rx_head    = 0U;
    s_rx_tail    = 0U;
    s_line_len   = 0U;
    memset(&g_vofa_rx_dbg, 0, sizeof(g_vofa_rx_dbg));
}

/**
  * @brief  开启 USART RXNE 接收中断（优先级 2，低于 TIM1=0 / ADC2=1，零干扰 FOC）
  */
void VOFA_Rx_EnableIT(void)
{
    if ((s_vofa_huart == NULL) || (s_vofa_huart->Instance == NULL))
    {
        return;
    }

    /* 清除可能残留的错误与接收标志 */
    s_vofa_huart->Instance->ICR = (USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_PECF);
    while ((s_vofa_huart->Instance->ISR & USART_ISR_RXNE) != 0UL)
    {
        (void)s_vofa_huart->Instance->RDR;
    }

    /* 仅开启 RXNE 中断（不开启 TXE/TC 中断，与阻塞 HAL_UART_Transmit 零冲突） */
    SET_BIT(s_vofa_huart->Instance->CR1, USART_CR1_RXNEIE);

    if (s_vofa_huart->Instance == USART1)
    {
        HAL_NVIC_SetPriority(USART1_IRQn, 2, 0);
        HAL_NVIC_EnableIRQ(USART1_IRQn);
    }
}

/**
  * @brief  USART 接收中断处理（直接读 RDR 压入环形缓冲区，耗时约 0.2 us）
  */
void VOFA_Rx_IRQHandler(void)
{
    USART_TypeDef *usart;
    uint32_t       isr;

    if ((s_vofa_huart == NULL) || (s_vofa_huart->Instance == NULL))
    {
        return;
    }

    usart = s_vofa_huart->Instance;
    isr   = usart->ISR;
    g_vofa_rx_dbg.rx_irq_cnt++;

    /* 清除过载/帧错/噪声/校验错误标志；若发生错误则压入取消符 0x18 丢弃该残缺帧，杜绝 "391" 错解析为 "31" */
    if ((isr & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE | USART_ISR_PE)) != 0UL)
    {
        uint16_t next_head = (uint16_t)((s_rx_head + 1U) & VOFA_RX_RING_MASK);
        g_vofa_rx_dbg.rx_err_cnt++;
        usart->ICR = (USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_PECF);
        if (next_head != s_rx_tail)
        {
            s_rx_ring[s_rx_head] = 0x18U; /* ASCII CAN: 通知主循环丢弃当前残缺行 */
            s_rx_head            = next_head;
        }
    }

    /* 读空接收数据寄存器并入环 */
    while ((usart->ISR & USART_ISR_RXNE) != 0UL)
    {
        uint8_t  byte      = (uint8_t)(usart->RDR & 0xFFUL);
        uint16_t next_head = (uint16_t)((s_rx_head + 1U) & VOFA_RX_RING_MASK);

        g_vofa_rx_dbg.rx_recent[g_vofa_rx_dbg.rx_byte_cnt & 31U] = (char)byte;
        g_vofa_rx_dbg.rx_byte_cnt++;

        if (next_head != s_rx_tail)
        {
            s_rx_ring[s_rx_head] = byte;
            s_rx_head            = next_head;
        }
    }
}

/**
  * @brief  内部辅助：解析单行 "<KEY>=<FLOAT>" 指令（兼容空格及误带方括号）
  */
static uint8_t VOFA_ParseLine(const char *line, VOFA_Cmd_t *cmd)
{
    const char *p = line;
    char        key;
    char       *endptr = NULL;
    float       val;

    /* 跳过前导空白与可能残留的 '[' / ']' */
    while ((*p == ' ') || (*p == '\t') || (*p == '[') || (*p == ']'))
    {
        p++;
    }

    if (*p == '\0')
    {
        return 0U;
    }

    /* 取命令字母并统一转大写 */
    key = *p;
    if ((key >= 'a') && (key <= 'z'))
    {
        key = (char)(key - ('a' - 'A'));
    }

    /* 允许所有 A~Z 文本指令键（如 C/S/P/M/E/D/Q/R/K），由上层 FOC_AppHandleVofaCmd 路由 */
    if ((key < 'A') || (key > 'Z'))
    {
        return 0U;
    }

    p++;
    while ((*p == ' ') || (*p == '\t'))
    {
        p++;
    }

    /* 紧随分隔符 '=' 或 ':' */
    if ((*p != '=') && (*p != ':'))
    {
        return 0U;
    }
    p++;

    /* 解析浮点数值 */
    val = strtof(p, &endptr);
    if (endptr == p)
    {
        return 0U;
    }

    cmd->key   = key;
    cmd->value = val;
    return 1U;
}

/**
  * @brief  在主循环中轮询解析环形缓冲区中的 VOFA+ 命令
  */
uint8_t VOFA_Cmd_Poll(VOFA_Cmd_t *cmd)
{
    if (cmd == NULL)
    {
        return 0U;
    }

    while (s_rx_tail != s_rx_head)
    {
        char ch = (char)s_rx_ring[s_rx_tail];
        s_rx_tail = (uint16_t)((s_rx_tail + 1U) & VOFA_RX_RING_MASK);

        /* 遇到错误取消符 0x18，立即丢弃当前可能残缺的行 */
        if (ch == 0x18)
        {
            s_line_len = 0U;
            continue;
        }

        /* 遇到 \r 或 \n 结束当前行并尝试解析 */
        if ((ch == '\r') || (ch == '\n'))
        {
            if (s_line_len > 0U)
            {
                s_line_buf[s_line_len] = '\0';
                strncpy(g_vofa_rx_dbg.last_line, s_line_buf, sizeof(g_vofa_rx_dbg.last_line) - 1U);
                g_vofa_rx_dbg.last_line[sizeof(g_vofa_rx_dbg.last_line) - 1U] = '\0';
                s_line_len             = 0U;
                if (VOFA_ParseLine(s_line_buf, cmd) != 0U)
                {
                    g_vofa_rx_dbg.cmd_ok_cnt++;
                    g_vofa_rx_dbg.last_key   = cmd->key;
                    g_vofa_rx_dbg.last_value = cmd->value;
                    return 1U;
                }
            }
        }
        else if ((ch == '[') || (ch == ']'))
        {
            /* 忽略 VOFA+ 控件中可能误写的 [\n] 方括号字符 */
            continue;
        }
        else
        {
            if (s_line_len < (VOFA_RX_LINE_MAX_LEN - 1U))
            {
                s_line_buf[s_line_len++] = ch;
            }
            else
            {
                /* 异常超长行丢弃防溢出 */
                s_line_len = 0U;
            }
        }
    }

    return 0U;
}

/**
  * @brief  按 JustFloat 协议打包并发送多通道浮点数据
  */
uint8_t VOFA_JustFloat_Send(const float *channels, uint8_t ch_count)
{
    uint16_t payload_bytes;
    uint16_t frame_bytes;

    if ((s_vofa_huart == NULL) || (channels == NULL) ||
        (ch_count == 0U) || (ch_count > VOFA_MAX_CHANNELS))
    {
        return 0U;
    }

    if (s_vofa_huart->hdmatx != NULL)
    {
        if (s_vofa_huart->gState != HAL_UART_STATE_READY)
        {
            return 0U;
        }
    }

    payload_bytes = (uint16_t)ch_count * 4U;
    frame_bytes   = payload_bytes + 4U;

    memcpy(&s_vofa_tx_buf[0], channels, payload_bytes);
    memcpy(&s_vofa_tx_buf[payload_bytes], s_vofa_tail, 4U);

    if (s_vofa_huart->hdmatx != NULL)
    {
        return (HAL_UART_Transmit_DMA(s_vofa_huart, s_vofa_tx_buf, frame_bytes) == HAL_OK) ? 1U : 0U;
    }
    else
    {
        return (HAL_UART_Transmit(s_vofa_huart, s_vofa_tx_buf, frame_bytes, VOFA_TX_TIMEOUT_MS) == HAL_OK) ? 1U : 0U;
    }
}

uint8_t VOFA_JustFloat_Send1(float ch0)
{
    return VOFA_JustFloat_Send(&ch0, 1U);
}

uint8_t VOFA_JustFloat_Send2(float ch0, float ch1)
{
    float buf[2] = { ch0, ch1 };
    return VOFA_JustFloat_Send(buf, 2U);
}

uint8_t VOFA_JustFloat_Send3(float ch0, float ch1, float ch2)
{
    float buf[3] = { ch0, ch1, ch2 };
    return VOFA_JustFloat_Send(buf, 3U);
}

uint8_t VOFA_JustFloat_Send4(float ch0, float ch1, float ch2, float ch3)
{
    float buf[4] = { ch0, ch1, ch2, ch3 };
    return VOFA_JustFloat_Send(buf, 4U);
}

uint8_t VOFA_JustFloat_Send6(float ch0, float ch1, float ch2, float ch3, float ch4, float ch5)
{
    float buf[6] = { ch0, ch1, ch2, ch3, ch4, ch5 };
    return VOFA_JustFloat_Send(buf, 6U);
}
