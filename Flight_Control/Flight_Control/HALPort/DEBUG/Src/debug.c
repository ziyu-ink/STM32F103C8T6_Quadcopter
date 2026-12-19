#include "debug.h"
#include "usart.h" // 提供 huart2（USART2，调试串口）
#include <stdint.h>
#include <stdio.h> // 使用 printf 函数，用于打印调试信息
#include <unistd.h> // 包含 POSIX/UNIX 标准系统调用头文件，声明 read、write、sbrk 等函数，在嵌入式 newlib 中常用于配合 printf 重定向到串口

/* 发送环形缓冲：printf 只往环形缓冲里拷数据，串口中断在后台逐字节发送，主循环不再等串口发完。
   115200 波特率下 210 字节要 18ms，阻塞发送会把 2ms 节拍卡死。 */
// DEBUG_TX_BUF_SIZE：环形缓冲字节数（2 的幂，取模用位与）
#define DEBUG_TX_BUF_SIZE 512U

static uint8_t s_tx_buf[DEBUG_TX_BUF_SIZE]; // s_tx_buf：发送环形缓冲区
static volatile uint16_t s_tx_head = 0U; // s_tx_head：环形写指针（主循环写）
static volatile uint16_t s_tx_tail = 0U; // s_tx_tail：环形读指针（中断发送位置）
static volatile uint16_t s_tx_chunk = 0U; // s_tx_chunk：本次中断发送的字节数
static volatile uint8_t s_tx_busy = 0U; // s_tx_busy：1=中断发送进行中

/* Debug_Tx_Start：把环形缓冲里当前可连续发送的一段交给 USART2 中断发送，无入参无返回 */
static void Debug_Tx_Start(void)
{
    uint16_t tail = s_tx_tail; // tail：当前发送位置
    uint16_t head = s_tx_head; // head：当前写入位置
    uint16_t len = 0U; // len：本次可连续发送的字节数

    if (s_tx_busy || (tail == head))
    {
        return;
    }
    if (tail < head)
    {
        len = (uint16_t)(head - tail);
    }
    else
    {
        len = (uint16_t)(DEBUG_TX_BUF_SIZE - tail); /* 到缓冲末尾，下一段回到 0 再续 */
    }

    s_tx_chunk = len;
    s_tx_busy = 1U;
    if (HAL_UART_Transmit_IT(&huart2, &s_tx_buf[tail], len) != HAL_OK)
    {
        s_tx_busy = 0U; /* 启动失败：等下一次 _write 再试 */
    }
}

/* Debug_Init：打开 USART2 中断，无入参无返回 */
void Debug_Init(void)
{
    HAL_NVIC_SetPriority(USART2_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(USART2_IRQn);
    Debug_Tx_Start(); /* 初始化前若有积压数据，这里接着发 */
}

/* USART2_IRQHandler：USART2 发送中断入口 */
void USART2_IRQHandler(void)
{
    HAL_UART_IRQHandler(&huart2);
}

/* HAL_UART_TxCpltCallback：USART2 一段发送完成，推进读指针并接着发下一段 */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2)
    {
        s_tx_tail = (uint16_t)((s_tx_tail + s_tx_chunk) % DEBUG_TX_BUF_SIZE);
        s_tx_chunk = 0U;
        s_tx_busy = 0U;
        Debug_Tx_Start();
    }
}

/**
 * @brief  重定向 printf 到 UART2 
 * @param  file	文件描述符。printf 走 stdout，固定是 1（STDOUT_FILENO）
 * @param  ptr	待输出数据的缓冲区首地址（由 printf 的格式化结果填入）
 * @param  len	本次要输出的字节数
 * @retval 成功：返回实际写入的字节数，这里是 len
 * @retval 失败：返回 -1，并设置 errno
 * @note   printf 本身不可重入、耗时长、可能动态分配。中断里应避免。
 *         数据拷进环形缓冲后立即返回，由 USART2 中断在后台发送；缓冲满时丢弃多出的字节。
 */
int _write(int file, char *ptr, int len)
{
    uint16_t i = 0U; // i：拷贝下标

    (void)file; // 把参数“用掉”，告诉编译器 “我知道这个参数没用到，别警告”。因为串口输出不区分 fd（stdout/stderr 都走同一个 UART），所以 file 被忽略。写成 (void)file; 比删掉参数更安全——签名必须保持和 newlib 声明一致，不能改参数列表。

    if (len <= 0)
    {
        return 0;
    }

    for (i = 0U; i < (uint16_t)len; i++)
    {
        uint16_t next = (uint16_t)((s_tx_head + 1U) % DEBUG_TX_BUF_SIZE); // next：写入后位置
        if (next == s_tx_tail)
        {
            break; /* 环形缓冲满：丢弃剩余字节 */
        }
        s_tx_buf[s_tx_head] = (uint8_t)ptr[i];
        s_tx_head = next;
    }
    Debug_Tx_Start();

    return len;
}
