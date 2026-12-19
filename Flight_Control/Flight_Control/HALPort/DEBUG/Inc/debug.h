#ifndef __DEBUG_H__
#define __DEBUG_H__

/*
 * Debug 模块：将 printf 输出重定向到 UART2（覆盖 newlib 的 _write 系统调用）。（HALPort 层,提供调试输出接口）
 * 用途：全工程统一调试输出；数据拷进发送环形缓冲后由 USART2 中断在后台发送，
 *       主循环不再等串口发完；缓冲满时丢弃多出的字节。
 * 注意：浮点打印需在根目录的 CMakeLists.txt 最后加 
 * target_link_options( ${CMAKE_PROJECT_NAME} PRIVATE
 * -u _printf_float
 * );
    int32_t 用 %ld 强转 (long)。
 */

/**
 * @brief  初始化调试串口发送（打开 USART2 中断）
 * @param  无
 * @retval 无
 * @note   必须在 MX_USART2_UART_Init 之后、第一次 printf 之前调用
 */
void Debug_Init(void);

#endif // __DEBUG_H__
