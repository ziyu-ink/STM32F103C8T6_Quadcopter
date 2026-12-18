#ifndef __USB_HID_H__
#define __USB_HID_H__

#include <stdint.h>

/*
 * USB_HID 模块：HID 字节流收发（Driver 层）。
 * 职责：发送侧环形缓冲攒字节，满 63 立即组帧 / 不满等 5 拍组短帧；
 *       接收侧拆掉帧头，只把有效载荷交给上层。
 * 帧格式：byte0=有效长度(<=63)，byte1..63=载荷，不足补 0（对齐 ANO 调参助手）。
 * 用法：主循环每 2ms 调 USB_HID_Task；发数据调 AddData，收数据调 Read。
 * 注意：本模块只运字节，不管任何协议。
 */

/**
 * @brief  添加数据到 USB_HID 发送缓冲区
 * @param  data 待发送数据指针
 * @param  len 待发送数据长度（字节）
 * @retval 无
 * @note   无
 */
void USB_HID_Add_Data(const uint8_t *data, uint8_t len);

/**
 * @brief  执行 USB_HID 收发任务
 * @param  无
 * @retval 无
 * @note   无
 */
void USB_HID_Task(void);

/**
 * @brief  从接收缓冲区读取数据
 * @param  buf 用于存储读取数据的缓冲区指针
 * @retval 返回实际读取的数据长度（字节）
 * @note   无
 */
uint8_t USB_HID_Read(uint8_t *buf);

#endif // __USB_HID_H__
