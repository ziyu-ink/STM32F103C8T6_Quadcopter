#ifndef __USB_HID_PORT_H__
#define __USB_HID_PORT_H__

#include <stdint.h>

/*
 * USB_HID_PORT 模块：USB Custom HID 收发端口（HAL_Port 层）。
 * 职责：封装 ST USB 库的 HID 收发，上层访问 USB 的唯一入口。
 * 协议：64 字节定长报告（对齐旧固件 ANO 调参助手协议）。
 * 依赖：MX_USB_DEVICE_Init 须已执行；
 *       usbd_customhid.h 的 EPIN/EPOUT_SIZE 须为 0x40（.c 内有编译期哨兵）。
 * 中断：OnRxEvent 在 USB 中断上下文执行，只做拷贝 + 置标志。
 */

/**
 * @brief  发送一个 HID 报告（设备→主机）
 * @param  buf 要发送的数据
 * @param  len 长度，固定 64
 * @retval 1 成功 / 0 失败或忙
 * @note   发送失败或忙时，需在下一次主循环轮询时重试
 */
uint8_t USB_HID_Port_Send(uint8_t *buf, uint16_t len);

/**
 * @brief  收包事件入口，由 usbd_custom_hid_if.c 的 OutEvent 调用（中断上下文）
 * @param  无
 * @retval 无
 * @note   仅做拷贝 + 置标志，主循环轮询时再处理
 */
void USB_HID_Port_OnRxEvent(void);

/**
 * @brief  轮询取走收到的报告（主循环调用）
 * @param  buf 接收缓冲，至少 64 字节
 * @retval 1 取到新包 / 0 无包
 * @note   取走后标志清零，下一次 OnRxEvent 才能再次置标志
 */
uint8_t USB_HID_Port_Read(uint8_t *buf);

/**
 * @brief  收包回调，weak 默认空实现；上层定义同名函数即接管
 * @param  buf 收到的数据
 * @param  len 长度，固定 64
 * @retval 无
 * @note   仅在主循环轮询时调用，避免中断上下文执行耗时操作
 */
void USB_HID_Port_RxCallback(uint8_t *buf, uint16_t len);

#endif // __USB_HID_PORT_H__
