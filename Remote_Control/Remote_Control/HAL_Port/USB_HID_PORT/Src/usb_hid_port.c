#include "usb_hid_port.h"
#include "usbd_customhid.h"
#include <string.h>

extern USBD_HandleTypeDef hUsbDeviceFS;

/* 编译期哨兵：MX 重新生成 USB 中间件会把 EP 包长冲回 0x02，当场报错 */
#if (CUSTOM_HID_EPIN_SIZE != 0x40U) || (CUSTOM_HID_EPOUT_SIZE != 0x40U)
#error "usbd_customhid.h 被覆盖：在项目文件中的 Middlewares\ST\STM32_USB_Device_Library\Class\CustomHID\Inc\usbd_customhid.h 中的 45 以及 48 行将 CUSTOM_HID_EPIN_SIZE 与 CUSTOM_HID_EPOUT_SIZE 的值改为 0x40U）"
#endif

#define USB_HID_REPORT_LEN  64U

static uint8_t s_rx_buf[USB_HID_REPORT_LEN];
static volatile uint8_t s_rx_flag = 0;

/* 解析 ST 返回值 */
uint8_t USB_HID_Port_Send(uint8_t *buf, uint16_t len)
{
    if (len != USB_HID_REPORT_LEN)
    {
        return 0;
    }
    if (USBD_CUSTOM_HID_SendReport(&hUsbDeviceFS, buf, len) == USBD_OK)
    {
        return 1;
    }
    return 0;
}

/* 中断处理函数，仅做拷贝 + 置标志 + 回调 */
void USB_HID_Port_OnRxEvent(void)
{
    USBD_CUSTOM_HID_HandleTypeDef *hhid = (USBD_CUSTOM_HID_HandleTypeDef *)hUsbDeviceFS.pClassData;

    if (hhid == 0)
    {
        return;
    }
    memcpy(s_rx_buf, hhid->Report_buf, USB_HID_REPORT_LEN);
    s_rx_flag = 1;
    USB_HID_Port_RxCallback(s_rx_buf, USB_HID_REPORT_LEN);
}

/* 给上层的回调保留函数 */
__weak void USB_HID_Port_RxCallback(uint8_t *buf, uint16_t len)
{
    (void)buf;
    (void)len;
}

/* 主循环轮询取走收到的报告后清除标志 */
uint8_t USB_HID_Port_Read(uint8_t *buf)
{
    if (s_rx_flag == 0)
    {
        return 0;
    }
    memcpy(buf, s_rx_buf, USB_HID_REPORT_LEN);
    s_rx_flag = 0;
    return 1;
}
