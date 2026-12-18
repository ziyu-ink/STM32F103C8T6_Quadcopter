#include "usb_hid.h"
#include "usb_hid_port.h"
#include <stdint.h>

#define HID_FRAME_SIZE 64 // HID 报告定长
#define HID_PAYLOAD_MAX 63 // 帧头占 1 字节，载荷最多 63
#define HID_BUF_SIZE 256 // 环形缓冲容量
#define HID_SEND_TIMEOUT 5 // 不足一帧时等待的拍数（2ms/拍 → 最多 10ms）

static uint8_t s_tx_buf[HID_BUF_SIZE]; // 发送环形缓冲（传送带）
static uint8_t s_tx_begin = 0; // 待发送位置（打包工取货口）
static uint8_t s_tx_end = 0; // 写入位置（上层倒货口）

static uint8_t s_rx_payload[HID_PAYLOAD_MAX]; // 收到的载荷
static uint8_t s_rx_len = 0; // 载荷长度
static uint8_t s_rx_flag = 0; // 有货标志

static uint8_t s_timeout = 0; // 短帧等待计数

/* USB_HID_Add_Data：添加数据到 USB_HID 发送缓冲区 */
void USB_HID_Add_Data(const uint8_t *data,uint8_t len)
{
    uint8_t used = s_tx_end - s_tx_begin; // 已使用的字节数
    uint8_t free_space = HID_BUF_SIZE - 1 - used; // 可用空间

    if (len > free_space)
    {
        return; // 空间不足，丢弃数据(硬写会踩掉未发的数据)
    }
    for (uint8_t i = 0; i < len; i++)
    {
        s_tx_buf[s_tx_end++] = data[i];
    }
}

/* USB_HID_Task：USB_HID 收发任务函数 */
void USB_HID_Task(void)
{
    /* 发送侧：环形缓冲攒字节，满 63 立即组帧 / 不满等 5 拍组短帧 */
    uint8_t pending = s_tx_end - s_tx_begin; // 待发送字节数

    if (pending >= HID_PAYLOAD_MAX) // 满 63 字节，立即组帧
    {
        s_timeout = 0; // 重置短帧等待计数
        uint8_t frame[HID_FRAME_SIZE] = {0};
        frame[0] = HID_PAYLOAD_MAX; // 帧头：有效载荷长度
        for (uint8_t i = 0; i < HID_PAYLOAD_MAX; i++)
        {
            frame[i + 1] = s_tx_buf[s_tx_begin++]; // 取出 63 字节
        }
        USB_HID_Port_Send(frame, HID_FRAME_SIZE); // 发送 HID 帧
    }
    else if (pending > 0) // 不满 63 字节，等 5 拍组短帧
    {
        if (++s_timeout >= HID_SEND_TIMEOUT)
        {
            s_timeout = 0; // 重置短帧等待计数
            uint8_t frame[HID_FRAME_SIZE] = {0}; // 先清零，这样子剩下的字节就自动补 0
            frame[0] = pending; // 帧头：有效载荷长度
            for (uint8_t i = 0; i < pending; i++)
            {
                frame[i + 1] = s_tx_buf[s_tx_begin++]; // 取出剩余字节
            }
            USB_HID_Port_Send(frame, HID_FRAME_SIZE); // 发送 HID 帧
        }
    }
    else
    {
        s_timeout = 0; // 没有待发送数据，重置短帧等待计数
    }

    /* 接收侧：拆掉帧头，只把有效载荷存窗口 */
    uint8_t rx_frame[HID_FRAME_SIZE] = {0};
    if (USB_HID_Port_Read(rx_frame)) // 收到一帧
    {
        uint8_t payload_len = rx_frame[0]; // 帧头：有效载荷长度
        if (payload_len > HID_PAYLOAD_MAX)
        {
            payload_len = HID_PAYLOAD_MAX; // 防止越界
        }
        for (uint8_t i = 0; i < payload_len; i++)
        {
            s_rx_payload[i] = rx_frame[i + 1]; // 拷贝有效载荷
        }
        s_rx_len = payload_len;
        s_rx_flag = 1; // 有货标志
    }
}

/* USB_HID_Read：从接收缓冲区读取数据 */
uint8_t USB_HID_Read(uint8_t *buf)
{
    if (s_rx_flag == 0)
    {
        return 0; // 没有收到数据
    }
    for (uint8_t i = 0; i < s_rx_len; i++)
    {
        buf[i] = s_rx_payload[i]; // 拷贝有效载荷
    }
    uint8_t len = s_rx_len; // 保存长度
    s_rx_len = 0; // 清除长度
    s_rx_flag = 0; // 清除有货标志

    return len; // 返回有效载荷长度
}
