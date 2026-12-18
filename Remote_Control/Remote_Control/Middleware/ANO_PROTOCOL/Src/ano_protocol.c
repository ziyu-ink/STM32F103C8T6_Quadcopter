#include "ano_protocol.h"
#include <stdint.h>

#define ANO_HEAD_RX_0 0xAA // 飞控→遥控 帧头
#define ANO_HEAD_RX_1 0xAA
#define ANO_HEAD_TX_0 0xAA // 遥控→飞控 帧头
#define ANO_HEAD_TX_1 0xAF

ANO_PROTOCOL_RX_t g_ano_rx = {0};

/**
 * @brief  大端读 16 位有符号数：高字节在前，拼回来
 * @param  buf 帧数据
 * @param offset 起始下标
 * @retval 拼出的有符号数
 * @note   ANO 协议多字节一律大端
 */
static int16_t ANO_PROTOCOL_Get_Int16(const uint8_t *buf, uint8_t offset)
{
    return (int16_t)(buf[offset] << 8 | buf[offset + 1]);
}

/**
 * @brief  大端读 32 位有符号数：高字节在前，拼回来
 * @param  buf 帧数据
 * @param offset 起始下标
 * @retval 拼出的有符号数
 * @note   先各自强转 uint32_t 再移位，避免 int16 移位溢出
 */
static int32_t ANO_PROTOCOL_Get_Int32(const uint8_t *buf, uint8_t offset)
{
    return (int32_t)((uint32_t)buf[offset] << 24 | (uint32_t)buf[offset + 1] << 16 | (uint32_t)buf[offset + 2] << 8 | (uint32_t)buf[offset + 3]);
}

/**
 * @brief  大端写 16 位无符号数：高字节写在前
 * @param  buf 帧数据
 * @param offset 起始下标
 * @param value 要写的值
 * @retval 无
 * @note   无
 */
static void ANO_PROTOCOL_Put_Uint16(uint8_t *buf, uint8_t offset, uint16_t value)
{
    buf[offset] = (uint8_t)(value >> 8);
    buf[offset + 1] = (uint8_t)(value & 0xFF);
}

/**
 * @brief  SUM 校验：累加 buf[0]~buf[len-1]（不含 SUM 自己）
 * @param  buf 帧数据
 * @param len 参与累加的字节数
 * @retval 累加和（uint8_t 自然回绕，正好符合协议）
 * @note   组帧和验帧共用这一个函数
 */
static uint8_t ANO_PROTOCOL_Sum(const uint8_t *buf, uint8_t len)
{
    uint8_t sum = 0;
    for (uint8_t i = 0; i < len; i++) sum += buf[i];
    return sum;
}

/* ANO_PROTOCOL_Parse：门卫全过才按功能字解析填结构体 */
uint8_t ANO_PROTOCOL_Parse(const uint8_t *buf, uint8_t len)
{
    if (buf == 0 || len < 5)
    {
        return 0; // 门卫1：太短
    }
    if (buf[0] != ANO_HEAD_RX_0 || buf[1] != ANO_HEAD_RX_1)
    {
        return 0; // 门卫2：帧头
    }
    if (ANO_PROTOCOL_Sum(buf, len - 1) != buf[len - 1])
    {
        return 0; // 门卫3：SUM
    }
    if (buf[3] + 5 != len)
    {
        return 0; // 门卫4：长度字段自洽
    }

    uint8_t id = buf[2];
    switch (id)
    {
        case 0x01: /* 姿态 */
            g_ano_rx.roll = ANO_PROTOCOL_Get_Int16(buf, 4);
            g_ano_rx.pitch = ANO_PROTOCOL_Get_Int16(buf, 6);
            g_ano_rx.yaw = ANO_PROTOCOL_Get_Int16(buf, 8);
            g_ano_rx.altitude  = ANO_PROTOCOL_Get_Int32(buf, 10);
            g_ano_rx.fly_model = buf[14];
            g_ano_rx.armed = buf[15];
            break;
        case 0x05: /* 电源 */
            g_ano_rx.voltage = (uint16_t)ANO_PROTOCOL_Get_Int16(buf, 4);
            g_ano_rx.current = (uint16_t)ANO_PROTOCOL_Get_Int16(buf, 6);
            g_ano_rx.flag0 = buf[8];
            g_ano_rx.flag1 = buf[9];
            g_ano_rx.flag2 = (uint16_t)ANO_PROTOCOL_Get_Int16(buf, 10);
            g_ano_rx.flag3 = (uint16_t)ANO_PROTOCOL_Get_Int16(buf, 12);
            break;
        case 0x07: /* 高度 */
            g_ano_rx.bar_alt = ANO_PROTOCOL_Get_Int32(buf, 4);
            g_ano_rx.csb_alt = (uint16_t)ANO_PROTOCOL_Get_Int16(buf, 8);
            break;
        case 0x0B: /* 速度 */
            g_ano_rx.speed_x = ANO_PROTOCOL_Get_Int16(buf, 4);
            g_ano_rx.speed_y = ANO_PROTOCOL_Get_Int16(buf, 6);
            g_ano_rx.speed_z = ANO_PROTOCOL_Get_Int16(buf, 8);
            break;
        case 0x03: /* RC 回显 10 通道（飞控这帧 ROL@8 PIT@10） */
            for (uint8_t i = 0; i < 10; i++)
                g_ano_rx.rc[i] = (uint16_t)ANO_PROTOCOL_Get_Int16(buf, 4 + i * 2);
            break;
        case 0xE1: /* 系统信息 */
            g_ano_rx.fc_ver_major = buf[4];
            g_ano_rx.fc_ver_minor = buf[5];
            g_ano_rx.fc_ver_patch = buf[6];
            g_ano_rx.fc_build_day = buf[7];
            g_ano_rx.fc_build_month = buf[8];
            g_ano_rx.fc_build_year = buf[9];
            g_ano_rx.fc_mcu_id = buf[10];
            g_ano_rx.fc_flash_kb = (uint16_t)ANO_PROTOCOL_Get_Int16(buf, 11);
            g_ano_rx.fc_sensor_mask = buf[13];
            g_ano_rx.fc_ctrl_flags = buf[14];
            break;
        default:
            return 0; // 不认识的功能字
    }
    g_ano_rx.last_id = id;
    g_ano_rx.rx_frame_cnt++;
    return id;
}

/* ANO_PROTOCOL_Pack_RC：组 25 字节 RC 帧，标准序 THR YAW ROL PIT AUX1~6 */
uint8_t ANO_PROTOCOL_Pack_RC(const uint16_t ch[10], uint8_t *out)
{
    out[0] = ANO_HEAD_TX_0;
    out[1] = ANO_HEAD_TX_1;
    out[2] = 0x03;
    out[3] = 20; // 载荷长度：10 通道 × 2 字节
    for (uint8_t i = 0; i < 10; i++)
    {
        ANO_PROTOCOL_Put_Uint16(out, 4 + i * 2, ch[i]);
    }
    out[24] = ANO_PROTOCOL_Sum(out, 24);
    return 25;
}

/* ANO_PROTOCOL_Pack_Cal：组 6 字节校准命令帧 */
uint8_t ANO_PROTOCOL_Pack_Cal(uint8_t cmd, uint8_t *out)
{
    out[0] = ANO_HEAD_TX_0;
    out[1] = ANO_HEAD_TX_1;
    out[2] = 0x01;
    out[3] = 1;
    out[4] = cmd;
    out[5] = ANO_PROTOCOL_Sum(out, 5);
    return 6;
}
