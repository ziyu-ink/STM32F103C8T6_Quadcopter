#ifndef __ANO_PROTOCOL_H__
#define __ANO_PROTOCOL_H__

#include <stdint.h>

/*
 * ANO_PROTOCOL 模块：ANO 协议解析与组帧（Middleware 层，纯 C 零硬件依赖）。
 * 职责：接收侧——把飞控回传的字节帧解析进 g_ano_rx；
 *       发送侧——把通道值/校准命令组成字节帧交给下层发送。
 * 帧格式：帧头2 + 功能字1 + 长度1 + 载荷N + SUM1（SUM=前面所有字节累加，多字节大端）。
 *   遥控→飞控：帧头 AA AF，0x03=RC 10通道（THR YAW ROL PIT AUX1~6）、0x01=校准命令
 *   飞控→遥控：帧头 AA AA，0x01=姿态(度×100)、0x03=RC回显、0x05=电源(flag1=飞控侧信号强度)、
 *              0x07=高度、0x0B=速度
 * 用法：收到 NRF 包 → ANO_PROTOCOL_Parse；要发 RC → Pack_RC 后交给 mid_nrf_link。
 * 注意：本模块只做翻译，不认识 NRF/USB，界面显示和信号统计不归它。
 */

/* 接收侧解析结果（原始整数，单位见注释） */
typedef struct
{
    /* 0x01 姿态 */
    int16_t  roll, pitch, yaw; // 度 ×100
    int32_t  altitude; // 厘米
    uint8_t  fly_model, armed; // 飞行模式编号, 电机已解锁
    /* 0x05 电源 */
    uint16_t voltage; // mV/10（÷100 = V）
    uint16_t current;
    uint8_t  flag0, flag1; // flag1 = 飞控侧信号强度（上行质量）
    uint16_t flag2, flag3;
    /* 0x07 高度 */
    int32_t  bar_alt;
    uint16_t csb_alt;
    /* 0x0B 速度 */
    int16_t  speed_x, speed_y, speed_z;
    /* 0x03 RC 回显 */
    uint16_t rc[10];
    /* 元信息 */
    uint8_t  last_id;            // 最近解析成功的帧 ID
    /* 0xE1 系统信息帧（飞控约 1.2s 广播一次） */
    uint8_t  fc_ver_major, fc_ver_minor, fc_ver_patch; // 飞控固件版本
    uint8_t  fc_build_day, fc_build_month, fc_build_year; // 构建日期（年=2000 起）
    uint8_t  fc_mcu_id;      // 1 = STM32F103C8T6
    uint16_t fc_flash_kb;    // 飞控 FLASH 容量 KB
    uint8_t  fc_sensor_mask; // bit0 MPU6050 bit1 气压计 bit2 光流
    uint8_t  fc_ctrl_flags;  // bit0 定高 bit1 低电压 bit2 定点 bit3 无头 bit4 抛飞
    uint32_t rx_frame_cnt;       // 成功解析计数（下行信号质量用）
} ANO_PROTOCOL_RX_t;

extern ANO_PROTOCOL_RX_t g_ano_rx;

/**
 * @brief  解析一帧飞控回传数据
 * @param  buf 帧数据   len 帧长度
 * @retval 帧功能字 ID / 0=无效帧（拒收）
 * @note   解析结果填入 g_ano_rx
 */
uint8_t ANO_PROTOCOL_Parse(const uint8_t *buf, uint8_t len);

/**
 * @brief  组 RC 通道帧（AA AF 03，THR YAW ROL PIT AUX1~6）
 * @param  ch 10 个通道值   out 输出缓冲（至少 25 字节）
 * @retval 帧长度 25
 * @note   无
 */
uint8_t ANO_PROTOCOL_Pack_RC(const uint16_t ch[10], uint8_t *out);

/**
 * @brief  组校准命令帧（AA AF 01）
 * @param  cmd 校准命令字   out 输出缓冲（至少 6 字节）
 * @retval 帧长度 6
 * @note   无
 */
uint8_t ANO_PROTOCOL_Pack_Cal(uint8_t cmd, uint8_t *out);

#endif // __ANO_PROTOCOL_H__
