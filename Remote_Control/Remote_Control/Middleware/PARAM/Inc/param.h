#ifndef __PARAM_H__
#define __PARAM_H__

#include <stdint.h>

/*
 * PARAM 模块：遥控器参数管理（Middleware 层）。
 * 职责：管理需要断电记忆的参数（NRF 频道、摇杆微调、校准零位），
 *       上电 Load 读出，改完 Save 写回，首烧自动填默认值。
 * 存储：经 EEPROM_EMU 分地址读写（每个虚拟地址存 1 个 uint16_t），
 *       地址分配表：
 *         0x00 首烧标志 0x0044
 *         0x01 NRF 频道 默认 0
 *         0x02 微调使能 默认 0
 *         0x03~0x06 OffSet_Rol/Pit/Thr/Yaw（摇杆微调） 默认 0
 *         0x07~0x09 Z_OffSet_Rol/Pit/Yaw（校准零位） 默认 0
 * 用法：上电调 PARAM_Load；别的模块直接用 g_param；
 *       微调/对频/校准完成后才调 PARAM_Save（Flash 寿命约 1 万次，禁止在循环里调）。
 * 注意：本模块只认识"地址和值"，参数的用途归 mid_stick / mid_nrf_link。
 */

/* 参数本体：别的模块直接读写这个全局结构体 */
typedef struct
{
    uint8_t  nrf_channel;
    uint8_t  offset_en;
    int16_t offset_roll, offset_pitch, offset_throttle, offset_yaw; // 摇杆微调（有正负）
    int16_t z_offset_roll, z_offset_pitch, z_offset_yaw; // 校准零位（有正负）
} PARAM_t;

extern PARAM_t g_param;

/**
 * @brief  恢复默认参数（只改 RAM，不自动保存）
 * @param  无
 * @retval 无
 * @note   无
 */
void PARAM_Default(void);

/**
 * @brief  上电加载参数：EE 初始化 + 读全部地址；首烧则恢复默认并保存
 * @param  无
 * @retval 1 成功 / 0 EEPROM 故障
 * @note   系统启动时调用一次
 */
uint8_t PARAM_Load(void);

/**
 * @brief  把 RAM 里的参数写回 EEPROM
 * @param  无
 * @retval 1 成功 / 0 有地址写失败
 * @note   仅在参数被修改后调用（微调/对频/校准完成时）
 */
uint8_t PARAM_Save(void);

#endif // __PARAM_H__
