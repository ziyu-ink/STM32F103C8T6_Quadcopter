#ifndef __CONTROL_TRIM_H__
#define __CONTROL_TRIM_H__

#include <stdint.h>
#include "imu.h"

/*
 * CONTROL_TRIM 模块：机体固定偏置的配平测量（Middleware 层）。
 *
 * 原理：地面倾斜在机体上的投影 S 跟着地面走，机体偏置 B（芯片零偏+安装倾斜）
 *       跟着机体走。原地转 180° 后读数变成 -S + B，两次取平均就把 S 抵消，
 *       只剩 B。所以不需要水平面，只要"大致转半圈"。
 *
 * 触发：未解锁时把两个摇杆的四路通道（油门/偏航/横滚/俯仰）同时拉到最低并保持 2 秒。
 * 流程：手势 2s → 连续静止 1s → 第 1 面连续静止采样 2s → 提示原地转 180°（累计转够 150° 自动继续，
 *       15s 没转够作废）→ 连续静止 0.5s → 第 2 面连续静止采样 2s → 两次之和限 ±10° → 取平均存
 *       EEPROM → 应用。
 *       采样时三轴陀螺任一超过约 0.6°/s 就回 SETTLE 等待，静止后重新采。
 *
 * 结果通过 Control.trim_roll / trim_pitch 提供给模式层，摇杆直通/低空时加到期望角上
 * （光流接管时不加）。
 */

/**
 * @brief  上电从 EEPROM 读入已保存的配平值（无记录则清零）
 * @param  无
 * @retval 无
 * @note   必须在 EEPROM_Emu_Init 之后调用；App_Init 里跟在参数加载之后。
 */
void Control_Trim_Load(void);

/**
 * @brief  配平测量状态机单拍（建议 10ms 周期）
 * @param  pAngle 当前姿态角（用于采样）
 * @param  pMpu 当前 MPU 数据（用三轴陀螺判断是否静止）
 * @retval 无
 * @note   内部做手势检测 → 两段静止采样 → 计算 → 存 EEPROM → 应用。
 *         测量期间若被解锁则立即中止；采样中检测到晃动会重新等待静止。提示信息走 printf（USART2）。
 */
void Control_Trim_Update(const IMU_Angle_t *pAngle, const MPU6050_Data_t *pMpu);

/**
 * @brief  查询是否正在测量（供 LED/遥测提示）
 * @param  无
 * @retval 1：测量中；0：空闲
 */
uint8_t Control_Trim_Is_Active(void);

#endif // __CONTROL_TRIM_H__
