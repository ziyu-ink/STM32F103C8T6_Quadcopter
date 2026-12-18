#ifndef __NRF_LINK_H__
#define __NRF_LINK_H__

#include <stdint.h>

/*
 * NRF_LINK 模块：2.4G 链路管家（Middleware 层）。
 * 职责：每 20ms 调度一次收发（组 RC 帧→发送→收干回传→解析）；
 *       维护连接状态（超时未收到合法帧=断链）；
 *       统计信号质量（下行收包率 + 飞控上报的上行强度 flag1）。
 * 用法：main 每 20ms 调 NRF_LINK_Task(DWT_Get_Ms())；
 *       摇杆业务每拍先调 NRF_LINK_Set_RC 更新通道值。
 * 时间：本模块不碰 HAL_GetTick，时间由调用者传入（保持 Middleware 纯 C）。
 */

/**
 * @brief  更新待发通道值（摇杆业务调用）
 * @param  ch 10 个通道值，标准序 THR YAW ROL PIT AUX1~6
 * @retval 无
 * @note   每拍 Task 用最近一次设置的值组帧
 */
void NRF_LINK_Set_RC(const uint16_t ch[10]);

/**
 * @brief  链路收发调度（每 20ms 调用一次）
 * @param  now_ms 当前毫秒时间（调用者传 HAL_GetTick()）
 * @retval 无
 * @note   内部：Pack_RC→Tx→收干回传→Parse→更新连接/统计
 */
void NRF_LINK_Task(uint32_t now_ms);

/**
 * @brief  连接状态
 * @param  无
 * @retval 1 已连接（500ms 内收到过合法帧）/ 0 断链
 * @note   无
 */
uint8_t NRF_LINK_Is_Connected(void);

/**
 * @brief  下行收包率（遥控收飞控）
 * @param  无
 * @retval 百分比 0~100（每秒窗口：收到帧数 ÷ 发送帧数）
 * @note   OLED 下行信号格用这个
 */
uint8_t NRF_LINK_Get_Rx_Rate(void);

/**
 * @brief  上行信号强度（飞控收到的信号，飞控上报）
 * @param  无
 * @retval 飞控 0x05 帧的 flag1
 * @note   OLED 上行信号格用这个
 */
uint8_t NRF_LINK_Get_Fc_Rssi(void);

/**
 * @brief  启动对频（扫描频道 0~125，找到飞控后保存频道）
 * @param  无
 * @retval 无
 * @note   对频中照常发 RC 帧；找到后自动保存并退出
 */
void NRF_LINK_Start_Pairing(void);

/**
 * @brief  对频进行中标志
 * @param  无
 * @retval 1 对频中 / 0 正常
 * @note   无
 */
uint8_t NRF_LINK_Is_Pairing(void);

#endif // __NRF_LINK_H__
