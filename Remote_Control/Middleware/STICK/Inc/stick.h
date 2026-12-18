#ifndef __STICK_H__
#define __STICK_H__

#include <stdint.h>

/*
 * STICK 模块：摇杆与按键业务（Middleware 层）。
 * 职责：ADC→通道值（映射/滤波/死区/限幅）；按键事件→微调/AUX/对频/校准；
 *       每拍把 10 通道喂给 NRF_LINK。
 * 键位：KEY_3/4/5/6=微调前左后右（±10）；KEY_7 短按切界面/长按对频；
 *       KEY_8 短按 AUX2/长按摇杆校准；KEY_11/13/14/15=AUX3/1/4/5 翻转。
 * 反馈：微调回到校准零位蜂鸣 2 声；AUX 翻转蜂鸣 1 声；校准中红灯闪。
 * 用法：main 每 10ms 调 STICK_Task(DWT_Get_Ms())（在 NRF_LINK_Task 之前）。
 */

 /**
 * @brief  10ms 节拍任务
 * @param  now_ms 传入 DWT_Get_Ms() 获取当前运行时间
 * @retval 无
 * @note   无
 */
void STICK_Task(uint32_t now_ms);

/**
 * @brief  界面号（KEY_7 短按切换）
 * @param  无
 * @retval 返回当前界面号
 * @note   无
 */
uint8_t STICK_Get_UI_Page(void);

/**
 * @brief  校准进行中标志
 * @param  无
 * @retval 1 校准中 / 0 未在校准
 * @note   无
 */
uint8_t STICK_Is_Calibrating(void);

/**
 * @brief  取出当前 10 通道发送值（调试打印 / UI 显示用）
 * @param  ch 调用者给的数组，至少 10 个 uint16_t
 * @retval 无
 * @note   顺序为标准序 THR YAW ROL PIT AUX1~6
 */
void STICK_Get_RC(uint16_t ch[10]);

/**
 * @brief  取出微调/校准前的 10 通道原始值（界面 1 对照显示用）
 * @param  ch 调用者给的数组，至少 10 个 uint16_t
 * @retval 无
 * @note   顺序为标准序 THR YAW ROL PIT AUX1~6；AUX 无微调，与发送值相同
 */
void STICK_Get_RC_Raw(uint16_t ch[10]);

/**
 * @brief  菜单光标位置（界面 2 用）
 * @param  无
 * @retval 0 对频 / 1 摇杆校准 / 2 恢复默认参数
 * @note   无
 */
uint8_t STICK_Get_Menu_Cursor(void);

#endif // __STICK_H__
