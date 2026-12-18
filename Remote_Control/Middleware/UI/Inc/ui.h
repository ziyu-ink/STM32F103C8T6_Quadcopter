#ifndef __UI_H__
#define __UI_H__

#include <stdint.h>

/*
 * UI 模块：OLED 界面业务（Middleware 层）。
 * 职责：按 STICK 给的界面号分发绘制 6 个界面：
 *       0 飞行主界面 / 1 摇杆监视 / 2 中文菜单 / 3 系统信息 / 4 本机芯片 / 5 飞控信息。
 * 工作方式：main 每拍调 UI_Task(DWT_Get_Ms())，内部 100ms 限频；
 *           整屏在 GRAM 里拼好再一次刷新，肉眼无闪烁。
 * 数据源：NRF_LINK（连接/收包率/上行质量）、g_ano_rx（飞控回传）、
 *         ADC_PORT（本机电池）、fw_version（本机版本）。
 * 注意：本模块只读别人的数据，不拥有任何状态；
 *       数字一律 snprintf 拼串显示（OLED_Show_Number 高位不补零，电压会显歪）。
 */

/**
 * @brief  界面模块初始化（清屏）
 * @param  无
 * @retval 无
 * @note   在 OLED_Init 之后调用
 */
void UI_Init(void);

/**
 * @brief  界面刷新任务（内部 100ms 限频）
 * @param  now_ms 传入 DWT_Get_Ms() 获取当前运行时间
 * @retval 无
 * @note   主循环每拍调用，在 STICK_Task / NRF_LINK_Task 之后
 */
void UI_Task(uint32_t now_ms);

#endif // __UI_H__
