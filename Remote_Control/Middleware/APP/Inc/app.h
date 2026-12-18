#ifndef __APP_H__
#define __APP_H__

/*
 * APP 模块：应用整合（Middleware 层）。
 * 职责：上电初始化顺序（DWT→ADC→OLED→PARAM→NRF→UI）+ 主循环四档节拍调度
 *       （2ms USB HID / 10ms 按键摇杆 / 20ms 链路界面 / 1s 心跳打印），
 *       main 只剩 HAL 初始化和两行调用。
 * 用法：MX 外设初始化后调 APP_Init()，while(1) 里调 APP_Task()。
 */

/**
 * @brief  应用初始化（含启动横幅串口打印）
 * @param  无
 * @retval 无
 * @note   无
 */
void APP_Init(void);

/**
 * @brief  主循环节拍调度（内部按 2/10/20/1000ms 分拍）
 * @param  无
 * @retval 无
 * @note   无
 */
void APP_Task(void);

#endif // __APP_H__
