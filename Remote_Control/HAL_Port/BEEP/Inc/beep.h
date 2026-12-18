#ifndef __BEEP_H__
#define __BEEP_H__

/*
 * BEEP 模块：有源蜂鸣器驱动（HAL_Port 层）。
 * 引脚：BEEP(PB10)推挽输出。
 * 极性：低电平响，写 0 响 / 写 1 不响（CubeMX 初始化默认 SET，上电天然不响）。
 * 依赖：MX_GPIO_Init 须已执行。
 */

/**
 * @brief  使蜂鸣器响
 * @param  无
 * @retval 无
 * @note   无
 */
void BEEP_On(void);

/**
 * @brief  使蜂鸣器不响
 * @param  无
 * @retval 无
 * @note   无
 */
void BEEP_Off(void);

/**
 * @brief  使蜂鸣器响
 * @param  无
 * @retval 无
 * @note   无
 */
void BEEP_Toggle(void);

#endif // __BEEP_H__
