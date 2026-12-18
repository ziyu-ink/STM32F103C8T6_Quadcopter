#ifndef __LED_H__
#define __LED_H__

#include <stdint.h>

/*
 * LED 模块：2 路状态指示灯驱动（HAL_Port 层）。
 * 引脚：LED_Red(PB9)、LED_Blue(PB1)推挽输出。
 * 极性：高电平点亮，写 0 灭 / 写 1 亮（CubeMX 初始化默认 RESET，上电天然全灭）。
 * 依赖：MX_GPIO_Init 须已执行。
 */

/* LED_ID 枚举：2个物理灯位 */
typedef enum
{
    LED_Red = 0,
    LED_Blue = 1,
    LED_NUM = 2
} LED_ID_t;

/**
 * @brief  点亮指定 id 对应 LED 灯
 * @param  id 目标 LED 编号，取值范围为 0 ~ 1
 * @retval 1 成功 / 0 失败
 * @note   无
 */
uint8_t LED_Set(LED_ID_t id);

/**
 * @brief  熄灭指定 id 对应 LED 灯
 * @param  id 目标 LED 编号，取值范围为 0 ~ 1
 * @retval 1 成功 / 0 失败
 * @note   无
 */
uint8_t LED_Reset(LED_ID_t id);

/**
 * @brief  翻转指定 id 对应 LED 灯
 * @param  id 目标 LED 编号，取值范围为 0 ~ 1
 * @retval 1 成功 / 0 失败
 * @note   无
 */
uint8_t LED_Toggle(LED_ID_t id);

/**
 * @brief  点亮全部 LED
 * @param  无
 * @retval 无
 * @note   无
 */
void LED_All_On(void);

/**
 * @brief  熄灭全部 LED
 * @param  无
 * @retval 无
 * @note   无
 */
void LED_All_Off(void);

#endif // __LED_H__
