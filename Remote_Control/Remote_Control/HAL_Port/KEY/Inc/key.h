#ifndef __KEY_H__
#define __KEY_H__

#include <stdint.h>

/*
 * KEY 模块：10 路按键输入驱动（HAL_Port 层）。
 * 引脚：KEY_3(PB3)、KEY_4(PB4)、KEY_5(PB5)、KEY_6(PB6)、KEY_7(PB7)、KEY_8(PB8)、KEY_11(PB11)、KEY_13(PC13)、KEY_14(PC14)、KEY_15(PC15)上拉输入。
 * 极性：引脚低电平=按下；KEY_Read 已翻译为 1=按下 / 0=未按下。
 * 依赖：MX_GPIO_Init 须已执行。
 */

typedef enum
{
    KEY_3 = 0,
    KEY_4 = 1,
    KEY_5 = 2,
    KEY_6 = 3,
    KEY_7 = 4,
    KEY_8 = 5,
    KEY_11 = 6,
    KEY_13 = 7,
    KEY_14 = 8,
    KEY_15 = 9,
    KEY_NUM = 10
} KEY_ID_t;

/**
 * @brief  获取指定 id 对应按键的状态
 * @param  id 目标按键编号，取值范围为 0 ~ 9
 * @retval 1 按下 / 0 未按下
 * @note   无
 */
uint8_t KEY_Read(KEY_ID_t id);


#endif // __KEY_H__
