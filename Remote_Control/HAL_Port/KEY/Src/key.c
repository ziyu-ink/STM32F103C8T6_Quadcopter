#include "key.h"
#include "main.h"
#include <stdint.h>

/**
 * @brief  按键映射表
 * @note   用于存储每个按键对应的 GPIO 端口和引脚编号
 */
static const struct
{
    GPIO_TypeDef *port; // port：GPIO 端口
    uint16_t pin; // pin：引脚编号
}s_key_map[KEY_NUM]=
{
    {KEY_3_GPIO_Port, KEY_3_Pin},
    {KEY_4_GPIO_Port, KEY_4_Pin},
    {KEY_5_GPIO_Port, KEY_5_Pin},
    {KEY_6_GPIO_Port, KEY_6_Pin},
    {KEY_7_GPIO_Port, KEY_7_Pin},
    {KEY_8_GPIO_Port, KEY_8_Pin},
    {KEY_11_GPIO_Port, KEY_11_Pin},
    {KEY_13_GPIO_Port, KEY_13_Pin},
    {KEY_14_GPIO_Port, KEY_14_Pin},
    {KEY_15_GPIO_Port, KEY_15_Pin}
};

uint8_t KEY_Read(KEY_ID_t id)
{
    if (id >= KEY_NUM)
    {
        return 0; // 无效按键编号，返回未按下状态
    }
    GPIO_PinState pin_state = HAL_GPIO_ReadPin(s_key_map[id].port, s_key_map[id].pin);
    return (pin_state == GPIO_PIN_RESET) ? 1 : 0; // 低电平有效，按下返回 1，未按下返回 0
}
