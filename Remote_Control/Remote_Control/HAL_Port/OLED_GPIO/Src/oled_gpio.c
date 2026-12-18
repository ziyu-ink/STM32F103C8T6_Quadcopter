#include "oled_gpio.h"
#include "main.h"
#include "gpio.h"

/* OLED_DC_Low：拉低 DC(PB12) 命令模式 */
void OLED_DC_Low(void)
{
    HAL_GPIO_WritePin(OLED_DC_GPIO_Port, OLED_DC_Pin, GPIO_PIN_RESET); // CSN 拉低：选中芯片
}

/* OLED_DC_High：拉高 DC(PB12) 数据模式 */
void OLED_DC_High(void)
{
    HAL_GPIO_WritePin(OLED_DC_GPIO_Port, OLED_DC_Pin, GPIO_PIN_SET); // CSN 拉高：取消选中
}

/* OLED_RST_Low：拉低 CE(PB14) 按住复位 */
void OLED_RST_Low(void)
{
    HAL_GPIO_WritePin(OLED_RST_GPIO_Port, OLED_RST_Pin, GPIO_PIN_RESET); // 将 CE 引脚置低，禁用 NRF24L01
}

/* OLED_RST_High：拉高 CE(PB14) 释放复位 */
void OLED_RST_High(void)
{
    HAL_GPIO_WritePin(OLED_RST_GPIO_Port, OLED_RST_Pin, GPIO_PIN_SET); // 将 CE 引脚置高，使能 NRF24L01
}
