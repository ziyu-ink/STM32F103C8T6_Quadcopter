#ifndef __OLED_GPIO_H__
#define __OLED_GPIO_H__

/*
 * OLED_GPIO 模块： GPIO 引脚操作（HAL_Port 层）。
 * 接口：OLED_DC_Low/High、OLED_RST_Low/High。
 */

/**
 * @brief  拉低 DC 引脚
 * @param  无
 * @retval 无
 * @note   拉低 DC 进入命令模式
 */
void OLED_DC_Low(void);
 
/**
 * @brief  拉高 DC 引脚
 * @param  无
 * @retval 无
 * @note   拉高 DC 进入数据模式
 */
void OLED_DC_High(void);

/**
 * @brief  拉低 RST 引脚
 * @param  无
 * @retval 无
 * @note   拉低 RST 按住复位
 */
void OLED_RST_Low(void);

/**
 * @brief  拉高 RST 引脚
 * @param  无
 * @retval 无
 * @note   拉高 RST 释放复位
 */
void OLED_RST_High(void);

#endif // __OLED_GPIO_H__
