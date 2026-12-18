#ifndef __SPI_PORT_H__
#define __SPI_PORT_H__

#include <stdint.h>

/*
 * SPI_PORT 模块： SPI 总线驱动（HAL_Port 层）。
 * SPI1 全双工服务 NRF。
 * SPI2 只发服务 OLED。
 * 注意：SPI1 需在 CubeMX 中配置为全双工 Master 模式，并在 MX_SPI1_Init() 中初始化。
 *       SPI2 需在 CubeMX 中配置为只发 Master 模式，并在 MX_SPI2_Init() 中初始化。
 */

/**   
 * @brief  SPI1 全双工交换 1 字节
 * @param  Byte 要发送的字节
 * @retval rx 从 MISO 读回的字节
 * @note   无
 */
uint8_t SPI1_Read_Write(uint8_t Byte);

/**
 * @brief  SPI2 发送 len 字节
 * @param  *buf 要发送数据取的地址
 * @param  len 要发送的数据有多少字节
 * @retval 无
 * @note   无
 */
void SPI2_Write(uint8_t *buf, uint16_t len);

#endif // __SPI_PORT_H__
