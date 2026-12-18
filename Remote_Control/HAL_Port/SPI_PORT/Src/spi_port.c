#include "spi_port.h"
#include "spi.h"
#include <stdint.h>

/* SPI1 全双工交换 1 字节，入参 byte，返回 MISO 读回字节 */
uint8_t SPI1_Read_Write(uint8_t Byte)
{
    uint8_t rx = 0; // rx：MISO 读回字节

    if (HAL_SPI_TransmitReceive(&hspi1, &Byte, &rx, 1, 100) == HAL_OK)
    {
        return rx;
    }
    return 0;
}

/* SPI2 只发，入参 *buf，len */
void SPI2_Write(uint8_t  *buf, uint16_t len)
{
    HAL_SPI_Transmit(&hspi2, buf, len, 1000);
}
