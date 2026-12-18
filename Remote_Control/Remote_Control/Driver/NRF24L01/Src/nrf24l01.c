#include "nrf24l01.h"
#include "nrf24l01_gpio.h"
#include "spi_port.h"
#include "dwt.h"
#include <stdint.h>
#include <stddef.h>

#define NRF24L01_CMD_READ_REG 0x00 // 读寄存器：bit7=0，bit6~bit0=寄存器地址
#define NRF24L01_CMD_WRITE_REG 0x20 // 写寄存器：bit7=1，bit6~bit0=寄存器地址
#define NRF24L01_CMD_READ_RX_PAYLOAD_WIDTH 0x60 // 读 RX 载荷宽度
#define NRF24L01_CMD_READ_RX_PAYLOAD 0x61 // 读 RX 载荷（1~32字节）
#define NRF24L01_CMD_WRITE_TX_PAYLOAD 0xA0 // 写 TX 载荷（1~32字节）
#define NRF24L01_CMD_FLUSH_TX 0xE1 // 清空 TX FIFO
#define NRF24L01_CMD_FLUSH_RX 0xE2 // 清空 RX FIFO
#define NRF24L01_CMD_NOP 0xFF // 空操作，可用来读 STATUS 寄存器

#define NRF24L01_REG_CONFIG 0x00 // 配置：bit0=收发模式, bit1=上电, bit2=CRC模式, bit3=CRC使能, bit4~6=中断使能
#define NRF24L01_REG_ENABLE_AA 0x01 // 启用自动应答
#define NRF24L01_REG_ENABLE_RXADDR 0x02 // 启用接收地址
#define NRF24L01_REG_SETUP_AW 0x03 // 地址宽度：00=3字节, 01=4字节, 10=5字节
#define NRF24L01_REG_SETUP_RETR 0x04 // 自动重发：bit3~0=重发次数, bit7~4=重发间隔
#define NRF24L01_REG_RF_CHANNEL 0x05 // 射频频道
#define NRF24L01_REG_RF_SETUP 0x06 // 射频配置：bit3=速率(0=1Mbps,1=2Mbps), bit2~1=功率
#define NRF24L01_REG_STATUS 0x07 // 状态：bit4=达到重发次数, bit5=TX完成, bit6=RX就绪
#define NRF24L01_REG_OBSERVE_TX 0x08 // 发送观察
#define NRF24L01_REG_CARRIER_DETECTION 0x09 // 载波检测
#define NRF24L01_REG_RX_ADDR_P0 0x0A // 通道0接收地址（5字节）
#define NRF24L01_REG_RX_ADDR_P1 0x0B // 通道1接收地址（5字节）
#define NRF24L01_REG_TX_ADDR 0x10 // 发送地址（5字节）
#define NRF24L01_REG_RX_PAYLOAD_WIDTH_P0 0x11 // 通道0接收载荷宽度
#define NRF24L01_REG_FIFO_STATUS 0x17 // FIFO状态
#define NRF24L01_REG_DYNPD 0x1C   // 动态载荷通道使能
#define NRF24L01_REG_FEATURE 0x1D   // 扩展特性使能

#define NRF24L01_STATUS_MAX_RT 0x10 // 达到最大重发次数中断
#define NRF24L01_STATUS_TX_DATA_SEND 0x20 // 数据发送完成中断
#define NRF24L01_STATUS_RX_DATA_READY 0x40 // 数据接收完成中断

#define NRF24L01_ADDR_WIDTH 5 // 地址宽度 （ 5 字节）

// addrs：收发共用的 5 字节地址
static const uint8_t addrs[NRF24L01_ADDR_WIDTH] = {
    0xAA,
    0xBB,
    0xCC,
    0x00,
    0x01
};

/**
 * @brief  通过 SPI 读写数据
 * @param  byte - 要发送的字节
 * @retval rx - 从 MISO 读回的字节或者 0 读失败
 * @note   无
 */
static uint8_t NRF24L01_SPI_Read_Write(uint8_t byte)
{
    return SPI1_Read_Write(byte);
}

/**
 * @brief  读 reg 寄存器 1 字节
 * @param  reg - 要读取的寄存器地址
 * @retval val - 读取到的值
 * @note   无
 */
static uint8_t NRF24L01_Read_Register(uint8_t reg)
{
    uint8_t val = 0; // val：读到的寄存器值

    NRF24L01_CSN_Low();
    NRF24L01_SPI_Read_Write(NRF24L01_CMD_READ_REG | reg);
    val = NRF24L01_SPI_Read_Write(0xFF);
    NRF24L01_CSN_High();

    return val;
}

/**
 * @brief  写 reg 寄存器 1 字节
 * @param  reg - 要写入的寄存器地址
 * @param  data - 要写入的值
 * @retval status - STATUS 寄存器的值
 * @note   无
 */
static uint8_t NRF24L01_Write_Register(uint8_t reg, uint8_t data)
{
    uint8_t status = 0; // status：STATUS 寄存器值

    NRF24L01_CSN_Low();
    status = NRF24L01_SPI_Read_Write(NRF24L01_CMD_WRITE_REG | reg);
    NRF24L01_SPI_Read_Write(data);
    NRF24L01_CSN_High();

    return status;
}

/**
 * @brief  读取缓冲区数据
 * @param  reg - 要读取的寄存器地址
 * @param  buf - 存储读取数据的缓冲区
 * @param  len - 要读取的数据长度
 * @retval status - STATUS 寄存器的值
 * @note   无
 */
static uint8_t NRF24L01_Read_Buffer(uint8_t reg, uint8_t *buf, uint8_t len)
{
    uint8_t status = 0; // status：STATUS 寄存器值

    NRF24L01_CSN_Low();
    status = NRF24L01_SPI_Read_Write(NRF24L01_CMD_READ_REG | reg);
    // i：缓冲区遍历下标
    for (uint8_t i = 0; i < len; i++)
    {
        buf[i] = NRF24L01_SPI_Read_Write(0xFF);
    }
    NRF24L01_CSN_High();

    return status;
}

/**
 * @brief  写入缓冲区数据
 * @param  reg - 要写入的寄存器地址
 * @param  buf - 要写入的数据缓冲区
 * @param  len - 要写入的数据长度
 * @retval status - STATUS 寄存器的值
 * @note   无
 */
static uint8_t NRF24L01_Write_Buffer(uint8_t reg, const uint8_t *buf, uint8_t len)
{
    uint8_t status = 0; // status：STATUS 寄存器值

    NRF24L01_CSN_Low();
    status = NRF24L01_SPI_Read_Write(NRF24L01_CMD_WRITE_REG | reg);
    // i：缓冲区遍历下标
    for (uint8_t i = 0; i < len; i++)
    {
        NRF24L01_SPI_Read_Write(buf[i]);
    }
    NRF24L01_CSN_High();

    return status;
}

/**
 * @brief  发送命令
 * @param  cmd - 要发送的命令
 * @retval 无
 * @note   无
 */
static void NRF24L01_Send_Cmd(uint8_t cmd)
{
    NRF24L01_CSN_Low();
    NRF24L01_SPI_Read_Write(cmd);
    NRF24L01_CSN_High();
}

/**
 * @brief  检查 NRF24L01 是否正常工作
 * @param  无
 * @retval 1 - 正常工作，0 - 不正常
 * @note   无
 */
static uint8_t NRF24L01_Check(void)
{
    // tx_buf：自检写入的测试地址
    uint8_t tx_buf[NRF24L01_ADDR_WIDTH] = {
        0xA5, 
        0xA5, 
        0xA5, 
        0xA5, 
        0xA5
    };

    // rx_buf：回读的地址缓冲
    uint8_t rx_buf[NRF24L01_ADDR_WIDTH] = {0};
    uint8_t i = 0; // i：地址逐字节比较下标

    NRF24L01_Write_Buffer(NRF24L01_REG_TX_ADDR, tx_buf, 5);
    NRF24L01_Read_Buffer(NRF24L01_REG_TX_ADDR, rx_buf, 5);

    for (i = 0; i < NRF24L01_ADDR_WIDTH; i++)
    {
        if (tx_buf[i] != rx_buf[i])
        {
            return 0;
        }
    }
    return 1;
}

/* NRF24L01_Init：自检+动态载荷接收配置（频道由参数传入/2Mbps/自动应答），返回 1/0 */
uint8_t NRF24L01_Init(uint8_t ch)
{
    uint8_t retry_count = 0; // retry_count：自检重试计数

    while (NRF24L01_Check() == 0)
    {
        DWT_Delay_ms(100); // 延时 100ms
        if (++retry_count > 20)
        {
            return 0; // 自检失败，返回 0
        }
    }

    NRF24L01_CE_Low(); // 进入配置模式

    /* 配置地址/应答/频道/速率与接收模式 */
    NRF24L01_Write_Buffer(NRF24L01_REG_RX_ADDR_P0, addrs, 5); // 设置通道0接收地址
    NRF24L01_Write_Buffer(NRF24L01_REG_TX_ADDR, addrs, 5); // 设置发送地址
    NRF24L01_Write_Register(NRF24L01_REG_ENABLE_AA, 0x01); // 使能通道 0 自动应答
    NRF24L01_Write_Register(NRF24L01_REG_ENABLE_RXADDR, 0x01); // 使能通道 0 
    NRF24L01_Write_Register(NRF24L01_REG_SETUP_RETR, 0x1A); // 自动重发 500us × 10 次
    NRF24L01_Write_Register(NRF24L01_REG_RF_CHANNEL, ch); // 射频频道由参数传入
    NRF24L01_Write_Register(NRF24L01_REG_RF_SETUP, 0x0F); // 2Mbps, 0dBm, LNA

    NRF24L01_Write_Register(NRF24L01_REG_CONFIG, 0x0E); // 发送+上电+CRC2字节

    NRF24L01_Send_Cmd(NRF24L01_CMD_FLUSH_RX); // 清 RX FIFO
    NRF24L01_Send_Cmd(NRF24L01_CMD_FLUSH_TX); // 清 TX FIFO

    /* 激活扩展特性（发 0x50 0x73 序列）这两个字节必须在同一次 CSN↓/CSN↑ 之间连续发送，不能分开 */
    NRF24L01_CSN_Low();
    NRF24L01_SPI_Read_Write(0x50); // Activate 命令
    NRF24L01_SPI_Read_Write(0x73); // 激活钥匙
    NRF24L01_CSN_High();

    NRF24L01_Write_Register(NRF24L01_REG_DYNPD, 0x01); // 通道0使能动态载荷
    NRF24L01_Write_Register(NRF24L01_REG_FEATURE, 0x06); // 使能动态载荷

    if (NRF24L01_Read_Register(NRF24L01_REG_CONFIG) != 0x0E)
    {
        return 0; // 配置寄存器写入失败，返回 0
    }

    NRF24L01_CE_High(); // 进入收发模式
    return 1;
}

/* NRF24L01_Tx_Packet：发送数据包 */
uint8_t NRF24L01_Tx_Packet(const uint8_t *buf, uint8_t len)
{
    if ((buf == NULL) || (len == 0) || (len > NRF24L01_PLOAD_WIDTH))
    {
        return 0; // 参数错误，返回 0
    }

    NRF24L01_Write_Buffer(NRF24L01_CMD_WRITE_REG | NRF24L01_REG_RX_ADDR_P0, addrs, 5); // 设置通道0接收地址为发送地址，确保自动应答
    NRF24L01_Write_Register(NRF24L01_REG_STATUS, NRF24L01_STATUS_MAX_RT | NRF24L01_STATUS_TX_DATA_SEND); // 清上次发送标志（写1清零，写0无效）
    NRF24L01_Write_Buffer(NRF24L01_CMD_WRITE_TX_PAYLOAD, buf, len); // 写入发送数据

    return 1; // 返回 1 表示发送成功
}

/* NRF24L01_Rx_Packet：读一包到 buf（支持动态载荷），返回实际字节数；0=无数据/异常 */
uint8_t NRF24L01_Rx_Packet(uint8_t *buf)
{
    uint8_t status = 0, len = 0; // status：STATUS 值；len：载荷长度

    status = NRF24L01_Read_Register(NRF24L01_REG_STATUS); // 读状态寄存器
    if ((status & NRF24L01_STATUS_RX_DATA_READY) == 0)
    {
        return 0;
    }

    /* 读取载荷长度并校验范围 */
    len = NRF24L01_Read_Register(NRF24L01_CMD_READ_RX_PAYLOAD_WIDTH);
    if (len == 0 || len > NRF24L01_PLOAD_WIDTH)
    {
        NRF24L01_Send_Cmd(NRF24L01_CMD_FLUSH_RX); // 清空 RX FIFO，丢弃本次数据
        NRF24L01_Write_Register(NRF24L01_REG_STATUS, NRF24L01_STATUS_RX_DATA_READY); // 清 RX_DR 标志（写1清零；不清会在空FIFO上读出幽灵包造成死循环）
        return 0;
    }
    NRF24L01_Read_Buffer(NRF24L01_CMD_READ_RX_PAYLOAD, buf, len);
    NRF24L01_Write_Register(NRF24L01_REG_STATUS, NRF24L01_STATUS_RX_DATA_READY); // 清 RX_DR 标志（读FIFO不会自动清，必须写1）

    return len;
}

/* NRF24L01_Set_Channel：切换射频频道（对频扫描用）；换频道后清 RX FIFO + RX_DR，防旧频道残留包误锁 */
void NRF24L01_Set_Channel(uint8_t ch)
{
    NRF24L01_Write_Register(NRF24L01_REG_RF_CHANNEL, ch);
    NRF24L01_Send_Cmd(NRF24L01_CMD_FLUSH_RX); // 丢弃旧频道收到的残留包
    NRF24L01_Write_Register(NRF24L01_REG_STATUS, NRF24L01_STATUS_RX_DATA_READY); // 清 RX_DR 标志
}
