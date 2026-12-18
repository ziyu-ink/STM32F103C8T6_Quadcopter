#ifndef __NRF24L01_H__
#define __NRF24L01_H__

#include <stdint.h>

/*
 * NRF24L01 模块：2.4GHz 无线收发驱动（Driver 层）。
 * 通信：SPI1（CSN=PA4，CE=PA15）；地址 AABBCC0001，2Mbps，带自动应答。
 * 接口：Init（自检+TX2 配置）、Tx_Packet（发一包）、Rx_Packet（读一包）。
 * 注意：CE 恒高不翻转；频道由 Init 参数传入；协议解析不归本模块管。
 *       STATUS 中断标志（TX_DS/MAX_RT/RX_DR）为写1清零：Tx 发送前清发送标志，
 *       Rx 读包后清 RX_DR——读 FIFO 不会自动清，不清会在空 FIFO 上读出幽灵包死循环。
 */

#define NRF24L01_PLOAD_WIDTH 32 // 载荷最大宽度（字节）

/**
 * @brief  初始化 NRF24L01（自检 + TX2 发送模式配置）
 * @param  ch 射频频道（0~125），由参数系统传入
 * @retval 1 成功，0 失败（自检超时或配置回读不符）
 * @note   成功后 CE 置高进入收发状态；频道决定能否收到飞机
 */
uint8_t NRF24L01_Init(uint8_t ch);

/**
 * @brief  发送数据包
 * @param  buf 要发送的数据缓冲区
 * @param  len 要发送的数据长度
 * @retval 1 成功，0 失败
 * @note   无
 */
uint8_t NRF24L01_Tx_Packet(const uint8_t *buf, uint8_t len);

/**
 * @brief  读取数据包
 * @param  buf 存储读取数据的缓冲区
 * @retval 实际读到的字节数；0 表示无数据或异常
 * @note   无
 */
uint8_t NRF24L01_Rx_Packet(uint8_t *buf);

/**
 * @brief  切换射频频道（对频扫描用）
 * @param  ch 射频频道（0~125）
 * @retval 无
 * @note   只写 RF_CHANNEL 寄存器，不动其它配置
 */
void NRF24L01_Set_Channel(uint8_t ch);

#endif // __NRF24L01_H__
