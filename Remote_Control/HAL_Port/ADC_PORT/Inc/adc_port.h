#ifndef __ADC_PORT_H__
#define __ADC_PORT_H__

#include <stdint.h>

/*
 * ADC_PORT 模块：6 通道 ADC 采样端口（HAL_Port 层）。
 * 通道：THR(PA0) / YAW(PA1) / PIT(PA2) / ROL(PA3) 摇杆四路，
 *       VBAT(PB0) 电池分压，VREFINT 内部基准 1.20V。
 * 工作方式：ADC1 扫描 + 连续模式，DMA1_Ch1 循环搬运至 s_adc_raw[6]，
 *           后台自动刷新，读取零等待；DMA 中断已在 Init 中关闭（循环模式无需中断）。
 * 绑定关系：ADC_Channel_t 枚举顺序与 CubeMX .ioc 的 Rank 顺序一一对应，
 *           修改 Rank 必须同步修改枚举，否则通道错位（编译器无法检查）。
 * 注意：MX_ADC1_Init / MX_DMA_Init 须已执行；
 *       本层只提供 12 位原始值（0~4095），摇杆映射、电池电压换算由上层完成。
 */

// ADC_Channel 枚举：下标即 CubeMX 里的 Rank 顺序
typedef enum {
    ADC_CH_THROTTLE = 0, // PA0 油门
    ADC_CH_YAW = 1, // PA1 方向
    ADC_CH_PITCH = 2, // PA2 俯仰
    ADC_CH_ROLL = 3, // PA3 横滚
    ADC_CH_VBAT = 4, // PB0 电池分压
    ADC_CH_VREFINT = 5, // 内部基准 1.20V
    ADC_CH_NUM = 6
} ADC_Channel_t;

/**
 * @brief  启动 DMA 循环采样
 * @param  无
 * @retval 1 成功 / 0 失败
 * @note   无
 */
uint8_t  ADC_Port_Init(void);

/**
 * @brief  读最新一次采样原始值（0~4095）
 * @param  无
 * @retval 采样原始值
 * @note   无
 */
uint16_t ADC_Port_Read_Raw(ADC_Channel_t ch);

#endif // __ADC_PORT_H__
