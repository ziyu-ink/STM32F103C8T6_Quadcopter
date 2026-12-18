#include "adc_port.h"
#include "adc.h"
#include <stdint.h>

static volatile uint16_t s_adc_raw[ADC_CH_NUM];

/* ADC_Port_Init：启动 ADC1 DMA 循环采样，HAL 失败返回 0 */
uint8_t ADC_Port_Init(void)
{
    if (HAL_ADC_Start_DMA(&hadc1, (uint32_t *)&s_adc_raw, 6) != HAL_OK)
    {
        return 0;
    }
    HAL_NVIC_DisableIRQ(DMA1_Channel1_IRQn);
    return 1;
}

/* ADC_Port_Read_Raw：返回 DMA 缓冲中最新采样值 */
uint16_t ADC_Port_Read_Raw(ADC_Channel_t ch)
{
    return s_adc_raw[ch];
}
