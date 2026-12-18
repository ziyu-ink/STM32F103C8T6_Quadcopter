#include "beep.h"
#include "main.h"

/* BEEP_On：响（低电平响） */
void BEEP_On(void)
{
    HAL_GPIO_WritePin(BEEP_GPIO_Port, BEEP_Pin, RESET);
}

/* BEEP_Off：不响（高电平不响） */
void BEEP_Off(void)
{
    HAL_GPIO_WritePin(BEEP_GPIO_Port, BEEP_Pin, SET);
}

/* BEEP_Toggle：翻转对应电平使得更改蜂鸣器状态 */
void BEEP_Toggle(void)
{
    HAL_GPIO_TogglePin(BEEP_GPIO_Port, BEEP_Pin);
}
