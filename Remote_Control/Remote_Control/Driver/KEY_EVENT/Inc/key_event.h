#ifndef __KEY_EVENT_H__
#define __KEY_EVENT_H__

#include <stdint.h>
#include "key.h"

/*
 * KEY_EVENT 模块：按键消抖与事件识别（Driver 层）。
 * 用法：每 10ms 调 KEY_EVENT_Scan；业务层用 IsDown 查状态、Get 取事件。
 * 时序：消抖 2 拍（20ms），短按 2~100 拍，长按 200 拍（2s）触发一次。
 * 注意：本模块只输出"哪个键发生了什么"，不含任何按键功能定义。
 */

/* 事件类型 */
#define KEY_EVENT_NONE  0 // 无事件
#define KEY_EVENT_SHORT 1 // 短按（松手时判定）
#define KEY_EVENT_LONG  2 // 长按 2 秒（按住到达即触发一次）

/**
 * @brief  按键扫描（每 10ms 调用一次）
 * @param  无
 * @retval 无
 * @note  无 
 */
void KEY_EVENT_Scan(void);

/**
 * @brief  读取消抖后的按键状态
 * @param  id 按键编号（KEY_3 ~ KEY_15）
 * @retval 1 按下 / 0 松开
 * @note   无
 */
uint8_t KEY_EVENT_IsDown(KEY_ID_t id);

/**
 * @brief  取走按键事件（读后清零）
 * @param  id 按键编号
 * @retval KEY_EVT_NONE / KEY_EVT_SHORT / KEY_EVT_LONG
 * @note   无
 */
uint8_t KEY_EVENT_Get(KEY_ID_t id);

#endif // __KEY_EVENT_H__
