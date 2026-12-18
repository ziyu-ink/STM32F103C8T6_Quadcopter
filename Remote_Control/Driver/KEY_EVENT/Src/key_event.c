#include "key_event.h"
#include "key.h"
#include <stdint.h>

#define KEY_DEBOUNCE_TICKS 2 // 消抖：连续 2 拍（20ms）才确认
#define KEY_SHORT_MAX 100 // 短按上限：100 拍（1s）
#define KEY_LONG_TICKS 200 // 长按：200 拍（2s）

/* 每个按键的运行状态 */
static uint8_t s_cnt[KEY_NUM]; // 已确认的连续按下拍数
static uint8_t s_down[KEY_NUM]; // 消抖后的按下状态
static uint8_t s_event[KEY_NUM]; // 待领取的事件
static uint8_t s_long_fired[KEY_NUM]; // 长按已发标志（防止按住狂发）

/* KEY_EVENT_Scan：每 10ms 一拍，推进全部按键的消抖与长短按判定 */
void KEY_EVENT_Scan(void)
{
    for (uint8_t i = 0; i < KEY_NUM; i++)
    {
        if (KEY_Read((KEY_ID_t)i)) // 读到按下
        {
            if (s_cnt[i] < KEY_LONG_TICKS + 10) // 封顶防溢出
            {
                s_cnt[i]++;
            }

            if (s_cnt[i] >= KEY_DEBOUNCE_TICKS)
            {
                s_down[i] = 1; // 消抖通过，确认按下
            }

            if (s_cnt[i] == KEY_LONG_TICKS && s_long_fired[i] == 0)
            {
                s_event[i] = KEY_EVENT_LONG; // 到 2s 这一刻发一次
                s_long_fired[i] = 1;
            }
        }
        else // 读到松开
        {
            if (s_down[i]) // 之前确认按下过 → 结算
            {
                if (s_cnt[i] >= KEY_DEBOUNCE_TICKS && s_cnt[i] <= KEY_SHORT_MAX)
                {
                    s_event[i] = KEY_EVENT_SHORT; // 短按在松手时判定
                }
                // 超过 100 拍松手：什么都不发（那是一次长按过的）
            }
            s_cnt[i] = 0;
            s_down[i] = 0;
            s_long_fired[i] = 0;
        }
    }
}

/* KEY_EVENT_IsDown：读取消抖后状态 */
uint8_t KEY_EVENT_IsDown(KEY_ID_t id)
{
    if (id >= KEY_NUM)
    {
        return 0;
    }
    return s_down[id];
}

/* KEY_EVENT_Get：取走事件，读后清零 */
uint8_t KEY_EVENT_Get(KEY_ID_t id)
{
    uint8_t evt = 0;

    if (id >= KEY_NUM)
    {
        return KEY_EVENT_NONE;
    }
    evt = s_event[id];
    s_event[id] = KEY_EVENT_NONE;

    return evt;
}
