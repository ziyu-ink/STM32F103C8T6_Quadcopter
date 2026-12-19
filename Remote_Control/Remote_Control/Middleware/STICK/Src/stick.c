#include "stick.h"
#include "adc_port.h"
#include "key.h"
#include "key_event.h"
#include "param.h"
#include "nrf_link.h"
#include "beep.h"
#include "led.h"
#include <stdint.h>

#define STICK_FILTER_NUM 10 // 滑动窗口滤波
#define STICK_DEADBAND_RANGE 20 // 死区范围
#define STICK_CAL_SAMPLES 50 // 校准采样拍数
#define TRIM_STEP 10 // 微调步进
#define STICK_BEEP_PERIOD_MS 500 // 蜂鸣器翻转周期（响/停各 500ms 算一声）
#define STICK_UI_PAGE_NUM 6 // 界面个数

/* 通道值（命名字段，打包时按标准序） */
typedef struct
{
    int32_t throttle, yaw, roll, pitch;
    int32_t aux1, aux2, aux3, aux4, aux5, aux6;
} STICK_RC_t;

static STICK_RC_t s_rc = {1000, 1500, 1500, 1500, 1000, 1000, 1000, 1000, 1000, 1000};
static int32_t s_raw[4] = {1000, 1500, 1500, 1500}; // 微调/校准前的原始通道值缓存（THR YAW ROL PIT）

#define STICK_MENU_NUM 3 // 菜单项个数（界面 2：对频/摇杆校准/恢复默认参数）
static uint8_t s_menu_cursor = 0; // 菜单光标（界面 2 用）

/* 滑动滤波窗口（四通道共用深度 10 的环形和） */
static int32_t s_sum[4] = {0};
static int32_t s_old[4][STICK_FILTER_NUM] = {{0}};
static uint8_t s_filter_idx = 0;

static uint8_t s_ui_page = 0; // 界面号
static uint8_t s_beep_cnt = 0; // 蜂鸣器剩余响拍数（非阻塞蜂鸣）
static uint32_t s_beep_ms = 0; // 上次蜂鸣翻转时刻

/* 校准状态机 */
static uint8_t s_cal_cnt = 0; // 已采样拍数（0=未校准中）
static int32_t s_cal_sum[4] = {0};

/**
 * @brief  滑动平均滤波
 * @param  ch_idx 通道索引
 * @param  value 最新采样值
 * @retval 滤波后的平均值
 * @note   丢最旧、存最新、输出平均
 */
static int32_t STICK_Filter(uint8_t ch_idx, int32_t value)
{
    s_sum[ch_idx] -= s_old[ch_idx][s_filter_idx];
    s_old[ch_idx][s_filter_idx] = value;
    s_sum[ch_idx] += value;
    return  s_sum[ch_idx] / STICK_FILTER_NUM;
}

/**
 * @brief  限幅 1000~2000
 * @param  v 输入值
 * @retval 限制过后的值
 * @note   无
 */
static int32_t STICK_Clamp(int32_t v)
{
    return (v > 2000) ? 2000 : ((v < 1000) ? 1000 : v);
}

/**
 * @brief  死区校正
 * @param  v 输入值
 * @retval 校正后的值
 * @note   无
 */
static int32_t STICK_Deadband(int32_t v)
{
    return (v > (1500 - (STICK_DEADBAND_RANGE / 2)) && v < (1500 + (STICK_DEADBAND_RANGE / 2)) ? 1500 : v);
}

/**
 * @brief  蜂鸣 N 次
 * @param  times 蜂鸣器响几下
 * @retval 无
 * @note   非阻塞：置计数，Task 里每拍翻转；响+停算一次
 */
static void STICK_Beep(uint8_t times)
{
    s_beep_cnt = times * 2;
}

/**
 * @brief  摇杆校准
 * @param  throttle 油门（校准时物理位置为最低位置）
 * @param  yaw 偏航（校准时物理位置自然回中）
 * @param  roll 横滚（校准时物理位置自然回中）
 * @param  pitch 俯仰（校准时物理位置自然回中）
 * @retval 无
 * @note   清零 offset → 采 50 拍平均 → 存 offset/z_offset → 保存；摇杆的机械中位不一定是电中位。校准就是把"当前静止时的读数"记为基准（offset），以后每次输出都减掉它；z_offset 是"出厂零位"——微调调到和它相等说明回到了校准点。
 */
static void STICK_Calibrate(int32_t throttle, int32_t yaw, int32_t roll, int32_t pitch)
{
    s_cal_sum[0] += throttle;
    s_cal_sum[1] += yaw;
    s_cal_sum[2] += roll;
    s_cal_sum[3] += pitch;

    if (s_cal_cnt >= STICK_CAL_SAMPLES) // 采满 50 拍：结算保存
    {
        g_param.offset_throttle = s_cal_sum[0] / STICK_CAL_SAMPLES - 1000;
        g_param.offset_yaw = s_cal_sum[1] / STICK_CAL_SAMPLES - 1500;
        g_param.offset_roll = s_cal_sum[2] / STICK_CAL_SAMPLES - 1500;
        g_param.offset_pitch = s_cal_sum[3] / STICK_CAL_SAMPLES - 1500;
        g_param.z_offset_yaw = g_param.offset_yaw;
        g_param.z_offset_roll = g_param.offset_roll;
        g_param.z_offset_pitch = g_param.offset_pitch;
        PARAM_Save();
        s_cal_cnt = 0;
        STICK_Beep(2);
    }
}

/* STICK_Start_Calibration：启动摇杆校准（清零 offset，从第 1 拍开始采样，采满 50 拍自动结算保存） */
static void STICK_Start_Calibration(void)
{
    g_param.offset_throttle = 0;
    g_param.offset_yaw = 0;
    g_param.offset_roll = 0;
    g_param.offset_pitch = 0;
    s_cal_cnt = 1;
    s_cal_sum[0] = s_cal_sum[1] = s_cal_sum[2] = s_cal_sum[3] = 0;
}

/* STICK_Task：每 10ms 一拍 */
void STICK_Task(uint32_t now_ms)
{
    /* ADC → 原始通道值（校准中用未减 offset 的值） */
    int32_t throttle = 1000 + ADC_Port_Read_Raw(ADC_CH_THROTTLE) / 4;
    int32_t yaw = 1000 + ADC_Port_Read_Raw(ADC_CH_YAW) / 4;
    int32_t roll = 2000 - ADC_Port_Read_Raw(ADC_CH_ROLL) / 4; // ROL 反向
    int32_t pitch = 1000 + ADC_Port_Read_Raw(ADC_CH_PITCH) / 4;

    /* 缓存原始值（微调/校准前），供界面 1 对照显示 */
    s_raw[0] = throttle;
    s_raw[1] = yaw;
    s_raw[2] = roll;
    s_raw[3] = pitch;

    /* 校准状态机介入 */
    if (s_cal_cnt > 0)
    {
        STICK_Calibrate(throttle, yaw, roll, pitch);
        if (s_cal_cnt > 0) // 采满 50 拍时结算函数已把 s_cal_cnt 清零，只有未结算才继续计数
        {
            s_cal_cnt++;
        }
    }

    /* 减微调/零位偏移 */
    throttle -= g_param.offset_throttle;
    yaw -= g_param.offset_yaw;
    roll -= g_param.offset_roll;
    pitch -= g_param.offset_pitch;

    /* 滤波 + 死区 + 限幅 */
    s_rc.throttle = STICK_Clamp(STICK_Filter(0, throttle));
    s_rc.yaw = STICK_Clamp(STICK_Deadband(STICK_Filter(1, yaw)));
    s_rc.roll = STICK_Clamp(STICK_Deadband(STICK_Filter(2, roll)));
    s_rc.pitch = STICK_Clamp(STICK_Deadband(STICK_Filter(3, pitch)));
    s_filter_idx++;
    if (s_filter_idx >= STICK_FILTER_NUM)
    {
        s_filter_idx = 0;
    }

    /* 按键事务 → 业务 */
    for (uint8_t i = 0; i < KEY_NUM; i++)
    {
        uint8_t event = KEY_EVENT_Get(i);
        if (event == KEY_EVENT_SHORT)
        {
            /* 界面 2（菜单页）：KEY_3 上移 / KEY_5 下移 / KEY_8 确认，微调与 AUX 功能让位 */
            if (s_ui_page == 2 && (i == KEY_3 || i == KEY_5 || i == KEY_8))
            {
                if (i == KEY_3)
                {
                    s_menu_cursor = (s_menu_cursor == 0) ? (STICK_MENU_NUM - 1) : s_menu_cursor - 1;
                    STICK_Beep(1);
                }
                else if (i == KEY_5)
                {
                    s_menu_cursor = (s_menu_cursor >= (STICK_MENU_NUM - 1)) ? 0 : s_menu_cursor + 1;
                    STICK_Beep(1);
                }
                else // KEY_8 确认
                {
                    if (s_menu_cursor == 0)
                    {
                        NRF_LINK_Start_Pairing();
                        STICK_Beep(2);
                    }
                    else if (s_menu_cursor == 1)
                    {
                        STICK_Start_Calibration();
                    }
                    else
                    {
                        PARAM_Default();
                        PARAM_Save();
                        STICK_Beep(2);
                    }
                }
                continue; // 菜单页内这几个键不再走微调/AUX
            }
            switch (i)
            {
                case KEY_3:
                    g_param.offset_pitch -= TRIM_STEP;
                    break;
                case KEY_4:
                    g_param.offset_roll += TRIM_STEP; /* 横滚通道反向：offset 增大 → 通道减小 → 向左 */
                    break;
                case KEY_5:
                    g_param.offset_pitch += TRIM_STEP;
                    break;
                case KEY_6:
                    g_param.offset_roll -= TRIM_STEP; /* offset 减小 → 通道增大 → 向右 */
                    break;
                case KEY_7:
                    s_ui_page = (s_ui_page >= (STICK_UI_PAGE_NUM - 1)) ? 0 : s_ui_page + 1;
                    STICK_Beep(1);
                    break;
                case KEY_8:
                    s_rc.aux2 = (s_rc.aux2 >= 1500) ? 1000 : 2000;
                    STICK_Beep(1);
                    break;
                case KEY_11:
                    s_rc.aux3 = (s_rc.aux3 >= 1500) ? 1000 : 2000;
                    STICK_Beep(1);
                    break;
                case KEY_13:
                    s_rc.aux1 = (s_rc.aux1 >= 1500) ? 1000 : 2000;
                    STICK_Beep(1);
                    break;
                case KEY_14:
                    s_rc.aux4 = (s_rc.aux4 >= 1500) ? 1000 : 2000;
                    STICK_Beep(1);
                    break;
                case KEY_15:
                s_rc.aux5 = (s_rc.aux5 >= 1500) ? 1000 : 2000;
                STICK_Beep(1);
                break;
            }

            /* 微调回到校准零位：蜂鸣 2 声 */
            if (i >= KEY_3 && i <= KEY_6)
            {
                PARAM_Save();
            }
            if ((i == KEY_3 || i == KEY_5) && g_param.offset_pitch == g_param.z_offset_pitch)
            {
                STICK_Beep(2);
            }
            if ((i == KEY_4 || i == KEY_6) && g_param.offset_roll == g_param.z_offset_roll)
            {
                STICK_Beep(2);
            }
        }
        else if (event == KEY_EVENT_LONG)
        {
            if (i == KEY_7)
            {
                NRF_LINK_Start_Pairing();
                STICK_Beep(2);
            }
            else if (i == KEY_8)
            {
                STICK_Start_Calibration();
            }
        }
    }
    /* 打包喂链路（标准序 THROTTLE YAW ROLL PITCH） */
    uint16_t ch[10] = {
        (uint16_t)s_rc.throttle,
        (uint16_t)s_rc.yaw,
        (uint16_t)s_rc.roll,
        (uint16_t)s_rc.pitch,
        (uint16_t)s_rc.aux1,
        (uint16_t)s_rc.aux2,
        (uint16_t)s_rc.aux3,
        (uint16_t)s_rc.aux4,
        (uint16_t)s_rc.aux5,
        (uint16_t)s_rc.aux6
    };
    NRF_LINK_Set_RC(ch);

    /* 非阻塞蜂鸣：每 STICK_BEEP_PERIOD_MS 翻转一次，计数耗尽确保静音 */
    if (s_beep_cnt > 0 && (now_ms - s_beep_ms >= STICK_BEEP_PERIOD_MS))
    {
        s_beep_ms = now_ms;
        BEEP_Toggle();
        s_beep_cnt--;
        if (s_beep_cnt == 0)
        {
            BEEP_Off(); // 确保为 0 时静音，避免长鸣
        }
    }

    /* 校准中红灯闪烁（100ms 翻转） */
    static uint32_t s_led_ms = 0;
    if (s_cal_cnt > 0 && now_ms - s_led_ms >= 100)
    {
        s_led_ms = now_ms;
        LED_Toggle(LED_Red);
    }
}

/* 界面号（KEY_7 短按切换） */
uint8_t STICK_Get_UI_Page(void)
{
    return s_ui_page;
}

/* 校准进行中标志 */
uint8_t STICK_Is_Calibrating(void)
{
    return (s_cal_cnt > 0) ? 1 : 0;
}

/* STICK_Get_RC：取出当前 10 通道发送值（标准序 THROTTLE YAW ROLL PITCH AUX1~6） */
void STICK_Get_RC(uint16_t ch[10])
{
    ch[0] = (uint16_t)s_rc.throttle;
    ch[1] = (uint16_t)s_rc.yaw;
    ch[2] = (uint16_t)s_rc.roll;
    ch[3] = (uint16_t)s_rc.pitch;
    ch[4] = (uint16_t)s_rc.aux1;
    ch[5] = (uint16_t)s_rc.aux2;
    ch[6] = (uint16_t)s_rc.aux3;
    ch[7] = (uint16_t)s_rc.aux4;
    ch[8] = (uint16_t)s_rc.aux5;
    ch[9] = (uint16_t)s_rc.aux6;
}

/* STICK_Get_RC_Raw：取出微调/校准前的 10 通道原始值（AUX 无微调，与发送值相同） */
void STICK_Get_RC_Raw(uint16_t ch[10])
{
    ch[0] = (uint16_t)s_raw[0];
    ch[1] = (uint16_t)s_raw[1];
    ch[2] = (uint16_t)s_raw[2];
    ch[3] = (uint16_t)s_raw[3];
    ch[4] = (uint16_t)s_rc.aux1;
    ch[5] = (uint16_t)s_rc.aux2;
    ch[6] = (uint16_t)s_rc.aux3;
    ch[7] = (uint16_t)s_rc.aux4;
    ch[8] = (uint16_t)s_rc.aux5;
    ch[9] = (uint16_t)s_rc.aux6;
}

/* STICK_Get_Menu_Cursor：菜单光标位置（0 对频 / 1 摇杆校准 / 2 恢复默认参数） */
uint8_t STICK_Get_Menu_Cursor(void)
{
    return s_menu_cursor;
}
