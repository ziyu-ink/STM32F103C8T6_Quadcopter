#include "ui.h"
#include "oled.h"
#include "oled_font.h"
#include "nrf_link.h"
#include "ano_protocol.h"
#include "stick.h"
#include "adc_port.h"
#include "fw_version.h"
#include "param.h"
#include <stdio.h>

#define UI_REFRESH_PERIOD_MS 100 // 界面刷新周期（10Hz）
#define UI_LOW_BATTERY_PERCENT 20 // 低电告警阈值（%）
#define UI_BLINK_PERIOD_MS 500 // 低电闪烁半周期
#define UI_BOOT_SPLASH_MS    1500 // 开机画面停留时间
#define UI_BATTERY_SAG_A         98   // 压降拟合二次项系数（0.01V）：压降 = B·x - A·x²
#define UI_BATTERY_SAG_B         165  // 压降拟合一次项系数（2026-12-19 标定：半油门压降0.58，满油门压降取两轮平均0.67）
#define UI_BATTERY_FULL_X100     435  // LiHV 满电（0.01V），补偿后电压限幅用

static uint32_t s_last_refresh_ms = 0;  // 上次刷新时刻
static uint8_t  s_last_page = 0xFF;     // 上一拍界面号（换页时清屏用）
static int32_t s_fc_bat_acc = 0; // 机电量慢滤波累加器（= 滤波电压0.01V × 32，放大存以消整数除法死区）

/**
 * @brief  电压（0.01V 单位）格式化为 "3.99V"，手工拼避开 printf 补零坑
 * @param  
 * @retval 
 * @note   
 */
static void UI_Format_Voltage(char *buf, uint16_t v_x100)
{
    uint16_t integer = v_x100 / 100;
    uint16_t decimal = v_x100 % 100;
    snprintf(buf, 8, "%d.%d%dV", integer, decimal / 10, decimal % 10);
}

/**
 * @brief  带符号的 ×100 整数格式化为 1 位小数，如 -140 → "-1.4"
 * @param  
 * @retval 
 * @note   
 */
static void UI_Format_Signed_X100(char *buf, int32_t v_x100)
{
    char *p = buf;
    char tmp[10];
    uint8_t n = 0;
    int32_t integer, decimal;

    if (v_x100 < 0)
    {
        *p++ = '-';
        v_x100 = -v_x100;
    }
    integer = v_x100 / 100;
    decimal = (v_x100 % 100) / 10;
    if (integer > 9999) integer = 9999; // 超宽限幅：最多 4 位整数，buf[8] 一定装得下

    do { tmp[n++] = (char)('0' + integer % 10); integer /= 10; } while (integer); // 倒序入栈
    while (n) *p++ = tmp[--n]; // 正序弹出
    *p++ = '.';
    *p++ = (char)('0' + decimal);
    *p = '\0';
}

/**
 * @brief  电量百分比：plane=1 用 LiHV（3.50~4.35V），plane=0 用普通锂电（3.50~4.20V）
 * @param  
 * @retval 
 * @note   
 */
static uint8_t UI_Battery_Percent(uint16_t v_x100, uint8_t plane)
{
    uint16_t full = plane ? 435 : 420; // 满电（0.01V）
    if (v_x100 <= 350)
    {
        return 0;
    }
    if (v_x100 >= full)
    {
        return 100;
    }
    return (uint8_t)(((uint32_t)(v_x100 - 350) * 100) / (full - 350));
}

/**
 * @brief  本机电池电压（0.01V）：旧厂家公式，分压比 2:1 + 二极管压降补偿 0.04V
 * @param  
 * @retval 
 * @note   
 */
static uint16_t UI_Rc_Battery_X100(void)
{
    uint16_t raw_vbat = ADC_Port_Read_Raw(ADC_CH_VBAT);
    uint16_t raw_vref = ADC_Port_Read_Raw(ADC_CH_VREFINT);
    if (raw_vref == 0)
    {
        return 0;
    }
    return (uint16_t)((uint32_t)240 * raw_vbat / raw_vref + 4);
}

/**
 * @brief  画一组电量：标签字 + 小字电压 + 小字百分比；低于 20% 时数值闪烁
 * @param  x_percent     百分比文本左上角横坐标（"100%"宽 24 像素，右侧布局给 104）
 * @param  v_x100        显示用电压（0.01V，实时值）
 * @param  v_percent_x100 百分比用电压（0.01V，可传慢滤波值，无慢滤波就传与 v_x100 相同）
 * @retval 
 * @note   
 */
static void UI_Show_Battery(uint8_t x_label, uint8_t x_percent, uint8_t font_index, uint16_t v_x100, uint16_t v_percent_x100, uint8_t plane, uint32_t now_ms)
{
    uint8_t percent = UI_Battery_Percent(v_percent_x100, plane);
    char buf[8] = {0};

    OLED_Show_CH(x_label, 16, oled_jikong_1616font, font_index, 1);
    if (percent < UI_LOW_BATTERY_PERCENT && ((now_ms / UI_BLINK_PERIOD_MS) & 1))
    {
        return;
    }
    UI_Format_Voltage(buf, v_x100);
    OLED_Show_String(x_label + 16, 20, (const uint8_t*)buf, 8, 1);
    snprintf(buf, 8, "%d%%", percent);
    OLED_Show_String(x_percent, 20, (const uint8_t *)buf, 8, 1);
}

/**
 * @brief  界面 0：飞行主界面（信号 / 双电量 / 姿态 / 模式）
 * @param  
 * @retval 
 * @note   
 */
static void UI_Page_Flight(uint32_t now_ms)
{
    uint8_t connection = NRF_LINK_Is_Connected();
    char buf[40] = {0}; // 姿态行最长 4×7+3空格+1字母=32，留足余量

    OLED_Show_CH(0, 0, oled_shangxia_1616font, 0, 1);
    OLED_Show_Number(16, 0, NRF_LINK_Get_Fc_Rssi(), 3, 16);
    OLED_Show_Char(40, 0, '%', 16, 1);

    OLED_Show_CH(48, 0, oled_shangxia_1616font, 1, 1);
    OLED_Show_Number(64, 0, NRF_LINK_Get_Rx_Rate(), 3, 16);
    OLED_Show_Char(88, 0, '%', 16, 1);

    OLED_Show_CH_String(96, 0, connection && g_ano_rx.armed ? oled_jiesuo_1616font : oled_jiasuo_1616font, 2, 1);

    /* 第 1 行：飞机电量 + 遥控器电量 */
    if (connection)
    {
        /* 油门压降补偿（静置电压估算）：带载时电压被拉低，按油门开度把压降加回去再算百分比；
           纯整数运算，p 为油门开度千分比 0~1000 */
        uint16_t ch[10];
        STICK_Get_RC(ch);
        uint32_t p = (ch[0] > 1000) ? (uint32_t)(ch[0] - 1000) : 0;
        if (p > 1000)
        {
            p = 1000;
        }
        uint16_t v_comp = g_ano_rx.voltage + (uint16_t)((UI_BATTERY_SAG_B * p - UI_BATTERY_SAG_A * p * p / 1000) / 1000);
        if (v_comp > UI_BATTERY_FULL_X100)
        {
            v_comp = UI_BATTERY_FULL_X100;
        }
        /* 慢速滤波：百分比不被油门瞬间压降带跳，时间常数约 3 秒（100ms 周期 / 32）；
           累加器按 ×32 放大存储，避免整数除法在差值 <32 时除出 0 形成死区 */
        if (s_fc_bat_acc == 0)
        {
            s_fc_bat_acc = (int32_t)v_comp * 32;
        }
        s_fc_bat_acc += (int32_t)v_comp - s_fc_bat_acc / 32;
        UI_Show_Battery(0, 46, 0, g_ano_rx.voltage, (uint16_t)(s_fc_bat_acc / 32), 1, now_ms);
    }
    else
    {
        OLED_Show_CH(0, 16, oled_jikong_1616font, 0, 1);
        OLED_Show_String(16, 20, (const uint8_t *)"--", 8, 1);
    }
    UI_Show_Battery(64, 104, 1, UI_Rc_Battery_X100(), UI_Rc_Battery_X100(), 0, now_ms);

    /* 第 2 行：姿态（横滚 俯仰 偏航 度）+ 高度（米） */
    OLED_Show_CH(0, 32, oled_zi_1616font, 0, 1);
    if (connection)
    {
        char roll[8] = {0}, pitch[8] = {0}, yaw[8] = {0}, height[8] = {0};
        UI_Format_Signed_X100(roll, g_ano_rx.roll);
        UI_Format_Signed_X100(pitch, g_ano_rx.pitch);
        UI_Format_Signed_X100(yaw, g_ano_rx.yaw);
        UI_Format_Signed_X100(height, g_ano_rx.altitude); // 厘米÷100=米，同一换算
        snprintf(buf, sizeof(buf), "%s %s %s %sM", roll, pitch, yaw, height);
        OLED_Show_String(16, 36, (const uint8_t *)buf, 8, 1);
    }
    else
    {
        OLED_Show_String(16, 36, (const uint8_t *)"--", 8, 1);
    }
    /* 第 3 行：模式词位（定高/定点/无头/抛飞 亮谁谁显示，全灭显示自稳） */
    if (connection && g_ano_rx.fc_ctrl_flags)
    {
        if (g_ano_rx.fc_ctrl_flags & (1 << 0))
        {
            OLED_Show_CH_String(0, 48, oled_dinggao_1616font, 2, 1);
        }
        if (g_ano_rx.fc_ctrl_flags & (1 << 2))
        {
            OLED_Show_CH_String(32, 48, oled_dingdian_1616font, 2, 1);
        }
        if (g_ano_rx.fc_ctrl_flags & (1 << 3))
        {
            OLED_Show_CH_String(64, 48, oled_wutou_1616font, 2, 1);
        }
        if (g_ano_rx.fc_ctrl_flags & (1 << 4))
        {
            OLED_Show_CH_String(96, 48, oled_paofei_1616font, 2, 1);
        }
    }
    else if (connection)
    {
        OLED_Show_CH_String(48, 48, oled_ziwen_1616font, 2, 1);
    }
}



/**
 * @brief  界面 1：摇杆监视（原始=校准微调前 / 发送=实际发出；底行左 AUX1~6 高低态）
 * @param
 * @retval
 * @note   数值固定顺序：第一行 T Y，第二行 R P；对频/校准中右下角出角标
 */
static void UI_Page_Stick(void)
{
    uint16_t raw[10], send[10];
    char buf[24] = {0};

    STICK_Get_RC_Raw(raw);
    STICK_Get_RC(send);

    OLED_Show_CH_String(0, 0, oled_yuanshi_1616font, 2, 1);
    snprintf(buf, sizeof(buf), "%d %d", raw[0], raw[1]);
    OLED_Show_String(32, 4, (const uint8_t *)buf, 8, 1);
    snprintf(buf, sizeof(buf), "%d %d", raw[2], raw[3]);
    OLED_Show_String(32, 20, (const uint8_t *)buf, 8, 1);

    OLED_Show_CH_String(0, 32, oled_fasong_1616font, 2, 1);
    snprintf(buf, sizeof(buf), "%d %d", send[0], send[1]);
    OLED_Show_String(32, 36, (const uint8_t *)buf, 8, 1);
    snprintf(buf, sizeof(buf), "%d %d", send[2], send[3]);
    OLED_Show_String(68, 52, (const uint8_t *)buf, 8, 1);

    /* 底行左侧：AUX1~6 高低态（1=2000 0=1000），与 KEY 位图同风格 */
    for (uint8_t i = 0; i < 6; i++)
    {
        buf[i] = (send[4 + i] >= 1500) ? '1' : '0';
    }
    buf[6] = '\0';
    OLED_Show_String(0, 52, (const uint8_t *)"AUX", 8, 1);
    OLED_Show_String(24, 52, (const uint8_t *)buf, 8, 1);

    /* 对频/校准角标（校准优先） */
    if (STICK_Is_Calibrating())
    {
        OLED_Show_CH_String(96, 32, oled_jiaozhun_1616font, 2, 1);
    }
    else if (NRF_LINK_Is_Pairing())
    {
        OLED_Show_CH_String(96, 32, oled_duipin_1616font, 2, 1);
    }
}

/**
 * @brief  界面 2：中文菜单（对频 / 摇杆校准 / 恢复默认参数）
 * @param
 * @retval
 * @note   KEY_3 上移 / KEY_5 下移 / KEY_8 确认（按键路由在 STICK）
 */
static void UI_Page_Menu(void)
{
    uint8_t cursor = STICK_Get_Menu_Cursor();

    OLED_Show_CH_String(48, 0, oled_caidan_1616font, 2, 1);

    OLED_Show_CH_String(16, 16, oled_duipin_1616font, 2, 1);
    OLED_Show_CH_String(16, 32, oled_yaogan_1616font, 2, 1);
    OLED_Show_CH_String(48, 32, oled_jiaozhun_1616font, 2, 1);
    OLED_Show_CH_String(16, 48, oled_huifu_1616font, 2, 1);
    OLED_Show_CH_String(48, 48, oled_moren_1616font, 2, 1);
    OLED_Show_CH_String(80, 48, oled_canshu_1616font, 2, 1);

    OLED_Show_Char(0, (uint8_t)(16 + cursor * 16), '>', 16, 1);
}

/**
 * @brief  界面 3：系统信息（频道 / 收包率 / 运行时间；对频中底行提示）
 * @param
 * @retval
 * @note
 */
static void UI_Page_Sys(uint32_t now_ms)
{
    char buf[16] = {0};

    OLED_Show_CH_String(0, 0, oled_pindao_1616font, 2, 1);
    snprintf(buf, sizeof(buf), "%d", g_param.nrf_channel);
    OLED_Show_String(32, 4, (const uint8_t *)buf, 8, 1);

    OLED_Show_CH_String(0, 16, oled_shoubaolv_1616font, 3, 1);
    snprintf(buf, sizeof(buf), "%d%%", NRF_LINK_Get_Rx_Rate());
    OLED_Show_String(48, 20, (const uint8_t *)buf, 8, 1);

    OLED_Show_CH_String(0, 32, oled_yunxing_1616font, 2, 1);
    uint32_t sec = now_ms / 1000;
    snprintf(buf, sizeof(buf), "%d:%d%d", (int)(sec / 60), (int)((sec % 60) / 10), (int)(sec % 10));
    OLED_Show_String(32, 36, (const uint8_t *)buf, 8, 1);

    if (NRF_LINK_Is_Pairing())
    {
        OLED_Show_CH_String(0, 48, oled_duipin_1616font, 2, 1);
    }
}

/**
 * @brief  界面 4：本机芯片信息（型号 / 内核 / 闪存 / 固件版本）
 * @param
 * @retval
 * @note   硬件信息为固定字符串，换主控时改这里
 */
static void UI_Page_Chip(void)
{
    char buf[24] = {0};

    OLED_Show_CH_String(0, 0, oled_xinpian_1616font, 2, 1);
    OLED_Show_String(32, 4, (const uint8_t *)"STM32F103C8T6", 8, 1);

    OLED_Show_CH_String(0, 16, oled_neihe_1616font, 2, 1);
    OLED_Show_String(32, 20, (const uint8_t *)"Cortex-M3 72MHz", 8, 1);

    OLED_Show_CH_String(0, 32, oled_shancun_1616font, 2, 1);
    OLED_Show_String(32, 36, (const uint8_t *)"64KB", 8, 1);

    OLED_Show_CH_String(0, 48, oled_gujian_1616font, 2, 1);
    snprintf(buf, sizeof(buf), "V%s %d.%d", FW_VERSION_STR, FW_BUILD_MONTH, FW_BUILD_DAY);
    OLED_Show_String(32, 52, (const uint8_t *)buf, 8, 1);
}

/**
 * @brief  界面 5：飞控信息（固件 / 芯片 / 闪存 / 传感器与低电点亮显示）
 * @param
 * @retval
 * @note   数据源为飞控 0xE1 系统信息帧；断链只显示 "--"；没装的传感器不显示
 */
static void UI_Page_Fc(void)
{
    char buf[24] = {0};

    if (!NRF_LINK_Is_Connected())
    {
        OLED_Show_String(0, 4, (const uint8_t *)"--", 8, 1);
        return;
    }
    OLED_Show_CH_String(0, 0, oled_gujian_1616font, 2, 1);
    snprintf(buf, sizeof(buf), "V%d.%d.%d %d.%d", g_ano_rx.fc_ver_major, g_ano_rx.fc_ver_minor,
             g_ano_rx.fc_ver_patch, g_ano_rx.fc_build_month, g_ano_rx.fc_build_day);
    OLED_Show_String(32, 4, (const uint8_t *)buf, 8, 1);

    OLED_Show_CH_String(0, 16, oled_xinpian_1616font, 2, 1);
    if (g_ano_rx.fc_mcu_id == 1)
    {
        OLED_Show_String(32, 20, (const uint8_t *)"STM32F103C8T6", 8, 1);
    }
    else
    {
        snprintf(buf, sizeof(buf), "ID:%d", g_ano_rx.fc_mcu_id);
        OLED_Show_String(32, 20, (const uint8_t *)buf, 8, 1);
    }

    OLED_Show_CH_String(0, 32, oled_shancun_1616font, 2, 1);
    snprintf(buf, sizeof(buf), "%dKB", g_ano_rx.fc_flash_kb);
    OLED_Show_String(32, 36, (const uint8_t *)buf, 8, 1);

    /* 底行：传感器/告警按位点亮（没装不显示） */
    if (g_ano_rx.fc_sensor_mask & (1 << 1))
    {
        OLED_Show_CH_String(0, 48, oled_qiya_1616font, 2, 1);
    }
    if (g_ano_rx.fc_sensor_mask & (1 << 2))
    {
        OLED_Show_CH_String(32, 48, oled_guangliu_1616font, 2, 1);
    }
    if (g_ano_rx.fc_sensor_mask & (1 << 0))
    {
        OLED_Show_CH_String(64, 48, oled_tuoluo_1616font, 2, 1);
    }
    if (g_ano_rx.fc_ctrl_flags & (1 << 1))
    {
        OLED_Show_CH_String(96, 48, oled_didian_1616font, 2, 1);
    }
}

/* UI_Init：UI界面初始化 */
void UI_Init(void)
{
    /* 开机画面：鲻鱼 + 版本号，停留 UI_BOOT_SPLASH_MS 后被正常界面覆盖 */
    char buf[16] = {0};
    OLED_Clear();
    OLED_Show_CH_String(48, 8, oled_ziyu_1616font, 2, 1);
    snprintf(buf, sizeof(buf), "FW V%s", FW_VERSION_STR);
    OLED_Show_String(44, 40, (const uint8_t *)buf, 16, 1);
    OLED_Refresh_Gram();
}

/* UI_Task：界面刷新任务（内部 100ms 限频） */
void UI_Task(uint32_t now_ms)
{
    /* 开机画面停留期不刷新 */
    if (now_ms < UI_BOOT_SPLASH_MS)
    {
        return;
    }
    if (now_ms - s_last_refresh_ms < UI_REFRESH_PERIOD_MS)
    {
        return;
    }
    s_last_refresh_ms = now_ms;

    uint8_t page = STICK_Get_UI_Page();
    if (page != s_last_page)
    {
        OLED_Clear();
        s_last_page = page;
    }

    OLED_Clear_Gram();
    switch (page)
    {
        case 0:
            UI_Page_Flight(now_ms);
            break;
        case 1:
            UI_Page_Stick();
            break;
        case 2:
            UI_Page_Menu();
            break;
        case 3:
            UI_Page_Sys(now_ms);
            break;
        case 4:
            UI_Page_Chip();
            break;
        case 5:
            UI_Page_Fc();
            break;
        default:
            break;
    }
    OLED_Refresh_Gram();
}
