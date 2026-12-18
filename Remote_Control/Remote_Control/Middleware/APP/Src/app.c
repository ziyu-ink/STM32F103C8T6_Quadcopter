#include "app.h"
#include "fw_version.h"
#include "dwt.h"
#include "led.h"
#include "key.h"
#include "beep.h"
#include "adc_port.h"
#include "oled.h"
#include "key_event.h"
#include "usb_hid.h"
#include "param.h"
#include "ano_protocol.h"
#include "nrf24l01.h"
#include "nrf_link.h"
#include "stick.h"
#include "ui.h"
#include <stdio.h>

/* APP_Init：上电初始化 + 启动横幅 */
void APP_Init(void)
{
    DWT_Init();
    ADC_Port_Init();
    OLED_Init();
    printf("Remote_Control FW V%s, build 20%d-%d-%d\r\n", FW_VERSION_STR,
           FW_BUILD_YEAR, FW_BUILD_MONTH, FW_BUILD_DAY);
    printf("PARAM Load = %d\r\n", PARAM_Load());
    printf("ch=%d en=%d rol=%d pit=%d thr=%d yaw=%d zr=%d zp=%d zy=%d\r\n",
           g_param.nrf_channel, g_param.offset_en,
           g_param.offset_roll, g_param.offset_pitch,
           g_param.offset_throttle, g_param.offset_yaw,
           g_param.z_offset_roll, g_param.z_offset_pitch,
           g_param.z_offset_yaw);
    printf("NRF Init = %d, ch = %d\r\n",
           NRF24L01_Init(g_param.nrf_channel), g_param.nrf_channel);
    UI_Init();
}

/* APP_Task：四档节拍调度（2ms USB / 10ms 按键摇杆 / 20ms 链路界面 / 1s 心跳） */
void APP_Task(void)
{
    /* ---- 2ms 节拍：USB HID 收发 ---- */
    static uint32_t tick_2ms = 0;
    if (DWT_Get_Ms() - tick_2ms >= 2)
    {
        tick_2ms = DWT_Get_Ms();
        USB_HID_Task();

        /* 收包回显：收到什么打印什么，并原样发回电脑 */
        uint8_t buf[63];
        uint8_t n = USB_HID_Read(buf);
        if (n > 0)
        {
            printf("HID RX %d:", n);
            for (uint8_t i = 0; i < n; i++) printf(" %02X", buf[i]);
            printf("\r\n");
            USB_HID_Add_Data(buf, n);
        }
    }

    /* ---- 10ms 节拍：按键扫描 + 摇杆业务（事件打印在 STICK 消费后读残留，只作调试） ---- */
    static uint32_t tick_10ms = 0;
    if (DWT_Get_Ms() - tick_10ms >= 10)
    {
        tick_10ms = DWT_Get_Ms();
        KEY_EVENT_Scan();
        STICK_Task(DWT_Get_Ms());
    }

    /* ---- 20ms 节拍：链路调度 + 界面刷新 ---- */
    static uint32_t tick_20ms = 0;
    if (DWT_Get_Ms() - tick_20ms >= 20)
    {
        tick_20ms = DWT_Get_Ms();
        NRF_LINK_Task(DWT_Get_Ms());

        /* 蓝灯 = 链路连接状态：500ms 内收到过合法回传帧就亮，断链灭 */
        if (NRF_LINK_Is_Connected())
        {
            LED_Set(LED_Blue);
        }
        else
        {
            LED_Reset(LED_Blue);
        }

        UI_Task(DWT_Get_Ms());
    }

    /* ---- 1s 节拍：心跳灯 + 状态打印 ---- */
    static uint32_t tick_1s = 0;
    if (DWT_Get_Ms() - tick_1s >= 1000)
    {
        tick_1s = DWT_Get_Ms();
        LED_Toggle(LED_Red);

        /* 状态位图：10 位，1=消抖后确认按住 */
        printf("KEY down: ");
        for (uint8_t i = 0; i < KEY_NUM; i++)
            printf("%d", KEY_EVENT_IsDown(i));
        printf("\r\n");

        printf("link conn=%d rate=%d%% rssi_fc=%d cnt=%d id=0x%02X\r\n",
               NRF_LINK_Is_Connected(), NRF_LINK_Get_Rx_Rate(),
               NRF_LINK_Get_Fc_Rssi(), (int)g_ano_rx.rx_frame_cnt, g_ano_rx.last_id);

        /* 发送值核对：标准序 THR YAW ROL PIT AUX1~6 */
        uint16_t tx_ch[10];
        STICK_Get_RC(tx_ch);
        printf("tx T=%d Y=%d R=%d P=%d AUX=%d,%d,%d,%d,%d,%d\r\n",
               tx_ch[0], tx_ch[1], tx_ch[2], tx_ch[3],
               tx_ch[4], tx_ch[5], tx_ch[6], tx_ch[7], tx_ch[8], tx_ch[9]);

        /* 回传内容核对（原始整数：电压×100=V，姿态×100=度，高度 cm） */
        printf("fc Vx100=%d att_x100=%d,%d,%d alt_cm=%d model=%d armed=%d\r\n",
               g_ano_rx.voltage, g_ano_rx.roll, g_ano_rx.pitch, g_ano_rx.yaw,
               (int)g_ano_rx.altitude, g_ano_rx.fly_model, g_ano_rx.armed);
    }
}
