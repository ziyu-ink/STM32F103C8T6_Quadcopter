#include "nrf_link.h"
#include "ano_protocol.h"
#include "nrf24l01.h"
#include "param.h"
#include <stdint.h>

#define LINK_LOST_TIMEOUT_MS 500 // 超过 500ms 没收到合法帧 = 断链
#define LINK_RATE_WINDOW_MS 1000 // 收包率统计窗口 1 秒
#define LINK_PAIR_STEP_MS 150 // 对频：每个频道停留 150ms

static uint16_t s_rc[10] = {1000, 1000, 1000, 1000, 1000, 1000, 1000, 1000, 1000, 1000}; // 待发通道值（默认全中位）
static uint32_t s_last_rx_ms = 0; // 最近一次收到合法帧的时间
static uint32_t s_win_start_ms = 0; // 统计窗口起点
static uint16_t s_win_tx = 0; // 窗口内发送帧数
static uint16_t s_win_rx = 0; // 窗口内收到帧数
static uint8_t s_rx_rate = 0; // 最新收包率 %
static uint8_t s_connected = 0; // 连接状态
static uint8_t s_pairing = 0; // 对频中标志
static uint8_t s_pair_ch = 0; // 当前扫描到的频道
static uint32_t s_pair_step_ms = 0; // 上次换频道的时间

/* NRF_LINK_Set_RC：更新待发通道值 */
void NRF_LINK_Set_RC(const uint16_t ch[10])
{
    for (uint8_t i = 0; i < 10; i++)
    {
        s_rc[i] = ch[i];
    }
}

/* NRF_LINK_Task：每 20ms 一拍，发一帧、收干回传、更新连接和统计 */
void NRF_LINK_Task(uint32_t now_ms)
{
    uint8_t frame[32] = {0};
    uint8_t rx[32] = {0};
    uint8_t m = 0;

    /* 对频状态机：每 150ms 换下一个频道 */
    if (s_pairing)
    {
        if (now_ms - s_pair_step_ms >= LINK_PAIR_STEP_MS)
        {
            s_pair_step_ms = now_ms;
            s_pair_ch = (s_pair_ch >= 125) ? 0 : s_pair_ch + 1;
            NRF24L01_Set_Channel(s_pair_ch);
        }
    }

    /* 组帧发送 */
    uint8_t n = ANO_PROTOCOL_Pack_RC(s_rc, frame);
    NRF24L01_Tx_Packet(frame, n);
    s_win_tx++;

    /* 收回传帧（一次可能多包） */
    uint8_t before = 0; // 本拍是否收到合法帧

    while ((m = NRF24L01_Rx_Packet(rx)) > 0)
    {
        if (ANO_PROTOCOL_Parse(rx, m) != 0)
        {
            s_win_rx++;
            before = 1;
        }
    }
    if (before != 0)
    {
        s_last_rx_ms = now_ms;

        if (s_pairing) // 对频成功：锁定当前频道并保存
        {
            s_pairing = 0;
            g_param.nrf_channel = s_pair_ch;
            PARAM_Save();
        }
    }

    /* 连接状态：超时未收到 = 断联 */
    s_connected = (now_ms - s_last_rx_ms <= LINK_LOST_TIMEOUT_MS) ? 1 : 0;

    /* 收包率：每秒结算一次 */
    if (now_ms - s_win_start_ms >= LINK_RATE_WINDOW_MS)
    {
        s_rx_rate = (s_win_tx > 0) ? (uint8_t)((uint32_t)s_win_rx * 100 / s_win_tx) : 0;
        s_win_tx = 0;
        s_win_rx = 0;
        s_win_start_ms = now_ms;
    }
}

/* NRF_LINK_Is_Connected：连接状态 */
uint8_t NRF_LINK_Is_Connected(void)
{
    return s_connected;
}

/* NRF_LINK_Get_Rx_Rate：下行收包率（遥控收飞控） */
uint8_t NRF_LINK_Get_Rx_Rate(void)
{
    return s_rx_rate;
}

/* NRF_LINK_Get_Fc_Rssi：上行收包率%（飞控上报的是"上一秒收到帧数"，标称 50 帧/秒，×2 换算并限幅 100） */
uint8_t NRF_LINK_Get_Fc_Rssi(void)
{
    uint16_t percent = (uint16_t)g_ano_rx.flag1 * 2;
    return (percent > 100) ? 100 : (uint8_t)percent;
}

/* NRF_LINK_Start_Pairing：启动对频（扫描频道 0~125，找到飞控后保存频道） */
void NRF_LINK_Start_Pairing(void)
{
    s_pairing = 1;
    s_pair_ch = 0;
    s_pair_step_ms = 0;
    NRF24L01_Set_Channel(0);
}

/* NRF_LINK_Is_Pairing：对频进行中标志 */
uint8_t NRF_LINK_Is_Pairing(void)
{
    return s_pairing;
}
