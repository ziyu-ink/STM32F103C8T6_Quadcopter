#include "param.h"
#include "eeprom_emu.h"
#include <stdint.h>

#define PARAM_FIRST_FLAG 0x0044 // 首烧标志

/* 虚拟地址分配 */
#define ADDR_FIRST_FLAG 0x00 // 首烧标志
#define ADDR_NRF_CHANNEL 0x01 // NRF 频道
#define ADDR_OFFSET_EN 0x02 // 微调使能
#define ADDR_OFFSET_ROLL 0x03 // OffSet_Roll（摇杆微调）横滚
#define ADDR_OFFSET_PITCH 0x04 // OffSet_Pitch（摇杆微调）俯仰
#define ADDR_OFFSET_THROTTLE 0x05 // OffSet_Throttle（摇杆微调）油门
#define ADDR_OFFSET_YAW 0x06 // OffSet_Yaw（摇杆微调）偏航
#define ADDR_Z_ROLL 0x07 // Z_OffSet_Roll（校准零位）横滚
#define ADDR_Z_PITCH 0x08 // Z_OffSet_Pitch（校准零位）俯仰
#define ADDR_Z_YAW 0x09 // Z_OffSet_Yaw（校准零位）偏航

PARAM_t g_param = {0}; // 全局参数结构体，别的模块直接读写

/* PARAM_Default：恢复默认参数（只改 RAM，不自动保存，不动 Flash 与 EEPROM） */
void PARAM_Default(void)
{
    g_param.nrf_channel = 0; // 默认频道 0
    g_param.offset_en = 0; // 默认微调关闭
    g_param.offset_roll = 0; // 默认摇杆微调为 0
    g_param.offset_pitch = 0;
    g_param.offset_throttle = 0;
    g_param.offset_yaw = 0;
    g_param.z_offset_roll = 0; // 默认校准零位为 0
    g_param.z_offset_pitch = 0;
    g_param.z_offset_yaw = 0;
}

/* PARAM_Load：上电加载参数；首烧（标志不为 0x0044）则恢复默认并保存 */
uint8_t PARAM_Load(void)
{
    uint16_t value = 0;

    if (EEPROM_Emu_Init() == 0) // 初始化 EEPROM_EMU
    {
        return 0; // EEPROM 故障
    }

    /* 首烧判断：标志读不到 或 读出不为 0x0044 → 参数空白 */
    if (EEPROM_Emu_Read(ADDR_FIRST_FLAG, &value) == 0 || value != PARAM_FIRST_FLAG)
    {
        PARAM_Default(); // 恢复默认参数
        return PARAM_Save(); // 保存到 EEPROM，下次开机就能读到
    }
    
    /* 不是首烧，先清零保底，逐地址读；读不到的字段保持 0 */
    g_param = (PARAM_t){0};

    if (EEPROM_Emu_Read(ADDR_NRF_CHANNEL, &value) != 0)
    {
        g_param.nrf_channel = (uint8_t)value;
    }
    if (EEPROM_Emu_Read(ADDR_OFFSET_EN, &value) != 0)
    {
        g_param.offset_en = (uint8_t)value;
    }
    if (EEPROM_Emu_Read(ADDR_OFFSET_ROLL, &value) != 0)
    {
        g_param.offset_roll = (int16_t)value;
    }
    if (EEPROM_Emu_Read(ADDR_OFFSET_PITCH, &value) != 0)
    {
        g_param.offset_pitch = (int16_t)value;
    }
    if (EEPROM_Emu_Read(ADDR_OFFSET_THROTTLE, &value) != 0)
    {
        g_param.offset_throttle = (int16_t)value;
    }
    if (EEPROM_Emu_Read(ADDR_OFFSET_YAW, &value) != 0)
    {
        g_param.offset_yaw = (int16_t)value;
    }
    if (EEPROM_Emu_Read(ADDR_Z_ROLL, &value) != 0)
    {
        g_param.z_offset_roll = (int16_t)value;
    }
    if (EEPROM_Emu_Read(ADDR_Z_PITCH, &value) != 0)
    {
        g_param.z_offset_pitch = (int16_t)value;
    }
    if (EEPROM_Emu_Read(ADDR_Z_YAW, &value) != 0)
    {
        g_param.z_offset_yaw = (int16_t)value;
    }
    return 1;
}

/* PARAM_Save：把 RAM 里的参数逐地址写回 EEPROM，任何一步失败返回 0 */
uint8_t PARAM_Save(void)
{
    uint8_t ok = 1;

    ok &= EEPROM_Emu_Write(ADDR_FIRST_FLAG, PARAM_FIRST_FLAG);
    ok &= EEPROM_Emu_Write(ADDR_NRF_CHANNEL, g_param.nrf_channel);
    ok &= EEPROM_Emu_Write(ADDR_OFFSET_EN, g_param.offset_en);
    ok &= EEPROM_Emu_Write(ADDR_OFFSET_ROLL, g_param.offset_roll);
    ok &= EEPROM_Emu_Write(ADDR_OFFSET_PITCH, g_param.offset_pitch);
    ok &= EEPROM_Emu_Write(ADDR_OFFSET_THROTTLE, g_param.offset_throttle);
    ok &= EEPROM_Emu_Write(ADDR_OFFSET_YAW, g_param.offset_yaw);
    ok &= EEPROM_Emu_Write(ADDR_Z_ROLL, g_param.z_offset_roll);
    ok &= EEPROM_Emu_Write(ADDR_Z_PITCH, g_param.z_offset_pitch);
    ok &= EEPROM_Emu_Write(ADDR_Z_YAW, g_param.z_offset_yaw);
    return ok;
}
