#include "oled.h"
#include "oled_gpio.h"
#include "oled_font.h"
#include "spi_port.h"
#include "dwt.h"
#include <stdint.h>

#define OLED_CMD  0 // 写命令
#define OLED_DATA 1 // 写数据

static uint8_t s_oled_gram[128][8] = {0}; // OLED 显存缓存区，128x64 点阵，每 8 行为一页，共 8 页

/**
 * @brief  向 OLED 写入 1 字节（命令或数据）
 * @param  dat: 字节内容   cmd: OLED_CMD 命令 / OLED_DATA 数据
 * @retval 无
 * @note   DC 低=命令 高=数据；写完恢复数据模式
 */
static void OLED_WR_Byte(uint8_t dat, uint8_t cmd)
{
    if (cmd == OLED_CMD)
    {
        OLED_DC_Low(); // 命令模式
    }
    else
    {
        OLED_DC_High(); // 数据模式
    }
    SPI2_Write(&dat, 1); // 通过 SPI2 发送一个字节
    OLED_DC_High(); // 恢复数据模式
}

/* OLED_Refresh_Gram：显存传输到屏幕，按页逐列推 1KB */
void OLED_Refresh_Gram(void)
{
    for (uint8_t page = 0; page < 8; page++)
    {
        OLED_WR_Byte(0xB0 + page, OLED_CMD); // 设置页地址(0~7)
        OLED_WR_Byte(0x00, OLED_CMD); // 设置列低 4 位地址
        OLED_WR_Byte(0x10, OLED_CMD); // 设置列高 4 位地址
        for (uint8_t column = 0; column < 128; column++)
        {
            OLED_WR_Byte(s_oled_gram[column][page], OLED_DATA); // 写显存数据
        }
    }
}

/* OLED_Clear：清空显存并刷新（全黑） */
void OLED_Clear(void)
{
    for (uint8_t page = 0; page < 8; page++)
    {
        for (uint8_t column = 0; column < 128; column++)
        {
            s_oled_gram[column][page] = 0x00; // 清空显存缓存
        }
    }
    OLED_Refresh_Gram(); // 刷新到屏幕
}

/* OLED_Clear_Gram：只清空显存不刷新，供每帧重绘前调用 */
void OLED_Clear_Gram(void)
{
    for (uint8_t page = 0; page < 8; page++)
    {
        for (uint8_t column = 0; column < 128; column++)
        {
            s_oled_gram[column][page] = 0x00; // 清空显存缓存
        }
    }
}

/* OLED_Draw_Point：在 (x,y) 画点，t=1 点亮 0 熄灭 */
void OLED_Draw_Point(uint8_t x, uint8_t y, uint8_t t)
{
    uint8_t page = 0, line = 0, bit_position = 0;

    if (x > 127 || y > 63)
    {
        return; // 越界检查
    }

    page = 7 - (y / 8); // 页地址，0~7（屏幕上下颠倒映射）
    line = y % 8; // 页内行位置，0~7
    bit_position = 1 << (7 - line); // 行号翻译位号（bit7 在上）
    if (t == 1)
    {
        s_oled_gram[x][page] |= bit_position; // 点亮
    }
    else
    {
        s_oled_gram[x][page] &= ~bit_position; // 熄灭
    }
}

/* OLED_Display_OnOff：OLED 开启/关闭显示 */
void OLED_Display_OnOff(uint8_t state)
{
    if (state == OLED_ON)
    {
        OLED_WR_Byte(0x8D, OLED_CMD); // 电荷泵设置
        OLED_WR_Byte(0x14, OLED_CMD); // 电荷泵开启
        OLED_WR_Byte(0xAF, OLED_CMD); // 开启显示
    }
    else
    {
        OLED_WR_Byte(0x8D, OLED_CMD); // 电荷泵设置
        OLED_WR_Byte(0x10, OLED_CMD); // 电荷泵关闭
        OLED_WR_Byte(0xAE, OLED_CMD); // 关闭显示
    }
}

/* OLED_Show_Char：显示一个 ASCII 字符，size=16 用 8x16 大字体，size=8 用 5x8 小字体 */
void OLED_Show_Char(uint8_t x, uint8_t y, uint8_t chr, uint8_t size, uint8_t mode)
{
    uint8_t temp = 0, t = 0, t1 = 0;

    uint8_t y0 = y;

    uint8_t bytes_per_char = (size == 16) ? 16 : 5; // 每个字符占用的字节数
    uint8_t height = size; 

    chr = chr - ' '; // 字符偏移，ASCII 码从空格开始

    for (t = 0; t < bytes_per_char; t++)
    {
        if (size == 16)
        {
            temp = oled_ascii_0816font[chr][(t % 2) * 8 + t / 2]; // 8x16 字模表
        }
        else
        {
            temp = oled_ascii_0508font[chr][t]; // 5x8 字模表
        }

        for (t1 = 0; t1 < 8; t1++)
        {
            if (temp & 0x80)
            {
                OLED_Draw_Point(x, y, mode); // 点亮
            }
            else
            {
                OLED_Draw_Point(x, y, !mode); // 熄灭或反白
            }
            temp <<= 1;
            y++;
            if ((y - y0) == height) // 超过字符高度，换列
            {
                y = y0;
                x++;
                break;
            }
        }
    }
}

/**
 * @brief  计算 m 的 n 次方
 * @param  m 底数
 * @param  n 指数
 * @retval m 的 n 次方
 * @note   无
 */
static uint32_t oled_pow(uint8_t m, uint8_t n)
{
    uint32_t result = 1;
    while (n--)
    {
        result *= m;
    }
    return result;
}

/* OLED_Show_Number：显示 len 数字,前导零显示为空格 */
void OLED_Show_Number(uint8_t x, uint8_t y, uint32_t num, uint8_t len, uint8_t size)
{
    uint8_t t = 0, temp = 0;
    uint8_t enshow = 0; // 是否开始显示数字
    uint8_t width = (size == 16) ? (size / 2) : 5; // 字宽：大字体 8 像素，小字体 5 像素
    for (t = 0; t < len; t++)
    {
        temp = (num / oled_pow(10, len - t - 1)) % 10; // 从高到低取第 t 位
        if (enshow == 0 && t < (len - 1))
        {
            if (temp == 0)
            {
                OLED_Show_Char(x + width * t, y, ' ', size, 1);
                continue;
            }
            else
            {
                enshow = 1;
            }
        }
        OLED_Show_Char(x + width * t, y, temp + '0', size, 1);
    }
}

/* OLED_Show_String：显示字符串，到右边界自动换行，到底自动清屏从头 */
void OLED_Show_String(uint8_t x, uint8_t y, const uint8_t *p, uint8_t size, uint8_t mode)
{
    uint8_t width = (size == 16) ? 8 : 5; // 字宽：大字体 8 像素，小字体 5 像素

    while (*p != '\0')
    {
        if (x > 122) // 右边界换行
        {
            x = 0;
            y += 16;
        }
        if (y > 58) // 超出底部，清屏重来
        {
            y = 0;
            x = 0;
            OLED_Clear();
        }
        OLED_Show_Char(x, y, *p, size, mode);
        x += width;
        p++;
    }
}

/* OLED_Show_CH：显示一个 16x16 汉字（一字 = font 表中相邻 2 行，共 32 字节） */
void OLED_Show_CH(uint8_t x, uint8_t y, const uint8_t (*font)[16], uint8_t index, uint8_t mode)
{
    uint8_t temp = 0;

    for (uint8_t col = 0; col < 16; col++) // 16 列
    {
        for (uint8_t half = 0; half < 2; half++) // 每列上下各 8 行
        {
            // 字模是 32 字节平铺：第 col 列的第 half 半 = 平铺下标 2*col+half,前 16 字节在 font[index*2]，后 16 字节在 font[index*2+1]
            temp = font[index * 2 + col / 8][(2 * col + half) % 16];

            for (uint8_t bit = 0; bit < 8; bit++)
            {
                if (temp & 0x80)
                    OLED_Draw_Point(x + col, y + half * 8 + bit, mode);
                else
                    OLED_Draw_Point(x + col, y + half * 8 + bit, !mode);
                temp <<= 1;
            }
        }
    }
}

/* OLED_Show_CH_String：连续显示一个词组表里的 count 个字 */
void OLED_Show_CH_String(uint8_t x, uint8_t y, const uint8_t (*font)[16], uint8_t count, uint8_t mode)
{
    for (uint8_t i = 0; i < count; i++)
    {
        OLED_Show_CH(x + i * 16, y, font, i, mode); // 每个字宽 16
    }
}

/* OLED_Draw_Bitmap：画 w×h 位图（与字库同格式：阴码/逐列/高位在前） */
void OLED_Draw_Bitmap(uint8_t x, uint8_t y, uint8_t w, uint8_t h, const uint8_t *bmp)
{
    uint8_t bytes_per_col = (h + 7) / 8; // 每列字节数（向上取整）

    for (uint8_t col = 0; col < w; col++)
    {
        for (uint8_t byte = 0; byte < bytes_per_col; byte++)
        {
            uint8_t temp = bmp[col * bytes_per_col + byte];
            for (uint8_t bit = 0; bit < 8; bit++)
            {
                if (byte * 8 + bit >= h)
                {
                    break; // 超出图高就停
                }
                if (temp & 0x80)
                    OLED_Draw_Point(x + col, y + byte * 8 + bit, 1);
                else
                    OLED_Draw_Point(x + col, y + byte * 8 + bit, 0);
                temp <<= 1;
            }
        }
    }
}

/* OLED_Draw_Rect：画空心矩形（四条边） */
void OLED_Draw_Rect(uint8_t x, uint8_t y, uint8_t w, uint8_t h)
{
    for (uint8_t i = 0; i < w; i++) // 上下两条横边
    {
        OLED_Draw_Point(x + i, y, 1);
        OLED_Draw_Point(x + i, y + h - 1, 1);
    }
    for (uint8_t i = 0; i < h; i++) // 左右两条竖边
    {
        OLED_Draw_Point(x, y + i, 1);
        OLED_Draw_Point(x + w - 1, y + i, 1);
    }
}

/* OLED_Fill_Rect：画实心矩形 */
void OLED_Fill_Rect(uint8_t x, uint8_t y, uint8_t w, uint8_t h)
{
    for (uint8_t i = 0; i < w; i++)
    {
        for (uint8_t j = 0; j < h; j++)
        {
            OLED_Draw_Point(x + i, y + j, 1);
        }
    }
}

/* OLED_Init：硬件复位 + SSD1306 初始化命令序列 + 清屏点亮 */
void OLED_Init(void)
{
    OLED_RST_Low(); // 按住复位
    DWT_Delay_ms(100);
    OLED_RST_High(); // 释放复位

    OLED_WR_Byte(0xAE, OLED_CMD); // 关显示
    OLED_WR_Byte(0x00, OLED_CMD); // 列地址低位
    OLED_WR_Byte(0x10, OLED_CMD); // 列地址高位
    OLED_WR_Byte(0x40, OLED_CMD); // 起始行 0
    OLED_WR_Byte(0x81, OLED_CMD); // 对比度设置
    OLED_WR_Byte(0xCF, OLED_CMD); // 对比度值
    OLED_WR_Byte(0xA1, OLED_CMD); // 列映射：正常（0xA0 左右反）
    OLED_WR_Byte(0xC0, OLED_CMD); // 行扫描：正常（0xC8 上下反）
    OLED_WR_Byte(0xA6, OLED_CMD); // 正常显示（0xA7 反色）
    OLED_WR_Byte(0xA8, OLED_CMD); // 多路复用率设置
    OLED_WR_Byte(0x3F, OLED_CMD); // 1/64 duty
    OLED_WR_Byte(0xD3, OLED_CMD); // 显示偏移设置
    OLED_WR_Byte(0x00, OLED_CMD); // 无偏移
    OLED_WR_Byte(0xD5, OLED_CMD); // 时钟分频/振荡频率设置
    OLED_WR_Byte(0x80, OLED_CMD); // 默认值
    OLED_WR_Byte(0xD9, OLED_CMD); // 预充电周期设置
    OLED_WR_Byte(0xF1, OLED_CMD); // 预充电值
    OLED_WR_Byte(0xDA, OLED_CMD); // COM 引脚硬件配置
    OLED_WR_Byte(0x12, OLED_CMD); // 值
    OLED_WR_Byte(0xDB, OLED_CMD); // VCOMH 电平设置
    OLED_WR_Byte(0x30, OLED_CMD); // 值
    OLED_WR_Byte(0x20, OLED_CMD); // 寻址模式设置
    OLED_WR_Byte(0x02, OLED_CMD); // 页寻址模式
    OLED_WR_Byte(0x8D, OLED_CMD); // 电荷泵设置
    OLED_WR_Byte(0x14, OLED_CMD); // 电荷泵开
    OLED_Clear();
    OLED_WR_Byte(0xAF, OLED_CMD); // 开显示
}
