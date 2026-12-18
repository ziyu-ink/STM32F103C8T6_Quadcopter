#ifndef __OLED_H__
#define __OLED_H__

#include <stdint.h>

/*
 * OLED 模块：SSD1306 12864 显示驱动（Driver 层）。
 * 通信：SPI2 只发；DC、RST 由 OLED_GPIO 端口控制。
 * 用法：Init → 画点/文字/图形进显存 → Refresh_Gram 统一上屏（先画后刷）。
 * 字号：size=16（8x16 ASCII）、size=8（5x8 ASCII）；中文 16x16 走 Show_CH 系列。
 * 注意：本模块只管显示原语，界面排版归 mid_ui。
 */

#define OLED_OFF 0 // OLED 显示关闭
#define OLED_ON 1 // OLED 显示开启

/**
 * @brief  把显存内容整体推到屏幕
 * @param  无
 * @retval 无
 * @note   所有绘制之后必须调它才显示
 */
void OLED_Refresh_Gram(void);

/**
 * @brief  清空显存并刷新（全黑）
 * @param  无
 * @retval 无
 * @note   无
 */
void OLED_Clear(void);

/**
 * @brief  只清空显存，不刷新到屏幕
 * @param  无
 * @retval 无
 * @note   每帧重绘前调它，避免 OLED_Clear 自带刷新造成的黑帧闪烁
 */
void OLED_Clear_Gram(void);

/**
 * @brief  在显存指定位置画点
 * @param  x 横坐标，范围 0~127
 * @param  y 纵坐标，范围 0~63
 * @param  t 点状态，1=点亮 / 0=熄灭
 * @retval 无
 * @note   无
 */
void OLED_Draw_Point(uint8_t x, uint8_t y, uint8_t t);

/**
 * @brief  OLED 开启/关闭显示
 * @param  state 1 开启，0 关闭
 * @retval 无
 * @note   无
 */
void OLED_Display_OnOff(uint8_t state);

/**
 * @brief  显示一个 ASCII 字符
 * @param  x 左上角 x 坐标
 * @param  y 左上角 y 坐标
 * @param  chr 要显示的字符
 * @param  size 16 或 8（16 用 8x16 大字体，8 用 5x8 小字体）
 * @param  mode 1 正常 / 0 反白
 * @retval 无
 * @note   无
 */
void OLED_Show_Char(uint8_t x, uint8_t y, uint8_t chr, uint8_t size, uint8_t mode);

/**
 * @brief  显示数字（自动去除前导零）
 * @param  len 总共显示几位
 * @param  size 16 或 8（16 用 8x16 大字体，8 用 5x8 小字体）
 * @retval 无
 * @note   无
 */
void OLED_Show_Number(uint8_t x, uint8_t y, uint32_t num, uint8_t len, uint8_t size);

/**
 * @brief  显示 ASCII 字符串（自动换行）
 * @param  x 左上角 x 坐标
 * @param  y 左上角 y 坐标
 * @param  p 要显示的字符串指针
 * @param  size 字符大小
 * @param  mode 显示模式
 * @retval 无
 * @note   无
 */
void OLED_Show_String(uint8_t x, uint8_t y, const uint8_t *p, uint8_t size, uint8_t mode);

/**
 * @brief  显示一个 16x16 汉字
 * @param  font 字模表（如 oled_shi_1616font）
 * @param  index 字在表中的编号
 * @note   一个汉字 = 表中相邻 2 行（32 字节）
 */
void OLED_Show_CH(uint8_t x, uint8_t y, const uint8_t (*font)[16], uint8_t index, uint8_t mode);

/**
 * @brief  显示一串 16x16 汉字（一个词组表从头显示 count 个）
 * @param  x 左上角 x 坐标
 * @param  y 左上角 y 坐标
 * @param  font 字模表（如 oled_shi_1616font）
 * @param  count 要显示的汉字数量
 * @param  mode 显示模式
 * @retval 无
 * @note   无
 */
void OLED_Show_CH_String(uint8_t x, uint8_t y, const uint8_t (*font)[16], uint8_t count, uint8_t mode);

/**
 * @brief  画一张位图（开机画面、图标用）
 * @param  x 左上角 x 坐标
 * @param  y 左上角 y 坐标
 * @param  w 宽
 * @param  h 高
 * @param  bmp 点阵数据（与字库同格式：阴码/逐列/高位在前）
 * @retval 无
 * @note   无
 */
void OLED_Draw_Bitmap(uint8_t x, uint8_t y, uint8_t w, uint8_t h, const uint8_t *bmp);

/**
 * @brief  画空心矩形（边框）
 * @param  x 左上角 x 坐标
 * @param  y 左上角 y 坐标
 * @param  w 宽
 * @param  h 高
 * @retval 无
 * @note   无
 */
void OLED_Draw_Rect(uint8_t x, uint8_t y, uint8_t w, uint8_t h);

/**
 * @brief  画实心矩形（进度条填充、信号柱用）
 * @param  x 左上角 x 坐标
 * @param  y 左上角 y 坐标
 * @param  w 宽
 * @param  h 高
 * @retval 无
 * @note   无
 */
void OLED_Fill_Rect(uint8_t x, uint8_t y, uint8_t w, uint8_t h);

/**
 * @brief  初始化 OLED（复位 + 配置命令序列 + 清屏点亮）
 * @param  无
 * @retval 无
 * @note   无
 */
void OLED_Init(void);

#endif // __OLED_H__
