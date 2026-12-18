#ifndef __OLED_FONT_H__
#define __OLED_FONT_H__

/*
 * OLED_FONT 模块：OLED 字库数据（Driver 层，纯数据无逻辑）。
 * 内容：ASCII 8x16、ASCII 5x8、16x16 中文/词组字模。
 * 格式：阴码、逐列、高位在前；16x16 中文每字 32 字节（2 行 × 16 字节）。
 * 规则：中文表只追加不插入，下标即编号。
 */

 /**
 * @brief  获取 OLED ASCII 8x16 字库数据
 * @param  无
 * @retval 无
 * @note   注意：oled_ascii_0816font[95][16]，共 95 个字符，每个字符 16 字节
 */
extern const unsigned char oled_ascii_0816font[95][16];

/**
 * @brief  获取 OLED ASCII 5x8 字库数据
 * @param  无
 * @retval 无
 * @note   注意：oled_ascii_0508font[95][5]，共 95 个字符，每个字符 5 字节
 */
extern const unsigned char oled_ascii_0508font[95][5];

/**
 * @brief  获取 OLED 16x16 “鲻鱼”中文字库数据
 * @param  无
 * @retval 无
 * @note   oled_ziyu_1616font[4][16]，共 2 个字（鲻、鱼），每字 32 字节（2 行 × 16 字节）
 */
extern const unsigned char oled_ziyu_1616font[4][16];

/**
 * @brief  获取 OLED 16x16 “是”中文字库数据
 * @param  无
 * @retval 无
 * @note   oled_shi_1616font：共 1 个字（是），每字 32 字节（2 行 × 16 字节）
 */
extern const unsigned char oled_shi_1616font[2][16];

/**
 * @brief  获取 OLED 16x16 “否”中文字库数据
 * @param  无
 * @retval 无
 * @note   oled_fou_1616font：共 1 个字（否），每字 32 字节（2 行 × 16 字节）
 */
extern const unsigned char oled_fou_1616font[2][16];

/**
 * @brief  获取 OLED 16x16 “正常”中文字库数据
 * @param  无
 * @retval 无
 * @note   oled_zhengchang_1616font：共 2 个字（正常），每字 32 字节（2 行 × 16 字节）
 */
extern const unsigned char oled_zhengchang_1616font[4][16];

/**
 * @brief  获取 OLED 16x16 “错误”中文字库数据
 * @param  无
 * @retval 无
 * @note   oled_cuowu_1616font：共 2 个字（错误），每字 32 字节（2 行 × 16 字节）
 */
extern const unsigned char oled_cuowu_1616font[4][16];

/**
 * @brief  获取 OLED 16x16 “气压”中文字库数据
 * @param  无
 * @retval 无
 * @note   oled_qiya_1616font：共 2 个字（气压），每字 32 字节（2 行 × 16 字节）
 */
extern const unsigned char oled_qiya_1616font[4][16];

/**
 * @brief  获取 OLED 16x16 “光流”中文字库数据
 * @param  无
 * @retval 无
 * @note   oled_guangliu_1616font：共 2 个字（光流），每字 32 字节（2 行 × 16 字节）
 */
extern const unsigned char oled_guangliu_1616font[4][16];

/**
 * @brief  获取 OLED 16x16 “定高”中文字库数据
 * @param  无
 * @retval 无
 * @note   oled_dinggao_1616font：共 2 个字（定高），每字 32 字节（2 行 × 16 字节）
 */
extern const unsigned char oled_dinggao_1616font[4][16];

/**
 * @brief  获取 OLED 16x16 “定点”中文字库数据
 * @param  无
 * @retval 无
 * @note   oled_dingdian_1616font：共 2 个字（定点），每字 32 字节（2 行 × 16 字节）
 */
extern const unsigned char oled_dingdian_1616font[4][16];

/**
 * @brief  获取 OLED 16x16 “抛飞”中文字库数据
 * @param  无
 * @retval 无
 * @note   oled_paofei_1616font：共 2 个字（抛飞），每字 32 字节（2 行 × 16 字节）
 */
extern const unsigned char oled_paofei_1616font[4][16];

/**
 * @brief  获取 OLED 16x16 “无头”中文字库数据
 * @param  无
 * @retval 无
 * @note   oled_wutou_1616font：共 2 个字（无头），每字 32 字节（2 行 × 16 字节）
 */
extern const unsigned char oled_wutou_1616font[4][16];

/**
 * @brief  获取 OLED 16x16 “校准”中文字库数据
 * @param  无
 * @retval 无
 * @note   oled_jiaozhun_1616font：共 2 个字（校准），每字 32 字节（2 行 × 16 字节）
 */
extern const unsigned char oled_jiaozhun_1616font[4][16];

extern const unsigned char oled_shangxia_1616font[4][16]; // 上下
extern const unsigned char oled_jiesuo_1616font[4][16]; // 解锁
extern const unsigned char oled_jiasuo_1616font[4][16]; // 加锁
extern const unsigned char oled_jikong_1616font[4][16]; // 机控
extern const unsigned char oled_zi_1616font[2][16]; // 姿
extern const unsigned char oled_ziwen_1616font[4][16]; // 自稳
extern const unsigned char oled_yuanshi_1616font[4][16]; // 原始
extern const unsigned char oled_fasong_1616font[4][16]; // 发送
extern const unsigned char oled_duipin_1616font[4][16]; // 对频
extern const unsigned char oled_caidan_1616font[4][16]; // 菜单
extern const unsigned char oled_yaogan_1616font[4][16]; // 摇杆
extern const unsigned char oled_huifu_1616font[4][16]; // 恢复
extern const unsigned char oled_moren_1616font[4][16]; // 默认
extern const unsigned char oled_canshu_1616font[4][16]; // 参数
extern const unsigned char oled_pindao_1616font[4][16]; // 频道
extern const unsigned char oled_shoubaolv_1616font[6][16]; // 收包率
extern const unsigned char oled_yunxing_1616font[4][16]; // 运行
extern const unsigned char oled_xinpian_1616font[4][16]; // 芯片
extern const unsigned char oled_neihe_1616font[4][16]; // 内核
extern const unsigned char oled_shancun_1616font[4][16]; // 闪存
extern const unsigned char oled_banben_1616font[4][16]; // 版本
extern const unsigned char oled_gujian_1616font[4][16]; // 固件
extern const unsigned char oled_didian_1616font[4][16]; // 低电
extern const unsigned char oled_tuoluo_1616font[4][16]; // 陀螺

#endif // __OLED_FONT_H__
