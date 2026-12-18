#ifndef __FW_VERSION_H__
#define __FW_VERSION_H__

/*
 * 固件版本标识：上电横幅打印，用来确认烧进去的是哪一版；
 * 界面 3（本机芯片信息）也显示这里的版本号。
 *
 * 规则：改功能 / 修 bug 时手动递增版本号，并同步更新构建日期。
 */

#define FW_VERSION_STR "0.0.0" // 版本字符串：主版本.次版本.修订号

#define FW_VERSION_MAJOR   0  // 主版本
#define FW_VERSION_MINOR   0  // 次版本
#define FW_VERSION_PATCH   0  // 修订号
#define FW_BUILD_DAY   13 // 构建日期：日
#define FW_BUILD_MONTH 12 // 构建日期：月
#define FW_BUILD_YEAR  26 // 构建日期：年（2000 年起）

#endif // __FW_VERSION_H__
