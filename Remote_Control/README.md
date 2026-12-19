# STM32F103C8T6 四旋翼遥控器

一块 **STM32F103C8T6** 上的裸机遥控器固件：主循环用 DWT 毫秒时间切出 2 / 10 / 20 / 1000 ms 四档节拍，10 ms 采一次摇杆、20 ms 发一帧 ANO 协议，把两个摇杆的四路通道 + 10 个按键变成 10 通道 RC 值，经 NRF24L01 发给飞控；同时用 OLED、LED、蜂鸣器做本地反馈，用 USB Custom HID 与电脑（ANO 调参助手）通信。

配套的**单文件可视化文档**（离线可看）：[`遥控器代码可视化文档.html`](./遥控器代码可视化文档.html)

> 手机上看：下载上面那个文件用浏览器打开，双指放大或横屏更清楚。

---

## 这个目录是什么

- **固件**：`Remote_Control/`（子目录），CMake + STM32CubeMX 工程，可直接编译烧录。
- **可视化文档**：[`遥控器代码可视化文档.html`](./遥控器代码可视化文档.html)，把固件拆成 7 节：模块关系、四档节拍时序、生命周期、阅读路线、数据结构、函数调用链、分层架构。
- **设计说明**：[`遥控器设计笔记.xmind`](./遥控器设计笔记.xmind)，记录**为什么这么写**——CubeMX 配置步骤（USB Custom HID、ADC 六通道扫描、SPI1/SPI2）、构建模式取舍、每个模块的设计意图。
- **USB 验证方法**：[`USB验证方法/`](./USB验证方法/)，三级台阶（枚举 → 发送 → 接收）与 Python 脚本。
- **整机使用说明书**：[`使用说明书.md`](../使用说明书.md)，含对频、摇杆校准、按键与 OLED 页面、飞控解锁与模式等操作步骤。

代码规模：应用部分 72 个 `.c/.h`，9,756 行（Core / Driver / HAL_Port / Middleware / USB_DEVICE，不含 ST 官方 HAL / CMSIS 与 ST USB 中间件）。

资源占用（Debug 构建实测，2026-12-19）：**FLASH 58,520 B / 64 KB（89.29%）**，**RAM 6,696 B / 20 KB（32.70%）**。

---

## 硬件资源

| 功能 | 引脚 / 总线 | 关键参数 |
|---|---|---|
| 主控与时钟 | HSE 8 MHz，PLL ×9 | SYSCLK / HCLK 72 MHz，PCLK1 36 MHz，PCLK2 72 MHz；ADC = PCLK2/6 = 12 MHz；USB = PLL/1.5 = 48 MHz |
| 摇杆 | ADC1_IN0~3 = PA0 / PA1 / PA2 / PA3 | 12 bit，扫描 + 连续模式，DMA1_Ch1 循环搬运 6 通道 |
| 电池检测 | ADC1_IN8 = PB0（分压），内部 VREFINT（1.204 V） | 与摇杆一起 DMA 刷新；本机电池电压公式见 `ui.c` |
| NRF24L01 | SPI1（PA5=SCK、PA6=MISO、PA7=MOSI），CSN=PA4，CE=PA15 | 地址 `AABBCC0001`，2 Mbps，自动应答，频道由参数决定（默认 0） |
| OLED | SPI2（PB13=SCK、PB15=MOSI），DC=PB12，RST=PB14 | 从机只发模式，CPOL/CPHA = High/2Edge |
| 按键 | 10 路：PB3~PB8、PB11、PC13~PC15 | 上拉输入，低电平有效 |
| 指示 | LED 红 PB9 / 蓝 PB1（高电平亮）；有源蜂鸣器 PB10（低电平响） | 红灯：1s 心跳 / 校准 100ms 闪；蓝灯：链路连接状态（20ms 刷新，连接亮/断链灭） |
| 调试打印 | USART1（PA9/PA10） | 115200 8N1，`printf` 重定向 |
| USB | PA11/PA12，Device (FS) Custom HID | VID `0x0483`、PID `0xA011`，64 字节定长报告，33 字节报告描述符 |
| 参数存储 | 内部 Flash 末两页 Page62/63 | 26 个 `uint16` 虚拟地址，双页轮换磨损均衡（参数模块用 0x00~0x09） |

---

## 软件分层

```
APP / UI / STICK / NRF_LINK / ANO_PROTOCOL / PARAM     中间件（纯 C，无 HAL 头文件）
        ↓
NRF24L01 · OLED · KEY_EVENT · USB_HID                  设备驱动
        ↓
ADC_PORT · KEY · LED · BEEP · SPI_PORT                 端口适配
NRF24L01_GPIO · OLED_GPIO · USB_HID_PORT
EEPROM_EMU · DWT · DEBUG
        ↓
ST HAL + CMSIS / ST USB Device Library（Custom HID）
```

中间件不认识寄存器：换 MCU 只改下面两层。`NRF_LINK` 不认识 NRF 寄存器（只调 `NRF24L01_Tx_Packet` / `Rx_Packet`），`ANO_PROTOCOL` 一个硬件头文件都不 include。

### 模块清单

| 层 | 模块 | 一句话 |
|---|---|---|
| Middleware | `STICK` | ADC → 1000~2000 通道值；滤波/死区/限幅/微调；按键 → 校准/AUX/对频；每拍喂 10 通道给 `NRF_LINK` |
| Middleware | `NRF_LINK` | 每 20 ms 组帧发送 → 收干回传 → 解析；维护连接（500 ms 超时）、收包率（1 s 窗口）、对频扫描（0~125 频道，每档 150 ms） |
| Middleware | `ANO_PROTOCOL` | 帧的组/拆：遥控→飞控 `AA AF`（0x03 RC 25 字节 / 0x01 校准 6 字节）；飞控→遥控 `AA AA`（0x01/0x03/0x05/0x07/0x0B/0xE1） |
| Middleware | `PARAM` | 频道、微调、校准零位，首烧标志 `0x0044`；上电 Load、改动后 Save（经 EEPROM_EMU） |
| Middleware | `UI` | OLED 六页，100 ms 刷新；整屏在显存里拼好再一次刷，无闪烁 |
| Middleware | `APP` | 一条初始化链 + 四档节拍调度；`main` 只剩两行调用 |
| Driver | `NRF24L01` | SPI1 寄存器驱动：`Init(ch)`、`Tx_Packet`、`Rx_Packet`、`Set_Channel`；TX2 模式（发送同时收 ACK 载荷） |
| Driver | `OLED` (+`oled_font`) | SSD1306 显存绘制：点/字/中文词/位图/填充矩形，`Refresh_Gram` 一次上屏 |
| Driver | `KEY_EVENT` | 10 键消抖（2 拍）+ 短按（≤1 s）/ 长按（2 s）事件；长按只发一次 |
| Driver | `USB_HID` | 256 字节环形缓冲：满 63 字节立即发 / 不够等 5 拍发；帧首字节 = 有效长度 |
| HAL_Port | `ADC_PORT` | 6 通道 DMA 采样，枚举顺序 = CubeMX Rank 顺序 |
| HAL_Port | `SPI_PORT` | SPI1 单字节收发 / SPI2 批量发送 |
| HAL_Port | `EEPROM_EMU` | Flash 末两页模拟 EEPROM（双页乒乓 + 追加日志 + 三态页头） |
| HAL_Port | `DWT` | `DWT_Get_Ms` / `DWT_Get_Time_us`（替代 `HAL_GetTick`） |
| HAL_Port | `DEBUG` | `_write` → USART1 |
| HAL_Port | `USB_HID_PORT` | HID 64 字节收发壳；收包中断只拷贝+置标志，主循环取走 |
| HAL_Port | `KEY` / `LED` / `BEEP` | 引脚级读写 |
| HAL_Port | `NRF24L01_GPIO` / `OLED_GPIO` | CSN/CE、DC/RST 引脚操作 |

---

## 调度：主循环四档

`main` → `APP_Init()` → `while(1) APP_Task()`；`APP_Task` 用 `DWT_Get_Ms()` 与各自上次时刻比较，四档独立判断：

| 档位 | 任务 | 做什么 |
|---|---|---|
| 2 ms | `USB_HID_Task` + 收包回显 | 发送环形缓冲按 63/5 拍组帧；收到电脑的 HID 包就打印并原样发回 |
| 10 ms | `KEY_EVENT_Scan` → `STICK_Task` | 10 键消抖/长短按 → 摇杆 ADC 滤波/死区/限幅/微调 → 按键动作 → `NRF_LINK_Set_RC(10 通道)` |
| 20 ms | `NRF_LINK_Task` → 蓝灯连接状态 → `UI_Task` | 组 RC 帧发出、收干回传、更新连接/收包率/对频；蓝灯 = 连接（500ms 内收到合法帧亮）；OLED 100 ms 限频刷新 |
| 1000 ms | 心跳打印 | 红 LED 翻转；打印按键位图、链路状态、发送通道、回传数据 |

节拍判断是 `if (DWT_Get_Ms() - tick >= 周期)`，到点后把 tick 重置为当前时间——不累积补拍。

---

## 数据流与关键数值

- **摇杆**：`通道 = 1000 + ADC/4`（横滚反向：`2000 - ADC/4`），10 点滑动平均，1500±10 死区，限幅 1000~2000。
- **微调**：KEY_3/5 调俯仰 ∓10，KEY_4 横滚 −10（左）/ KEY_6 横滚 +10（右）（`TRIM_STEP 10`）；回到校准零位蜂鸣 2 声。
- **校准**：长按 KEY_8 开始，采 50 拍取平均 → `offset_* = 均值 - (1000/1500)`，并记 `z_offset_*`；校准中红灯 100 ms 翻转。
- **按键**：KEY_7 短按切 6 页界面 / 长按对频；KEY_8 短按 AUX2 / 长按校准；KEY_11、KEY_13、KEY_14、KEY_15 分别翻 AUX3、AUX1、AUX4、AUX5；界面 2 菜单里 KEY_3 上移、KEY_5 下移、KEY_8 确认（对频/校准/恢复默认）。
- **链路**：20 ms 一帧（50 Hz）；`500 ms` 收不到合法帧 = 断链；收包率每秒结算一次；上行质量 = 飞控 0x05 帧的 `flag1 × 2`（限幅 100）。
- **对频**：进入后从频道 0 起每 150 ms 换一档、0~125 循环；收到合法回传帧就锁定当前频道并写 EEPROM。
- **USB HID**：报告 64 字节；帧首字节 = 有效载荷长度（≤63）；`USB_HID_Port_OnRxEvent` 在中断里拷贝并置标志。
- **参数**：EEPROM 地址 0x00 首烧标志、0x01 频道、0x02 微调使能、0x03~0x06 微调、0x07~0x09 校准零位。

---

## 怎么读这份代码

0. **先看 `遥控器设计笔记.xmind`** —— 每个模块“为什么这么写”都在那里。
1. `Core/Src/main.c` — 时钟、外设 Init 顺序、`while(1) APP_Task()`。
2. `Middleware/APP/Src/app.c` — `APP_Init` 初始化链与四档节拍，一页看完整机时间结构。
3. `Middleware/STICK/Src/stick.c` — 摇杆与按键业务：ADC → 通道值、校准/微调/AUX、喂链路。
4. `Middleware/NRF_LINK/Src/nrf_link.c` — 20 ms 收发调度、连接与收包率、对频扫描。
5. `Middleware/ANO_PROTOCOL/Src/ano_protocol.c` — 帧格式与四道门卫（长度/帧头/SUM/长度自洽）。
6. `Middleware/UI/Src/ui.c` — 六个界面与显存刷新策略（`OLED_Clear_Gram` → 画 → `OLED_Refresh_Gram`）。
7. `Driver/USB_HID/Src/usb_hid.c` → `HAL_Port/USB_HID_PORT/Src/usb_hid_port.c` — 字节流到 64 字节 HID 报告的打包与中断搬运。
8. `Middleware/PARAM/Src/param.c` → `HAL_Port/EEPROM_EMU/Src/eeprom_emu.c` — 参数如何落到 Flash 双页。
9. `Driver/NRF24L01/Src/nrf24l01.c` — SPI1 寄存器驱动（`NRF24L01_Init/Tx_Packet/Rx_Packet`）。

更细的路线和逐图讲解都在[可视化文档](./遥控器代码可视化文档.html)里。

---

## 编译

需要：CMake ≥ 3.22、Ninja、`arm-none-eabi-gcc`（工具链文件 `cmake/gcc-arm-none-eabi.cmake`）。

```bash
cd Remote_Control
cmake --preset Debug
cmake --build --preset Debug
```

产物是 `build/Debug/Remote_Control.elf`（以及 `.map`）。工程没有内置 objcopy 步骤，需要 `.bin` 自己转：

```bash
arm-none-eabi-objcopy -O binary build/Debug/Remote_Control.elf build/Debug/Remote_Control.bin
```

用 ST-Link / DAP-Link 下载 elf 或 bin 均可。编译配置里同样用 `-Os -g3` 压体积并保留调试信息（C8T6 只有 64 KB Flash）。

> `build/` 已在 `.gitignore` 里，不会进仓库。

---

## 已知的坑

- **帧头分方向**：遥控→飞控是 `AA AF`，飞控→遥控是 `AA AA`（见 `ano_protocol.h`）；两个方向的帧头不同，不是笔误。
- **ADC 枚举顺序**：`ADC_Channel_t` 的 0~5 就是 CubeMX Rank 1~6（PA0/PA1/PA2/PA3/PB0/VREFINT），改 Rank 必须同步改枚举，编译器查不出来。
- **USB 端点包长**：`CUSTOM_HID_EPIN_SIZE` / `EPOUT_SIZE` 必须是 0x40（64）；`usb_hid_port.c` 有编译期 `#error` 哨兵，防止 CubeMX 重新生成后冲回 2。
- **按键**：引脚低电平=按下（上拉输入）；`KEY_EVENT_Scan` 每 10 ms 推进，2 拍（20 ms）消抖，短按在松手时判定，长按在按满 2 s 时发一次且只发一次。
- **对频会改频道并写 EEPROM**：对频成功那一刻 `PARAM_Save()`；想回到默认频道可在界面 2 选「恢复默认参数」。
- **微调会写 EEPROM**：每按一次 KEY_3~6 就 `PARAM_Save()`（Flash 约 1 万次擦写，别当调音台连续按）。
- **OLED 清屏**：`OLED_Clear()` 会顺带刷新；整屏绘制用 `OLED_Clear_Gram()`（只清显存）再 `OLED_Refresh_Gram()`，否则会闪黑帧。
- **收包回环**：2 ms 档会把收到的 USB 包原样发回电脑（`USB_HID_Add_Data(buf, n)`）；接地面站时注意这会产生回显。
- **校准采样位置**：长按 KEY_8 开始校准后，50 拍内摇杆应保持物理中位且油门最低（代码按当前读数直接当零点，不检测“是否在动”）。

---

## 许可证

本项目使用 **MIT 许可证**，全文见 [LICENSE](./LICENSE)；整仓说明见[根目录 README](../README.md) 的「许可证」一节。

第三方代码不在这份许可证范围内：`Drivers/` 下的 ST 官方 HAL 库与 CMSIS、`Middlewares/` 下的 ST USB Device Library 有各自的许可证，以它们为准。

---

## 免责声明

这是一个学习 / 实验项目，没有做任何适航或安全认证。调试和烧录时先拆桨；首次试飞在开阔无人的场地；低电、失联保护只是软件兜底，不能替代飞手判断。
