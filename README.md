# STM32F103C8T6 四轴飞行器：飞控 + 遥控器

一套基于 **STM32F103C8T6** 的裸机四轴飞行控制系统：飞控和遥控器各跑一个独立的 CMake 工程，两者之间用 NRF24L01 2.4G 链路 + ANO 协议通信，电脑可以通过 USB Custom HID 与遥控器调参。

## 目录结构

```
STM32F103C8T6_Quadcopter/
├── Flight_Control/               飞控项目
│   ├── README.md                 飞控说明：硬件/调度/控制环/编译/阅读路线
│   ├── 四轴飞控设计笔记.xmind      为什么这么写（CubeMX 配置、构建取舍、模块意图）
│   ├── 飞控代码可视化文档.html      11 张图：模块关系/6 档节拍/生命周期/调用链/分层…
│   └── Flight_Control/           飞控固件（CMake + CubeMX）
├── Remote_Control/               遥控器项目
│   ├── README.md                 遥控器说明：硬件/四档节拍/链路协议/按键/编译
│   ├── 遥控器设计笔记.xmind        为什么这么写（USB HID、ADC 扫描、SPI、按键状态）
│   ├── 遥控器代码可视化文档.html    9 张图：模块关系/4 档节拍/生命周期/调用链/分层…
│   ├── USB验证方法/               HID 三级验收步骤 + Python 脚本
│   └── Remote_Control/           遥控器固件（CMake + CubeMX）
├── 使用说明书.md                  整机操作说明：上电、对频、校准、解锁、模式、灯语…
├── LICENSE                       MIT
└── .gitignore
```

## 从哪开始

1. **第一次使用 / 要飞**：读 [`使用说明书.md`](./使用说明书.md)。
2. **想读懂代码**：先看对应项目的 xmind（为什么），再看可视化文档（谁跟谁连），最后读源码注释（怎么算）。
   - 飞控：[`Flight_Control/README.md`](./Flight_Control/README.md) · [`四轴飞控设计笔记.xmind`](./Flight_Control/四轴飞控设计笔记.xmind) · [`飞控代码可视化文档.html`](./Flight_Control/飞控代码可视化文档.html)
   - 遥控器：[`Remote_Control/README.md`](./Remote_Control/README.md) · [`遥控器设计笔记.xmind`](./Remote_Control/遥控器设计笔记.xmind) · [`遥控器代码可视化文档.html`](./Remote_Control/遥控器代码可视化文档.html)
3. **想改硬件 / 加功能**：两个可视化文档末尾都有「移植与改功能清单」。

## 规模

| 项目 | 应用代码 | 固件入口 | 说明 |
|---|---|---|---|
| 飞控 | 87 个 `.c/.h`，10,606 行 | `Flight_Control/Flight_Control` | 6 档任务、3 组串级 PID、12 个环 |
| 遥控器 | 72 个 `.c/.h`，8,171 行 | `Remote_Control/Remote_Control` | 四档节拍、10 键、6 页 OLED、USB HID |

（行数不含 ST 官方 HAL/CMSIS 与 ST USB 库。）

## 路线图

- [x] 飞控固件 + 可视化文档 + 设计笔记
- [x] 遥控器固件 + 可视化文档 + 设计笔记
- [x] 整机使用说明书
- [ ] 原理图
- [ ] PCB
- [ ] 相关学习笔记 / 调参记录

## 免责声明

这是一个学习 / 实验项目，没有做任何适航或安全认证。**调试和烧录时先拆桨**；首次试飞在开阔无人的场地；电池低压、失联保护只是软件兜底，不能替代飞手判断。试飞有风险，请自负其责。

## 许可证

本项目使用 **MIT 许可证**，全文见 [LICENSE](./LICENSE)。第三方代码（ST HAL/CMSIS、ST USB Device Library）以各自目录下的许可证为准。
