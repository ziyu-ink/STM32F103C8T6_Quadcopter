# 翻滚数据路径仿真

`flip_path_sim.py` 是把飞控翻滚分支（回退后的 `04071d2` 基线）搬到主机上的可读模型，不依赖 STM32 工具链：

```powershell
cd D:\STM32F103C8T6_Quadcopter
python sim\flip_path_sim.py
```

模型覆盖：遥控通道 → 25 字节 0x03 帧 → 飞控 `Remote` 字段（含偏移 8/10 的方向映射）、
`Remote_Analy` 的 2s 链路窗口与 0.5s 姿态归中、4ms `Control_Mode_Update`、
`Control_Mode_Flip` 的抬升/清零/恒速翻滚状态机、正常模式的姿态目标以及
`Control_Mode_Update` 末尾的配平叠加。基准是 `04071d2`；`fix_flip_trim` 和
`defer_latch_init` 是本次候选修复的开关。

## 关键结果（配平 roll=+1.0°、pitch=-0.5°，摇杆中等，只拨 KEY_8 使能）

| 场景 | 过程 | 翻滚等待期间最大 `pid_roll.desired` |
|---|---|---:|
| S9 基线 | 只拨 KEY_8 使能，没有方向，1.33s 后超时 | **+333.0°**（`pid_pitch` 到 -166.5°） |
| S11 修复 | 同上 | **0.0°** |

原因：翻滚分支每 4ms 把普通模式的姿态目标更新跳过，但分支后面的
`Control.pid_roll.desired += Control.trim_roll` / `Control.pid_pitch.desired += Control.trim_pitch`
仍每拍执行。等方向时 `desired` 没有每拍重置，配平就变成积分累加；333 拍（1.33s）后
+1° 的 roll 配平就能把目标推到 +333°，表现为没有给方向却立刻向右滚转。

其他确认：

- S1（基线、配平为 0、只拨 KEY_8）：不会产生方向标志，也不会翻，1.33s 后超时；说明
  方向标志本身不是“无方向也右翻”的原因。
- S2（基线、FC 上电时遥控器 AUX2 仍停在高位 2000）：锁存在 4ms 时读到默认 0，首帧
  2000 到来就把翻滚使能打开；用户没按 KEY_8 也会进入等方向。这是第二个数据路径问题。
- S11/S13/S14（修复后）：等方向时姿态目标保持 0；上电 AUX2 高位不再误开翻滚；
  只拨 KEY_8 不会翻，拨 KEY_8 后再打满方向才触发。
- 掉线超过 2s 时 `Remote_Analy` 会把 AUX2 复位到 1000，也可能和翻转后的 `sumxy` 匹配而
  重开翻滚使能（S8）；本版先修主因和上电误触发，这条是已知的次级误触发，仍待处理。

该模型是 Python 复刻，不是从固件直接抽出的机器码；`remote.c` 的链路窗口、`control_mode.c`
的 4ms 分支顺序和 `Control_Mode_Update` 末尾的配平位置都逐一对照了源码。实际硬件验证仍需
烧录后看“只拨 KEY_8 没有方向时是否保持水平等待”。
