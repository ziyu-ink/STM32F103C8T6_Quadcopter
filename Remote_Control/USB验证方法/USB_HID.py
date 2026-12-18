# -*- coding: utf-8 -*-
"""
模块 15 Driver/USB_HID 验证脚本（配合 MIGRATION_TUTORIAL.md 附 F-2）
用法：先运行本脚本，等它停在"第 1 步"时，按一下板子上的 KEY_7（丝印"对频"）。

预期（按 KEY_7 后固件补发 103 字节 = "ABC" + 数字 0~99，共 2 帧）：
  帧1: 长度字节=3F(63)  载荷= 41 42 43 00 01 ... 3B   （满 63 立即发）
  帧2: 长度字节=28(40)  载荷= 3C 3D ... 63  + 尾部补 0 （剩 40，等 5 拍发）
  然后第 2/3 步：下发 11 22 33 44 → 固件原样回显 + 串口打印 HID RX 4: 11 22 33 44

注意：上电瞬间固件也会自发这 2 帧，但 Windows 会在脚本打开设备前把它们丢掉，
      所以以"按键补发"为准。
      必须用"在终端中打开 → python 模块15_USB_HID验证.py"运行，
      双击会被 Thonny 抢走（它是找 MicroPython 的，和我们的板子无关）。
"""
import hid

VID, PID = 0x0483, 0xA011

d = hid.device()
d.open(VID, PID)
print(f"设备已打开: {d.get_product_string()}")

print("\n--- 第 1 步：按一下板子上的 KEY_7（对频键），固件补发 2 帧 ---")
expect = [(0x3F, [0x41, 0x42, 0x43, 0x00]), (0x28, [0x3C, 0x3D, 0x3E, 0x3F])]
all_ok = True
for i in range(2):
    r = d.read(64, timeout_ms=5000)
    if not r:
        print(f"帧{i+1}: 超时未收到（是不是没按 KEY_7？）")
        all_ok = False
        break
    exp_len, exp_head = expect[i]
    ok = (r[0] == exp_len and list(r[1:5]) == exp_head)
    print(f"帧{i+1}: 长度字节={r[0]:02X} 载荷头={list(r[1:5])}  ->",
          "✅" if ok else f"❌ 预期 长度={exp_len:02X} 载荷头={exp_head}")
    all_ok = all_ok and ok

print("\n--- 第 2 步：下发测试帧（电脑 -> 设备）---")
payload = [0x11, 0x22, 0x33, 0x44]
frame = [0x00, len(payload)] + payload          # 报告ID + 长度 + 载荷
frame += [0x00] * (65 - len(frame))
n = d.write(frame)
print(f"已发送 {n} 字节: 长度=4 载荷=11 22 33 44")

print("\n--- 第 3 步：读回显（设备应原样发回）---")
r = d.read(64, timeout_ms=2000)
if r:
    ok = (r[0] == 4 and list(r[1:5]) == payload)
    print(f"回显: 长度字节={r[0]:02X} 载荷={list(r[1:5])}  ->", "✅ 回显正确" if ok else "❌ 内容不符")
    all_ok = all_ok and ok
else:
    print("❌ 回显超时")
    all_ok = False

print("\n同时请确认串口助手打印了: HID RX 4: 11 22 33 44")
print("\n===== 总体:", "✅ 模块 15 验证通过 =====" if all_ok else "===== ❌ 有项目未通过 =====")
d.close()
