# -*- coding: utf-8 -*-
"""
USB HID 三级验收脚本（配合 README.md 使用）
第二级 TX：连续读 3 包，首字节应为递增秒计数
第三级 RX：发送 64 个 0xAA，串口日志应打印 USB RX: AA AA AA AA
"""
import hid

VID, PID = 0x0483, 0xA011   # 对应十进制 1155 / 40977

d = hid.device()
d.open(VID, PID)
print(f"设备已打开: VID=0x{VID:04X} PID=0x{PID:04X}")
print(f"厂商: {d.get_manufacturer_string()}")
print(f"产品: {d.get_product_string()}")

print("\n--- TX 测试（设备 -> 电脑）---")
for i in range(3):
    r = d.read(64, timeout_ms=2500)
    if r:
        print(f"包{i+1}: 长度={len(r)} 首字节(秒计数)={r[0]} 前8字节={list(r[:8])}")
    else:
        print(f"包{i+1}: 超时未收到（检查固件是否每秒调用 USB_HID_Port_Send）")
        break

print("\n--- RX 测试（电脑 -> 设备）---")
n = d.write([0x00] + [0xAA] * 64)   # 首字节 0x00 是报告 ID 占位，不上线
print(f"已发送 {n} 字节，请看串口助手是否打印 USB RX: AA AA AA AA")

d.close()
print("\n测试结束")
