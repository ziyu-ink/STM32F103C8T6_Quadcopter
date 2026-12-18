# -*- coding: utf-8 -*-
"""只补发 RX 测试包：串口助手打开后运行本脚本，日志应打印 USB RX: AA AA AA AA"""
import hid

d = hid.device()
d.open(0x0483, 0xA011)
n = d.write([0x00] + [0xAA] * 64)   # 首字节 0x00 是报告 ID 占位，不上线
print(f"已发送 {n} 字节，请看串口助手")
d.close()
