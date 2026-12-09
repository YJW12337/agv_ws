#!/usr/bin/env python3
"""0x005 的 duty 帧是否单独就会失败。

线索：突发复现里失败的是第 4 帧（005 duty），而 004 duty 单帧已被证明正常。
本脚本按顺序测，任一轮 TEC 上升即停止并报告。

全部为零占空比帧，车不动。最多 5 帧。

  1 单帧 005#0300...                  → 005 duty 本身是否有问题
  2 005 duty → 1.5ms → 004 duty       → 顺序是否有影响
  3 004 duty → 1.5ms → 005 duty       → 与节点 duty 回调的发送顺序一致

用法：./diagnostics/can_motor2_duty_probe.py
"""

import re
import socket
import struct
import subprocess
import sys
import time

IFACE = "can0"
DUTY = bytes([0x03, 0x00] + [0] * 6)

sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
sock.bind((IFACE,))
sock.setblocking(False)


def send(can_id, data=DUTY):
    sock.send(struct.pack("=IB3x8s", can_id, len(data), data))


def tec():
    out = subprocess.run(["ip", "-details", "link", "show", IFACE],
                         capture_output=True, text=True).stdout
    m = re.search(r"berr-counter tx (\d+)", out)
    return int(m.group(1)) if m else -1


def state():
    out = subprocess.run(["ip", "-details", "link", "show", IFACE],
                         capture_output=True, text=True).stdout
    m = re.search(r"can state ([A-Z-]+)", out)
    return m.group(1) if m else "?"


def check(label, t0):
    time.sleep(1.0)
    t1 = tec()
    ok = t1 == 0 and state() == "ERROR-ACTIVE"
    print(f"  {label}: TEC {t0}→{t1} (Δ{t1 - t0}) 状态={state()}")
    return ok


def main():
    if tec() != 0 or state() != "ERROR-ACTIVE":
        print(f"⚠️ 驱动不干净（TEC={tec()} 状态={state()}），先重置")
        return 2

    print("▶ 1 单帧 005#0300000000000000")
    t0 = tec()
    send(0x005)
    if not check("单帧 005 duty", t0):
        print("❌ 005 duty 单帧就失败 —— 问题锁定在 0x005")
        return 1

    print("▶ 2 005 duty → 1.5ms → 004 duty")
    t0 = tec()
    send(0x005)
    time.sleep(0.0015)
    send(0x004)
    if not check("005→004 duty", t0):
        print("❌ 005 在前、004 在后也会失败")
        return 1

    print("▶ 3 004 duty → 1.5ms → 005 duty（节点顺序）")
    t0 = tec()
    send(0x004)
    time.sleep(0.0015)
    send(0x005)
    if not check("004→005 duty", t0):
        print("❌ 004 在前、005 在后失败 —— 与节点 duty 回调顺序一致")
        return 1

    print("✅ 三轮全绿：单独/成对 duty 帧都没问题")
    return 0


if __name__ == "__main__":
    sys.exit(main())
