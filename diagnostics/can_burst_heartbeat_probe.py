#!/usr/bin/env python3
"""4 帧突发是否与 duty 载荷无关：全部用心跳载荷复现。

已知（干净驱动，2026-10-17）：
  · 单帧 / 成对 duty 都被 ACK
  · 2 帧心跳每 100ms 连续 5 秒 → 全绿
  · 4 帧（2 心跳 + 2 duty）挤在 ~2ms → 第 4 帧首次不被 ACK

本脚本按 2→3→4 帧递进，全部用心跳载荷，找出突发帧数阈值。
任一轮 TEC 上升即停。全部零占空比，车不动。最多 16 帧。

用法：./diagnostics/can_burst_heartbeat_probe.py
"""

import re
import socket
import struct
import subprocess
import sys
import time

IFACE = "can0"
HB = bytes([0x00, 0x00] + [0] * 6)

sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
sock.bind((IFACE,))
sock.setblocking(False)


def send(can_id, data=HB):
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


def burst_trial(n, label):
    """n 帧按节点的突发间隔挤在 ~2ms 内，200ms 后补一帧探针。"""
    print(f"▶ {label}：{n} 帧心跳突发 + 200ms 后探针")
    t0 = tec()
    # 与触发实验一致的间隔：0.3ms / 0.3ms / 1.5ms 交替
    gaps = [0.0003, 0.0003, 0.0015, 0.0003, 0.0003]
    ids = [0x004, 0x005, 0x004, 0x005, 0x004]
    for i in range(n):
        send(ids[i])
        if i < n - 1:
            time.sleep(gaps[i])
    time.sleep(0.2)
    send(0x004)          # 探针：突发之后还 ACK 吗
    time.sleep(1.0)
    t1 = tec()
    ok = t1 == 0 and state() == "ERROR-ACTIVE"
    print(f"  {label}: TEC {t0}→{t1} (Δ{t1 - t0}) 状态={state()}")
    return ok


def main():
    if tec() != 0 or state() != "ERROR-ACTIVE":
        print(f"⚠️ 驱动不干净（TEC={tec()} 状态={state()}），先重置")
        return 2

    for n, label in ((2, "2帧"), (3, "3帧"), (4, "4帧")):
        if not burst_trial(n, label):
            print(f"❌ {label} 突发失败 —— 阈值就在这一档")
            return 1
        print(f"✅ {label} 全绿")
        time.sleep(0.5)

    print("✅ 4 帧纯心跳也全绿：载荷参与了触发")
    return 0


if __name__ == "__main__":
    sys.exit(main())
