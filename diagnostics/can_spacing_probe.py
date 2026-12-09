#!/usr/bin/env python3
"""4 帧突发的帧间距阈值：拉开多少毫秒就安全。

最小触发组合已定位（干净驱动，2026-10-17）：
  hb004, hb005, duty004, duty005 挤在 ~2ms 内 → TEC 上升
  少任何一帧、或 4 帧全心跳 → 全绿

本脚本保持同样 4 帧和载荷，只改间距，从 5ms 起逐步收紧。
任一轮失败即停，报告上一档的安全间距。

每轮前用 0x123（探针专用 ID）把 TEC 刷回 0。
全部零占空比，车不动。

用法：./diagnostics/can_spacing_probe.py
"""

import re
import socket
import struct
import subprocess
import sys
import time

IFACE = "can0"
HB = bytes([0x00, 0x00] + [0] * 6)
DUTY = bytes([0x03, 0x00] + [0] * 6)
SEQ = [(0x004, HB), (0x005, HB), (0x004, DUTY), (0x005, DUTY)]

sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
sock.bind((IFACE,))
sock.setblocking(False)


def send(can_id, data):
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


def drain():
    for _ in range(96):
        if tec() <= 0:
            return True
        send(0x123, HB)
        time.sleep(0.05)
    return tec() == 0


def trial(gap_ms):
    if not drain():
        print(f"  ⚠️ TEC 刷不回 0（{tec()}），先重置驱动")
        return None
    t0 = tec()
    for i, (can_id, data) in enumerate(SEQ):
        if i:
            time.sleep(gap_ms / 1000.0)
        send(can_id, data)
    time.sleep(0.2)
    send(0x004, HB)          # 探针
    time.sleep(0.8)
    t1 = tec()
    d = t1 - t0
    print(f"  间距 {gap_ms:>4}ms: TEC {t0}→{t1} (Δ{d}) 状态={state()}")
    return d


def main():
    if state() != "ERROR-ACTIVE":
        print(f"⚠️ 驱动状态 {state()}，先 can_recover")
        return 2
    if not drain():
        print("⚠️ TEC 刷不回 0，先 can_recover")
        return 2

    last_ok = None
    for gap in (5.0, 2.0, 1.0, 0.5, 0.3):
        d = trial(gap)
        if d is None:
            return 2
        if state() != "ERROR-ACTIVE":
            print("❌ 驱动非 ACTIVE，中止")
            return 1
        if d > 0:
            print(f"\n❌ {gap}ms 间距失败。安全间距在 "
                  f"{last_ok if last_ok is not None else '>'}{'ms 之上' if last_ok is None else '~'+str(gap)+'ms 之间'}")
            return 1
        last_ok = gap

    print("\n✅ 连 0.3ms 间距都安全 —— 间距不是变量（与最小组合矛盾，需复查）")
    return 0


if __name__ == "__main__":
    sys.exit(main())
