#!/usr/bin/env python3
"""拆解「心跳+duty 混合突发」：找出最小失败组合。

已知（干净驱动，2026-10-17）：
  · 4 帧纯心跳突发 → 全绿
  · 单帧/成对 duty → 全绿
  · 4 帧混合（hb004, hb005, duty004, duty005）→ 第 4 帧首次不被 ACK（TEC +7）

每轮用 0x123（探针专用 ID）把 TEC 刷回 0，再测。
任一轮导致非 ERROR-ACTIVE 立即中止（驱动会脏，需 can_recover）。
全部零占空比，车不动。

轮次：
  R  完整复现      hb004 →0.3→ hb005 →0.3→ duty004 →1.5→ duty005 →200→ hb004
  M4 同 ID 最短     hb004 →0.6→ duty004 →200→ hb004
  M3 同 ID 最短(2)  hb005 →1.5→ duty005 →200→ hb004
  M2 只有 005 duty  hb004 →0.3→ hb005 →1.8→ duty005 →200→ hb004
  M1 只有 004 duty  hb004 →0.3→ hb005 →0.3→ duty004 →200→ hb004

用法：./diagnostics/can_mixed_burst_bisect.py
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
    """用探针 ID 0x123 的成功发送把 TEC 逐 1 降到 0。"""
    for _ in range(48):
        if tec() <= 0:
            return True
        send(0x123, HB)
        time.sleep(0.05)
    return tec() == 0


def trial(name, seq):
    """seq: [(id, payload, gap_before_seconds), ...]"""
    if not drain():
        print(f"  ⚠️ TEC 刷不回 0（现在是 {tec()}），跳过 {name}")
        return None
    t0 = tec()
    for can_id, payload, gap in seq:
        if gap:
            time.sleep(gap)
        send(can_id, payload)
    time.sleep(0.2)
    send(0x004, HB)          # 探针：突发之后还 ACK 吗
    time.sleep(0.8)
    t1 = tec()
    st = state()
    print(f"  {name}: TEC {t0}→{t1} (Δ{t1 - t0}) 状态={st}")
    return t1 - t0


TRIALS = [
    ("M4 hb004→duty004", [
        (0x004, HB, 0), (0x004, DUTY, 0.0006),
    ]),
    ("M3 hb005→duty005", [
        (0x005, HB, 0), (0x005, DUTY, 0.0015),
    ]),
    ("M2 hb对+仅 duty005", [
        (0x004, HB, 0), (0x005, HB, 0.0003), (0x005, DUTY, 0.0018),
    ]),
    ("M1 hb对+仅 duty004", [
        (0x004, HB, 0), (0x005, HB, 0.0003), (0x004, DUTY, 0.0003),
    ]),
    ("R  完整复现", [
        (0x004, HB, 0), (0x005, HB, 0.0003), (0x004, DUTY, 0.0003),
        (0x005, DUTY, 0.0015),
    ]),
]


def main():
    if state() != "ERROR-ACTIVE":
        print(f"⚠️ 驱动状态 {state()}，先重置")
        return 2
    if not drain():
        print("⚠️ TEC 刷不回 0，先重置")
        return 2

    results = {}
    for name, seq in TRIALS:
        d = trial(name, seq)
        if d is None:
            return 2
        results[name] = d
        if state() != "ERROR-ACTIVE":
            print(f"❌ {name} 使驱动进入 {state()}，中止。需要 sudo /usr/local/bin/can_recover.sh")
            return 1
        if d and d > 0:
            print(f"❌ {name} 失败（ΔTEC={d}）—— 这是当前最小触发组合，后面的轮次不再跑")
            return 1

    print("\n──── 全部轮次全绿 ────")
    for name, d in results.items():
        print(f"  ✅ {name}: ΔTEC={d}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
