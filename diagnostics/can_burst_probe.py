#!/usr/bin/env python3
"""复现 duty 突发时序，判断是不是「同一 ID 紧邻两帧」把 mttcan/底盘搞崩。

背景（2026-10-17 实测）：
  · 干净驱动上单帧 004#0300... 被正常 ACK
  · duty 后 200ms 再发一帧心跳，也被正常 ACK
  · 但节点在 duty 定时器与心跳定时器撞在一起的瞬间（4 帧挤在 ~2ms 内）就崩

本脚本用原始 CAN socket 精确控制帧间隔，只发零占空比帧。
全部帧都是节点平时会发的载荷，车不动。

顺序（任一轮 TEC 上升就停，因为驱动会脏）：
  C 对照：5 秒心跳流（004+005 每 100ms）           —— 应该全绿
  A 突发：心跳对 + duty 对 挤在 2ms 内，200ms 后补一帧
  B 完整：5 秒心跳流，第 2 秒插入同一突发

用法：./diagnostics/can_burst_probe.py
"""

import re
import socket
import struct
import subprocess
import sys
import time

IFACE = "can0"
HB = bytes([0x00, 0x00] + [0] * 6)   # 心跳载荷（计数器固定 0，与单帧探针一致）
DUTY = bytes([0x03, 0x00] + [0] * 6)  # 零占空比指令

sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
sock.bind((IFACE,))
# 与节点一致：发送非阻塞，避免缓冲满时卡住
sock.setblocking(False)


def send(can_id: int, data: bytes) -> bool:
    frame = struct.pack("=IB3x8s", can_id, len(data), data)
    try:
        sock.send(frame)
        return True
    except BlockingIOError:
        return False


def _parse(pattern, default=-1):
    out = subprocess.run(
        ["ip", "-details", "link", "show", IFACE],
        capture_output=True, text=True,
    ).stdout
    m = re.search(pattern, out)
    return int(m.group(1)) if m else default


def tec() -> int:
    return _parse(r"berr-counter tx (\d+)")


def state() -> str:
    out = subprocess.run(
        ["ip", "-details", "link", "show", IFACE],
        capture_output=True, text=True,
    ).stdout
    m = re.search(r"can state ([A-Z-]+)", out)
    return m.group(1) if m else "?"


def tx_packets() -> int:
    try:
        with open(f"/sys/class/net/{IFACE}/statistics/tx_packets") as f:
            return int(f.read())
    except OSError:
        return -1


def report(label, t0, x0):
    t1, x1 = tec(), tx_packets()
    print(f"  {label}: TEC {t0}→{t1} (Δ{t1 - t0})  tx +{x1 - x0}  状态={state()}")
    return t1 > t0 or t1 > 0


def trial_c():
    print("▶ C 对照：5 秒心跳流（004+005 每 100ms，共 100 帧）")
    t0, x0 = tec(), tx_packets()
    for _ in range(50):
        send(0x004, HB)
        send(0x005, HB)
        time.sleep(0.1)
    return report("C", t0, x0)


def trial_a():
    print("▶ A 突发：心跳对 → 0.3ms → duty 对，200ms 后补一帧心跳（共 5 帧）")
    t0, x0 = tec(), tx_packets()
    send(0x004, HB)
    time.sleep(0.0003)
    send(0x005, HB)
    time.sleep(0.0003)
    send(0x004, DUTY)
    time.sleep(0.0015)
    send(0x005, DUTY)
    time.sleep(0.200)
    send(0x004, HB)   # 探针：突发之后底盘还 ACK 吗
    time.sleep(1.0)
    return report("A", t0, x0)


def trial_b():
    print("▶ B 完整：5 秒心跳流，第 2 秒插入同一突发（共 105 帧）")
    t0, x0 = tec(), tx_packets()
    for i in range(50):
        if i == 20:
            send(0x004, DUTY)
            time.sleep(0.0015)
            send(0x005, DUTY)
            time.sleep(0.0015)
        send(0x004, HB)
        send(0x005, HB)
        time.sleep(0.1)
    return report("B", t0, x0)


def main():
    if not sock:
        sys.exit(1)
    print(f"起始: TEC={tec()} 状态={state()} tx={tx_packets()}")
    if tec() != 0 or state() != "ERROR-ACTIVE":
        print("⚠️ 驱动不干净，先 sudo /usr/local/bin/can_recover.sh")
        sys.exit(2)

    for name, fn in (("C", trial_c), ("A", trial_a), ("B", trial_b)):
        bad = fn()
        if bad:
            print(f"❌ {name} 轮失败 —— 已复现，停止（驱动已脏，需 can_recover）")
            return 1
        print(f"✅ {name} 轮全绿")

    print("三轮全部干净")
    return 0


if __name__ == "__main__":
    sys.exit(main())
