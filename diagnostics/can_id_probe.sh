#!/bin/bash
# 用指定 ID / 载荷 / 速率发帧，观察 TEC 是否冲高。
#
# 目的是把「帧 ID」和「载荷内容」两个变量分开：
#   · 0x123 是已验证干净的探针 ID
#   · 0x006 / 0x007 是总线上没有设备使用的空闲 ID，优先级介于底盘帧和 0x123 之间
#   · 绝不使用 0x0004 / 0x0005（电机占空比指令）
#
# 用法：
#   ./diagnostics/can_id_probe.sh <id_hex> <seconds> <rate> <payload_hex16>
# 例：
#   ./diagnostics/can_id_probe.sh 123 8 100 0300000000000000
#   ./diagnostics/can_id_probe.sh 006 8 100 0300000000000000
#
# 退出码 0 = 全程 ERROR-ACTIVE 且 TEC 未超 96

set -u

ID="${1:?用法: can_id_probe.sh <id_hex> <seconds> <rate> <payload_hex16>}"
DUR="${2:-8}"
RATE="${3:-100}"
PAYLOAD="${4:-0300000000000000}"
IFACE="${IFACE:-can0}"

if [ "${#PAYLOAD}" -ne 16 ]; then
    echo "载荷必须是 16 个十六进制字符（8 字节），收到: $PAYLOAD"
    exit 2
fi
if [ "$((16#$ID))" -eq 4 ] || [ "$((16#$ID))" -eq 5 ]; then
    echo "拒绝：0x0004/0x0005 是电机占空比指令，本脚本永不使用"
    exit 2
fi

tec()   { ip -details link show "$IFACE" 2>/dev/null | grep -o 'berr-counter tx [0-9]*' | awk '{print $3}'; }
state() { ip -details link show "$IFACE" 2>/dev/null | grep -o 'can state [A-Z-]*' | awk '{print $3}'; }

T0T=$(tec); T0S=$(state)
echo "起始 TEC=${T0T:-?} 状态=${T0S:-?}  →  ID=0x$ID ${RATE}帧/秒 ${DUR}s 载荷=$PAYLOAD"
[ "${T0S:-}" = "ERROR-ACTIVE" ] || echo "⚠️  起始不是 ERROR-ACTIVE，结果仅供参考"

python3 - "$IFACE" "$ID" "$DUR" "$RATE" "$PAYLOAD" <<'PY'
import re, socket, struct, subprocess, sys, time
iface, cid_hex, dur, rate, payload_hex = sys.argv[1], sys.argv[2], float(sys.argv[3]), float(sys.argv[4]), sys.argv[5]
can_id = int(cid_hex, 16)
data = bytes.fromhex(payload_hex)

def rd(n): return int(open(f"/sys/class/net/{iface}/statistics/{n}").read())
def st():
    out = subprocess.run(["ip","-details","link","show",iface],capture_output=True,text=True).stdout
    m = re.search(r"berr-counter tx (\d+)",out); s = re.search(r"can state ([A-Z-]+)",out)
    return int(m.group(1)) if m else -1, s.group(1) if s else "?"

s = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW); s.bind((iface,))
frame = struct.pack("=IB3x8s", can_id, len(data), data)

r0 = rd("rx_packets"); time.sleep(0.5); base = (rd("rx_packets")-r0)*2
print(f"  基线 RX ≈ {base} 帧/秒")
pt, pr = rd("tx_packets"), rd("rx_packets")
t0 = time.monotonic(); nxt = t0; rep = t0 + 1.0
sent = 0; maxtec = 0; bad = 0

while time.monotonic() - t0 < dur:
    now = time.monotonic()
    if now >= nxt:
        try:
            s.send(frame); sent += 1
        except OSError:
            pass
        nxt += 1.0/rate
        if nxt < now: nxt = now + 1.0/rate
    if now >= rep:
        ct, cr = rd("tx_packets"), rd("rx_packets"); tec, sv = st()
        maxtec = max(maxtec, tec)
        line = f"  t={now-t0:4.1f}s 发{sent:<5d} TX+{ct-pt:<4d} RX+{cr-pr:<4d} TEC={tec:<4d} {sv}"
        if sv != "ERROR-ACTIVE" or (base > 100 and cr-pr < base*0.7):
            bad += 1; line += "   ← 异常"
        print(line, flush=True)
        pt, pr = ct, cr; rep += 1.0
    time.sleep(0.001)

print(f"  ── 共发 {sent} 帧，最大 TEC={maxtec}，异常窗口 {bad} 个")
sys.exit(1 if (bad or maxtec > 96) else 0)
PY
RC=$?
echo "  → $( [ "$RC" -eq 0 ] && echo '✅ 全程健康' || echo '❌ 出错了' )"
exit "$RC"
