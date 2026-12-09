#!/bin/bash
# 逐项把 turn_on_robot 的发送行为和测试基线之间的差异加回去，找出哪一项会搞坏总线。
#
# 前提（2026-10-17 已确认）：
#   · CAN 链路本身没问题：8 字节帧、140 帧/秒、20 秒，TEC=0、RX 不掉
#   · 节点一跑起来 RX 就从 705/秒 掉到 ~380/秒，TEC 冲 255 → BUS-OFF 循环
#   · 所以问题在节点代码/配置，不在硬件
#
# 节点和基线测试的差异只有这些，每轮加一项：
#   1 基线       阻塞 send / 无接收线程 / 单帧每 7.14ms
#   2 +MSG_DONTWAIT
#   3 +SO_SNDBUF 1MB
#   4 +接收线程（同一 socket，CAN_RAW_FILTER 只收 0x0002/0x0003）
#   5 +两帧背靠背（节点是每 20ms 连发 motor1+motor2）
#   6 +全组合     两条发送定时器（2帧/20ms + 2帧/50ms）+ 接收线程 + DONTWAIT + SNDBUF
#                 = 节点行为（但用安全 ID 0x123）
#
# 判定：TEC 必须保持 0 且状态 ERROR-ACTIVE，RX 不低于基线的 70%。
# 第一个失败的轮次就是元凶。
#
# ⚠️ 先停节点：pkill -f 'turn_on_robot/turn_on_robot'
# ⚠️ 每轮前都会 unbind/bind，避免上一轮把驱动搞坏影响下一轮。
# ⚠️ 探针 ID 固定 0x123。底盘用 0x0002/0x0003，我们用 0x0004/0x0005，
#    绝不能拿电机 ID 做探针。
#
# 用法：sudo ./diagnostics/can_bisect_node.sh
#       ROUND_SECONDS=15 sudo ./diagnostics/can_bisect_node.sh

set -u

DEV="c310000.mttcan"
DRV="/sys/bus/platform/drivers/mttcan"
IFACE="${IFACE:-can0}"
BITRATE="500000"
RESTART_MS="100"
PROBE_ID="${PROBE_ID:-123}"
ROUND_SECONDS="${ROUND_SECONDS:-30}"
RATE="${RATE:-140}"

if [ "$(id -u)" -ne 0 ]; then echo "需要 root（sudo $0）"; exit 1; fi

log() { echo "[bisect] $*"; }
hr() { printf '%s\n' "────────────────────────────────────────────────────────"; }

stat_of() { cat "/sys/class/net/$IFACE/statistics/$1" 2>/dev/null || echo 0; }
tec_now() {
    ip -details link show "$IFACE" 2>/dev/null \
        | grep -o 'berr-counter tx [0-9]*' | awk '{print $3}'
}

# echo_skb 泄漏是最早的征兆：槽位占满之前 TX 还在流动，TEC 也还是 0。
# 所以除了 TX/TEC，还要单独统计每轮新增多少条 BUG —— 这是第一现场。
echo_skb_count() { dmesg 2>/dev/null | grep -c 'echo_skb' || true; }

bring_up_normal() {
    ip link set "$IFACE" down 2>/dev/null
    ip link set "$IFACE" type can bitrate "$BITRATE" restart-ms "$RESTART_MS" loopback off || return 1
    ip link set "$IFACE" up || return 1
}

reprobe() {
    echo "$DEV" > "$DRV/unbind" || return 1
    sleep 1
    echo "$DEV" > "$DRV/bind" || return 1
    sleep 1
    [ -d "/sys/class/net/$IFACE" ]
}

wait_for_bus() {
    local a b i=0
    a=$(stat_of rx_packets)
    while [ "$i" -lt 8 ]; do
        sleep 1; i=$((i + 1))
        b=$(stat_of rx_packets)
        [ "$((b - a))" -gt 0 ] && return 0
    done
    return 1
}

run_round() {
    local mode="$1"
    python3 - "$IFACE" "$RATE" "$ROUND_SECONDS" "$PROBE_ID" "$mode" <<'PY'
import re, socket, struct, subprocess, sys, threading, time

iface, rate, dur = sys.argv[1], float(sys.argv[2]), float(sys.argv[3])
can_id, mode = int(sys.argv[4], 0), sys.argv[5]

def rd(n):
    return int(open(f"/sys/class/net/{iface}/statistics/{n}").read())

def tec_state():
    out = subprocess.run(["ip", "-details", "link", "show", iface],
                         capture_output=True, text=True).stdout
    m = re.search(r"berr-counter tx (\d+)", out)
    s = re.search(r"can state ([A-Z-]+)", out)
    return (int(m.group(1)) if m else -1), (s.group(1) if s else "?")

STOP = threading.Event()

def make_sock():
    s = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    s.bind((iface,))
    return s

def sender(s, payload, period, flags, nframes, stop_on):
    frame = struct.pack("=IB3x8s", can_id, payload,
                        bytes(payload) + bytes(8 - payload))
    nxt = time.monotonic()
    while not STOP.is_set() and time.monotonic() < stop_on:
        now = time.monotonic()
        if now >= nxt:
            for _ in range(nframes):
                try:
                    s.send(frame, flags)
                except OSError:
                    pass
            nxt += period
            if nxt < now:
                nxt = now + period
        else:
            time.sleep(min(0.001, max(0.0, nxt - now)))

def rx_worker(s):
    # 和节点一样：同一 socket 上阻塞读，且带只收 0x0002/0x0003 的过滤器
    SOL_CAN_RAW, CAN_RAW_FILTER = 101, 1
    flt = struct.pack("=II", 0x0002, 0x7FF) + struct.pack("=II", 0x0003, 0x7FF)
    s.setsockopt(SOL_CAN_RAW, CAN_RAW_FILTER, flt)
    while not STOP.is_set():
        try:
            s.recv(16)
        except OSError:
            time.sleep(0.005)

r0 = rd("rx_packets"); time.sleep(1.0); baseline_rx = rd("rx_packets") - r0
print(f"  基线 RX = {baseline_rx} 帧/秒")

payload = 8
flags = 0
period = 1.0 / rate

if mode in ("dontwait", "sndbuf", "rxthread", "burst2", "all"):
    flags = getattr(socket, "MSG_DONTWAIT", 0x40)

s = make_sock()
if mode in ("sndbuf", "all"):
    s.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 1 << 20)

stop_on = time.monotonic() + dur

if mode in ("rxthread", "all"):
    threading.Thread(target=rx_worker, args=(s,), daemon=True).start()

if mode == "all":
    # 节点是同一个 socket 上：一条阻塞接收线程 + 两条发送定时器
    # （占空比 2 帧/20ms + 心跳 2 帧/50ms，合计 140 帧/秒）
    threading.Thread(target=sender, args=(s, 8, 0.020, flags, 2, stop_on), daemon=True).start()
    threading.Thread(target=sender, args=(s, 8, 0.050, flags, 2, stop_on), daemon=True).start()
else:
    nframes = 2 if mode == "burst2" else 1
    per = (1.0 / (rate / 2)) if mode == "burst2" else period
    threading.Thread(target=sender,
                     args=(s, payload, per, flags, nframes, stop_on), daemon=True).start()

prev_tx, prev_rx = rd("tx_packets"), rd("rx_packets")
nxt_rep = time.monotonic() + 1.0
bad = 0
t0 = time.monotonic()

while time.monotonic() < stop_on:
    time.sleep(0.2)
    now = time.monotonic()
    if now >= nxt_rep:
        ctx, crx = rd("tx_packets"), rd("rx_packets")
        tec, st = tec_state()
        line = (f"  t={now - t0:4.1f}s  TX+{ctx - prev_tx:<4d} "
                f"RX+{crx - prev_rx:<4d} TEC={tec:<4d} {st}")
        trouble = (st != "ERROR-ACTIVE") or \
                  (baseline_rx > 100 and (crx - prev_rx) < baseline_rx * 0.7)
        if trouble:
            bad += 1
            line += "   ← 异常"
        print(line, flush=True)
        prev_tx, prev_rx = ctx, crx
        nxt_rep += 1.0

STOP.set()
time.sleep(0.2)
sys.exit(1 if bad else 0)
PY
}

main() {
    command -v cansend >/dev/null || { log "找不到 cansend（apt install can-utils）"; exit 1; }
    if pgrep -f 'turn_on_robot/turn_on_robot' >/dev/null; then
        log "⚠️ turn_on_robot 还在跑，先停掉：pkill -f 'turn_on_robot/turn_on_robot'"
        exit 1
    fi

    local modes=("base" "dontwait" "sndbuf" "rxthread" "burst2" "all")
    local labels=("1 基线（阻塞 send / 无接收 / 单帧）"
                  "2 +MSG_DONTWAIT"
                  "3 +SO_SNDBUF 1MB"
                  "4 +接收线程 & CAN_RAW_FILTER（同一 socket）"
                  "5 +两帧背靠背"
                  "6 全组合（等价节点行为）")
    local failed=""

    hr
    log "逐项加回节点行为，每轮 ${ROUND_SECONDS}s，速率 ${RATE} 帧/秒"
    hr

    local i
    for i in "${!modes[@]}"; do
        echo
        log "—— 第 ${labels[$i]} ——"
        reprobe || { log "重探失败，跳过"; continue; }
        bring_up_normal || { log "bring_up 失败，跳过"; continue; }
        if ! wait_for_bus; then log "总线上没帧（底盘没上电？），跳过"; continue; fi
        local e0 e1 rc=0
        e0=$(echo_skb_count)
        run_round "${modes[$i]}" || rc=1
        e1=$(echo_skb_count)
        local d_echo=$((e1 - e0))
        log "  本轮 echo_skb BUG 新增 ${d_echo} 条"
        if [ "$d_echo" -gt 0 ]; then
            log "  ↑ echo_skb 槽位泄漏已经发生 —— 这是最早的第一现场，比 TEC 超限还早"
            rc=1
        fi
        if [ "$rc" -ne 0 ]; then
            log "  ❌ 本轮失败"
            failed="${failed}${modes[$i]} "
        else
            log "  ✅ 本轮通过"
        fi
    done

    echo
    hr
    log "结论：第一个失败的轮次就是元凶"
    hr
    if [ -z "$failed" ]; then
        log "六轮全过 —— 节点代码的这些差异都不足以搞坏总线。"
        log "剩下唯一的差别是帧 ID（节点 0x0004/0x0005 vs 探针 0x123）和 ROS/DDS 线程。"
        log "下一步：给节点加参数分别关掉 DONTWAIT / SNDBUF 实测对比。"
    else
        log "失败轮次：$failed"
        log "按上面对应表定位："
        log "  dontwait → MSG_DONTWAIT 有问题，改回阻塞 send 或加发送节流"
        log "  sndbuf   → 去掉 SO_SNDBUF 1MB 的放大"
        log "  rxthread → 收发同 socket 的接收线程有问题，拆成两个 socket"
        log "  burst2   → 背靠背连发有问题，两帧之间加间隔"
        log "  all      → 综合行为问题，按上面顺序逐项关掉"
    fi
}

main "$@"
