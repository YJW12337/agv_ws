#!/bin/bash
# 一次性诊断：can0 的 TX 到底坏在哪一层。
#
# ── 背景（2026-10-17 实测）────────────────────────────────────────
# 症状：底盘 RX 正常（705 帧/秒、零错误），我们 TX 发不出去；
#       TEC 反复冲到 255 → BUS-OFF → restart-ms 100 拉回来 → 再撞死；
#       echo_skb occupied、qdisc 堵死、连独立 cansend 都 ENOBUFS。
#       节点跑起来后 RX 还会从 705/秒 掉到 ~380/秒 —— 整条总线都在错误里。
#
# ── 三个测试 ─────────────────────────────────────────────────────
#   A 冷驱动单帧：unbind/bind 出全新状态，只发 1 帧 —— 排除负载和记账因素
#   B 内部 loopback：绕开收发器和总线，只测控制器 TX
#   C 载荷对比：同速率下发 1 字节 vs 8 字节帧，同时盯 TX/RX/TEC
#      ← 节点发 8 字节，之前的压测只发了 1 字节，这是漏掉的关键变量。
#        8 字节帧上总线时长接近 2 倍，对信号质量要求更高。若只有 8 字节挂，
#        说明总线处于物理临界状态（终端电阻/走线/共模干扰），不是驱动 bug。
#
# 结论对照：
#   A 不通           → 物理层或控制器层，看 B
#   B 也不通         → mttcan 控制器/驱动层故障
#   B 通、A 不通     → 控制器好，查收发器 / CAN_H-CAN_L / 120Ω 终端电阻
#   A 通、C 只有 8 字节那轮挂 → 总线物理临界（信号完整性问题）
#   A 通、C 两轮都挂 → 持续发送就挂，与长度无关
#   A 通、C 两轮都过 → 链路本身没问题，差异在节点代码（MSG_DONTWAIT /
#                       SO_SNDBUF / 接收线程 / 两个定时器）
#
# ⚠️ 运行前先停掉 turn_on_robot 节点：
#      pkill -f 'turn_on_robot/turn_on_robot'
# ⚠️ 会 unbind/bind 驱动，这期间底盘收不到指令。
# ⚠️ 探针帧 ID 用 0x123。底盘用 0x0002/0x0003，我们用 0x0004/0x0005。
#    绝不能改成 0x0004/0x0005 —— 那是电机占空比指令，任意数据会让车动。
#
# 用法：
#   sudo ./diagnostics/can_tx_probe.sh
#   STRESS_SECONDS=20 sudo ./diagnostics/can_tx_probe.sh
#   SKIP_AB=1 sudo ./diagnostics/can_tx_probe.sh      # 跳过 A/B 直接做 C

set -u

DEV="c310000.mttcan"
DRV="/sys/bus/platform/drivers/mttcan"
IFACE="${IFACE:-can0}"
BITRATE="500000"
RESTART_MS="100"
PROBE_ID="${PROBE_ID:-123}"
STRESS_SECONDS="${STRESS_SECONDS:-20}"
TX_RATE="${TX_RATE:-140}"
SKIP_AB="${SKIP_AB:-0}"

if [ "$(id -u)" -ne 0 ]; then
    echo "需要 root 权限运行（sudo $0）"
    exit 1
fi

hr() { printf '%s\n' "────────────────────────────────────────────────────────"; }
log() { echo "[tx-probe] $*"; }

stat_of() { cat "/sys/class/net/$IFACE/statistics/$1" 2>/dev/null || echo 0; }
tx_now() { stat_of tx_packets; }
rx_now() { stat_of rx_packets; }

tec_now() {
    ip -details link show "$IFACE" 2>/dev/null \
        | grep -o 'berr-counter tx [0-9]*' | awk '{print $3}'
}
state_now() {
    ip -details link show "$IFACE" 2>/dev/null \
        | grep -o 'can state [A-Z-]*' | awk '{print $3}'
}

bring_up_normal() {
    ip link set "$IFACE" down 2>/dev/null
    # loopback off 必须显式写：只设 bitrate/restart-ms 不会清掉 loopback 标志，
    # 接口会一直卡在 <LOOPBACK> 模式，收不到总线上的帧。
    ip link set "$IFACE" type can bitrate "$BITRATE" restart-ms "$RESTART_MS" loopback off || return 1
    ip link set "$IFACE" up || return 1
    ip -details link show "$IFACE" 2>/dev/null | grep -q '<LOOPBACK>' && return 1
    return 0
}

reprobe() {
    echo "$DEV" > "$DRV/unbind" || return 1
    sleep 1
    echo "$DEV" > "$DRV/bind" || return 1
    sleep 1
    [ -d "/sys/class/net/$IFACE" ]
}

# 等总线出现流量（底盘上电）。TX 需要别人 ACK，总线上没人时测试无意义。
wait_for_bus() {
    local a b i=0
    a=$(rx_now)
    while [ "$i" -lt 8 ]; do
        sleep 1; i=$((i + 1))
        b=$(rx_now)
        if [ "$((b - a))" -gt 0 ]; then
            log "总线活跃：${i} 秒内收到 $((b - a)) 帧"
            return 0
        fi
    done
    return 1
}

# 发 1 帧，返回 tx_packets 增量
send_one() {
    local before after
    before=$(tx_now)
    cansend "$IFACE" "${PROBE_ID}#00" 2>/dev/null
    sleep 0.5
    after=$(tx_now)
    echo "$((after - before))"
}

# 按指定载荷长度压测，同时盯 TX / RX / TEC。
# 返回 0 = 全程健康；1 = 出现错误或 RX 明显下降
run_stress() {
    local payload="$1"
    python3 - "$IFACE" "$TX_RATE" "$STRESS_SECONDS" "$PROBE_ID" "$payload" <<'PY'
import re, socket, struct, subprocess, sys, time

iface, rate, dur, can_id, payload = (
    sys.argv[1], float(sys.argv[2]), float(sys.argv[3]),
    int(sys.argv[4], 0), int(sys.argv[5]))

def rd(name):
    return int(open(f"/sys/class/net/{iface}/statistics/{name}").read())

def tec_state():
    out = subprocess.run(["ip", "-details", "link", "show", iface],
                         capture_output=True, text=True).stdout
    m = re.search(r"berr-counter tx (\d+)", out)
    s = re.search(r"can state ([A-Z-]+)", out)
    return (int(m.group(1)) if m else -1), (s.group(1) if s else "?")

# 基线 RX 速率（1 秒）
r0 = rd("rx_packets"); time.sleep(1.0); baseline_rx = rd("rx_packets") - r0
print(f"  基线 RX = {baseline_rx} 帧/秒")

s = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
s.bind((iface,))
data = bytes([0x00] * payload) + bytes(8 - payload)
frame = struct.pack("=IB3x8s", can_id, payload, data)

period = 1.0 / rate
prev_tx, prev_rx = rd("tx_packets"), rd("rx_packets")
sent = 0
bad = 0
t0 = time.monotonic()
next_send, next_report = t0, t0 + 1.0

while True:
    now = time.monotonic()
    if now - t0 >= dur:
        break
    if now >= next_send:
        try:
            s.send(frame); sent += 1
        except OSError:
            pass
        next_send += period
        if next_send < now:
            next_send = now + period
    if now >= next_report:
        ctx, crx = rd("tx_packets"), rd("rx_packets")
        tec, st = tec_state()
        line = (f"  t={now - t0:4.1f}s  尝试={sent:<5d} "
                f"TX+{ctx - prev_tx:<4d} RX+{crx - prev_rx:<4d} "
                f"TEC={tec:<4d} {st}")
        # 判定：出错，或 RX 掉到基线的 70% 以下（总线被错误风暴拖住）
        trouble = (tec != 0 and st != "ERROR-ACTIVE") or \
                  (baseline_rx > 100 and (crx - prev_rx) < baseline_rx * 0.7)
        if trouble:
            bad += 1
            line += "   ← 异常"
        print(line, flush=True)
        prev_tx, prev_rx = ctx, crx
        next_report += 1.0
    wake = min(next_send, next_report)
    d = wake - time.monotonic()
    if d > 0:
        time.sleep(d)

print(f"  ── 共尝试 {sent} 帧，异常窗口 {bad} 个")
sys.exit(1 if bad else 0)
PY
}

main() {
    command -v cansend >/dev/null || { log "找不到 cansend（apt install can-utils）"; exit 1; }

    if pgrep -f 'turn_on_robot/turn_on_robot' >/dev/null; then
        log "⚠️  turn_on_robot 还在跑，请先停掉再测："
        log "    pkill -f 'turn_on_robot/turn_on_robot'"
        exit 1
    fi

    if [ ! -e "$DRV/$DEV" ]; then
        log "找不到 $DRV/$DEV —— mttcan 驱动没加载？"
        exit 1
    fi

    local A=0 rc8=0 rc1=0

    if [ "$SKIP_AB" -eq 0 ]; then
        hr
        log "测试 A：冷驱动 + 只发 1 帧（排除负载和记账因素）"
        hr
        reprobe || { log "重探失败"; exit 1; }
        bring_up_normal || { log "bring_up 失败"; exit 1; }
        if ! wait_for_bus; then
            log "总线上 8 秒内一帧都没有 —— 底盘没上电，测试无意义，退出"
            exit 0
        fi
        A=$(send_one)
        log "冷驱动后发 1 帧，tx_packets 增量 = $A    TEC=$(tec_now) 状态=$(state_now)"
        [ "$A" -gt 0 ] && log "  → A 通过" || log "  → A 失败：连全新驱动的单帧都发不出去"

        echo
        hr
        log "测试 B：内部 loopback（绕开收发器和总线，只测控制器 TX）"
        hr
        ip link set "$IFACE" down 2>/dev/null
        if ip link set "$IFACE" type can bitrate "$BITRATE" loopback on 2>/dev/null \
           && ip link set "$IFACE" up 2>/dev/null; then
            local btx
            btx=$(send_one)
            log "loopback 下发 1 帧，tx_packets 增量 = $btx"
            [ "$btx" -gt 0 ] && log "  → B 通过：控制器 TX 通路正常" \
                             || log "  → B 失败：控制器/driver 层 TX 就坏了"
        else
            log "  → mttcan 不支持 loopback，跳过"
        fi
        ip link set "$IFACE" down 2>/dev/null
        bring_up_normal || log "恢复普通模式失败"
    fi

    echo
    hr
    log "测试 C：同速率 ${TX_RATE} 帧/秒，对比 1 字节 vs 8 字节载荷"
    log "        同时盯 TX / RX / TEC（只盯 TX 会漏掉总线被拖垮的情况）"
    hr

    for spec in "1:1 字节" "8:8 字节"; do
        local payload="${spec%%:*}" label="${spec##*:}"
        echo
        log "—— 载荷 $label ——"
        reprobe || { log "重探失败"; continue; }
        bring_up_normal || { log "bring_up 失败"; continue; }
        wait_for_bus || { log "总线上没帧，跳过"; continue; }
        if ! run_stress "$payload" "$label"; then
            if [ "$payload" -eq 8 ]; then
                rc8=1
            else
                rc1=1
            fi
        fi
    done

    echo
    hr
    log "结论"
    hr
    if [ "$A" -le 0 ] && [ "$SKIP_AB" -eq 0 ]; then
        log "A 不过 —— 冷驱动单帧都发不出去，问题不在负载。看 B 的结果和接线。"
    elif [ "$rc1" -ne 0 ] && [ "$rc8" -ne 0 ]; then
        log "1 字节和 8 字节都挂 → 与载荷长度无关，是持续发送本身触发。"
        log "  差异可能在节点代码（MSG_DONTWAIT / SO_SNDBUF / 接收线程），下一步逐项排除。"
    elif [ "$rc8" -ne 0 ] && [ "$rc1" -eq 0 ]; then
        log "只有 8 字节挂，1 字节全程正常 → 总线物理临界（信号完整性）。"
        log "  查：120Ω 终端电阻（两端各一个，总共 60Ω）、CAN_H/CAN_L 接线、"
        log "      共模地、走线长度、以及节点与底盘之间的地电位差。"
    else
        log "两轮都过 → CAN 链路本身没问题。差异在节点代码，下一步逐项排除。"
    fi
}

main "$@"
