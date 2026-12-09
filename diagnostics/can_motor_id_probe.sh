#!/bin/bash
# 单帧探测：0x0004 到底为什么不被 ACK。
#
# 已经排除的（2026-10-17 实测）：
#   · 物理层 / 收发器 / 终端电阻 —— 冷驱动单帧能发
#   · 载荷 —— 同样的 03 00 00... 在 0x006/0x007/0x123 上全过
#   · 驱动代码路径 —— 六轮 bisect（DONTWAIT/SNDBUF/收发同socket/背靠背/全组合）全过
# 已知：干净驱动上 5Hz(约42帧/秒) 全绿、50Hz(140帧/秒) 1 秒内崩。
# 本脚本用单帧确认「电机 ID 本身能不能被 ACK」，与频率无关。
#
# 本脚本只发两帧，都是节点正常运行时会发的帧：
#   第 1 帧  004#0000000000000000   心跳（节点每 50ms 发一次，载荷不含占空比）
#   第 2 帧  004#0300000000000000   零占空比指令（节点停车时发的）
# 每帧之后被动监听 2 秒：
#   · 如果抓包里出现多于「我们自己那一帧」的 004/005 帧 → 底盘确实在回帧，撞帧成立
#   · TEC +8  → 发了但没人 ACK
#   · TEC -1  → 发了且被 ACK
#   · TEC 不变 → 根本没发出去（echo_skb 槽位还堵着）
#
# 用法：sudo ./diagnostics/can_motor_id_probe.sh

set -u

DEV="c310000.mttcan"
DRV="/sys/bus/platform/drivers/mttcan"
IFACE="${IFACE:-can0}"
BITRATE="500000"
RESTART_MS="100"
LOG=/tmp/can_motor_id_probe.log

if [ "$(id -u)" -ne 0 ]; then echo "需要 root（sudo $0）"; exit 1; fi

hr() { printf '%s\n' "──────────────────────────────────────────────────────────"; }
log() { echo "[id-probe] $*"; }
stat_of() { cat "/sys/class/net/$IFACE/statistics/$1" 2>/dev/null || echo 0; }
tec()   { ip -details link show "$IFACE" 2>/dev/null | grep -o 'berr-counter tx [0-9]*' | awk '{print $3}'; }
state() { ip -details link show "$IFACE" 2>/dev/null | grep -o 'can state [A-Z-]*' | awk '{print $3}'; }
echo_skb_count() { dmesg 2>/dev/null | grep -c 'echo_skb' || true; }

rebind() {
    echo "$DEV" > "$DRV/unbind" || return 1
    sleep 1
    echo "$DEV" > "$DRV/bind" || return 1
    sleep 1
    ip link set "$IFACE" type can bitrate "$BITRATE" restart-ms "$RESTART_MS" loopback off || return 1
    ip link set "$IFACE" up || return 1
    sleep 1
}

if [ ! -e "$DRV/$DEV" ]; then log "找不到 $DRV/$DEV"; exit 1; fi
command -v candump >/dev/null || { log "缺 candump（apt install can-utils）"; exit 1; }

log "重置驱动到干净状态"
rebind || { log "rebind 失败"; exit 1; }
log "起始: TEC=$(tec) 状态=$(state) tx=$(stat_of tx_packets)"

one_frame() {
    local label="$1" frame="$2" tag="$3"
    hr
    log "测试 $label：$frame（只发 1 帧）"
    hr

    local t0 s0 tx0 e0
    t0=$(tec); s0=$(state); tx0=$(stat_of tx_packets); e0=$(echo_skb_count)

    timeout 4 candump -t a -e "$IFACE" > "$LOG" 2>&1 &
    local cd=$!
    sleep 0.5

    cansend "$IFACE" "$frame" || log "  cansend 返回非 0"
    sleep 2.0

    kill $cd 2>/dev/null; wait $cd 2>/dev/null
    sleep 0.3

    local t1 s1 tx1 e1
    t1=$(tec); s1=$(state); tx1=$(stat_of tx_packets); e1=$(echo_skb_count)
    local dtec=$((t1 - t0)) dtx=$((tx1 - tx0)) des=$((e1 - e0))
    local verdict
    if   [ "$dtec" -ge 8 ]; then verdict="❌ 发出去了但没人 ACK（TEC +$dtec ≈ $((dtec/8)) 次失败）"
    elif [ "$dtec" -le -1 ]; then verdict="✅ 发出去了且被 ACK（TEC $dtec）"
    elif [ "$dtx" -eq 0 ]; then verdict="⚠️ 帧没上总线（tx_packets 不涨，echo_skb 槽位堵着？）"
    else verdict="? TEC 没动但 tx 涨了 —— 需结合下面的抓包看"
    fi

    log "  TEC: $t0 → $t1 (Δ$dtec)   状态: $s0 → $s1"
    log "  tx_packets +$dtx   echo_skb 新增 $des 条"
    log "  判定: $verdict"

    # 抓包里我们发了几帧，多出来的就是底盘回帧
    local n004 n005 nerr nall
    n004=$(grep -cE "[[:space:]]004[[:space:]]" "$LOG" 2>/dev/null || true)
    n005=$(grep -cE "[[:space:]]005[[:space:]]" "$LOG" 2>/dev/null || true)
    nerr=$(grep -cE "[[:space:]][0-9A-Fa-f]{8}[[:space:]]" "$LOG" 2>/dev/null || true)
    nall=$(wc -l < "$LOG")
    log "  抓包 ${nall} 行：004=${n004:-0}  005=${n005:-0}  错误帧=${nerr:-0}"
    if [ "${n004:-0}" -gt 1 ] || [ "${n005:-0}" -gt 0 ]; then
        log "  ⚠️ 出现了我们没有发的 004/005 帧 → 底盘在同一个 ID 上回帧（撞帧假设成立）"
        grep -E "[[:space:]]00[45][[:space:]]" "$LOG" | head -10
    fi
    if [ "${nerr:-0}" -gt 0 ]; then
        log "  ⚠️ 有错误帧："
        grep -E "[[:space:]][0-9A-Fa-f]{8}[[:space:]]" "$LOG" | head -10
    fi
    echo "  —— 抓包原文（004/005 与错误帧）——"
    grep -E "[[:space:]](00[45]|[0-9A-Fa-f]{8})[[:space:]]" "$LOG" 2>/dev/null | head -12 | sed 's/^/    /'
}

one_frame "1 心跳载荷" "004#0000000000000000" heartbeat
one_frame "2 零占空比" "004#0300000000000000" zeroduty

hr
log "测试结束，恢复驱动到干净状态"
rebind && log "已重置: TEC=$(tec) 状态=$(state)" || log "⚠️ 重置失败，请手动 sudo /usr/local/bin/can_recover.sh"
exit 0
