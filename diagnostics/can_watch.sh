#!/bin/bash
# 盯着 can0 的 TX，一旦卡住立刻把现场全部打出来。
#
# 用途：配合受控复现。
#   终端 1：sudo ./diagnostics/can_watch.sh          # 先开监视
#   终端 2：ros2 run turn_on_robot turn_on_robot      # 再启动节点
#
# 关键前提：启动节点前驱动必须是干净的。先跑一次 can_tx_probe.sh（它的测试 A
# 会 unbind/bind），或者直接 sudo /usr/local/bin/can_recover.sh，然后确认
#   ip -details link show can0   显示 ERROR-ACTIVE、berr-counter tx 0。
# 如果启动节点时驱动已经是 ERROR-PASSIVE，测出来的东西没有意义。
#
# 每秒打印一行；连续 2 个窗口 tx_packets 不涨而 RX 仍在涨，判定卡死并抓现场。

set -u

IFACE="${IFACE:-can0}"
INTERVAL="${INTERVAL:-1}"
DURATION="${DURATION:-180}"

stat_of() { cat "/sys/class/net/$IFACE/statistics/$1" 2>/dev/null || echo 0; }

tec() {
    ip -details link show "$IFACE" 2>/dev/null \
        | grep -o 'berr-counter tx [0-9]*' | awk '{print $3}'
}
state() {
    ip -details link show "$IFACE" 2>/dev/null \
        | grep -o 'can state [A-Z-]*' | awk '{print $3}'
}

node_pids() {
    pgrep -f 'lib/turn_on_robot/turn_on_robot' 2>/dev/null || pgrep -x turn_on_robot 2>/dev/null
}

dump_scene() {
    echo
    echo "════════════════════ 现场快照 ════════════════════"
    echo "--- can0 状态/计数 ---"
    ip -details -statistics link show "$IFACE" 2>/dev/null | sed -n '3p;12,15p'
    echo
    echo "--- qdisc（看 backlog 是否顶满 qlen）---"
    tc -s qdisc show dev "$IFACE" 2>/dev/null | head -4
    echo
    echo "--- CAN 中断落在哪个 CPU ---"
    local irq
    irq=$(grep "$IFACE" /proc/interrupts | awk -F: '{print $1}' | tr -d ' ')
    if [ -n "$irq" ]; then
        echo "  IRQ $irq  亲和=$(cat /proc/irq/$irq/smp_affinity_list 2>/dev/null)"
        grep "$IFACE" /proc/interrupts
    fi
    echo
    echo "--- 节点线程在哪个 CPU（PSR=当前CPU, %CPU=单核百分比）---"
    local pids p
    pids=$(node_pids)
    if [ -n "$pids" ]; then
        for p in $pids; do
            echo "  PID $p"
            ps -L -p "$p" -o tid,psr,pcpu,stat,comm 2>/dev/null | head -30
        done
    else
        echo "  节点没在跑"
    fi
    echo
    echo "--- 最近 3 秒内核 mttcan 日志 ---"
    journalctl -b -k --no-pager --since "$(date -d '-3 seconds' '+%F %T')" 2>/dev/null \
        | grep -iE 'mttcan|can0' | tail -25
    echo "══════════════════════════════════════════════════"
}

echo "[can-watch] 监视 $IFACE，每 ${INTERVAL}s 一行，最多 ${DURATION}s"
echo "[can-watch] 现在就去另一个终端启动节点"
printf "%-8s %-10s %-10s %-6s %-14s %s\n" "t" "TX增量" "RX增量" "TEC" "状态" ""
echo "─────────────────────────────────────────────────────────────────"

t0=$(date +%s)
prev_tx=$(stat_of tx_packets)
prev_rx=$(stat_of rx_packets)
zero_streak=0
seen_tx=0

while :; do
    sleep "$INTERVAL"
    now=$(( $(date +%s) - t0 ))
    cur_tx=$(stat_of tx_packets)
    cur_rx=$(stat_of rx_packets)
    d_tx=$((cur_tx - prev_tx))
    d_rx=$((cur_rx - prev_rx))
    st=$(state); tc_v=$(tec)

    note=""
    [ "$seen_tx" -eq 0 ] && note="  (还没见到 TX 增长，节点没发送？)"
    printf "%-8s %-10s %-10s %-6s %-14s%s\n" \
        "t=${now}s" "+${d_tx}" "+${d_rx}" "${tc_v:-?}" "${st:-?}" "$note"

    # 必须先见过 TX 正常增长，之后的「归零」才说明是卡死而不是一直没发。
    if [ "$d_tx" -gt 0 ]; then
        seen_tx=1
        zero_streak=0
    elif [ "$seen_tx" -eq 1 ] && [ "$d_rx" -gt 0 ]; then
        zero_streak=$((zero_streak + 1))
    else
        zero_streak=0
    fi

    if [ "$zero_streak" -ge 2 ]; then
        echo
        echo "[can-watch] ⚠️ TX 卡死：连续 2 个窗口 tx_packets 不涨而 RX 仍在涨"
        dump_scene
        exit 1
    fi

    prev_tx=$cur_tx
    prev_rx=$cur_rx

    if [ "$now" -ge "$DURATION" ]; then
        if [ "$seen_tx" -eq 1 ]; then
            echo "[can-watch] ${DURATION}s 内 TX 一直正常"
        else
            echo "[can-watch] ${DURATION}s 内一次 TX 都没见到 —— 节点没启动，或没在发帧"
        fi
        exit 0
    fi
done
