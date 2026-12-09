#!/bin/bash
# 干净驱动上的单帧判定：0x004/0x005 到底是不是「载荷 03 → 不被 ACK」。
#
# 必须先从干净驱动开始（先跑 sudo /usr/local/bin/can_recover.sh）。
# 脚本自带脏驱动检测：每一步都查内核有没有新出现的 echo_skb BUG，
# 一旦出现就立即中止，因为那说明帧根本没发出去，结果是假的。
#
# 安全性：只发两帧电机 ID 帧，都是零占空比 / 心跳载荷，车不动：
#   004#0000000000000000  心跳载荷对照
#   004#0300000000000000  零占空比指令
#
# 用法：./diagnostics/can_single_frame_probe.sh

set -u

IFACE="${IFACE:-can0}"
LOG=/tmp/can_single_frame.log

tec()   { ip -details link show "$IFACE" 2>/dev/null | grep -o 'berr-counter tx [0-9]*' | awk '{print $3}'; }
state() { ip -details link show "$IFACE" 2>/dev/null | grep -o 'can state [A-Z-]*' | awk '{print $3}'; }
txp()   { cat "/sys/class/net/$IFACE/statistics/tx_packets" 2>/dev/null || echo 0; }
esec()  { journalctl -k --since "@$(date -d '1 second ago' +%s)" 2>/dev/null | grep -c 'echo_skb'; }
hr() { printf '%s\n' "──────────────────────────────────────────────────────────"; }

if [ "$(state)" != "ERROR-ACTIVE" ] || [ "$(tec)" != "0" ]; then
    echo "⚠️ 驱动不干净（TEC=$(tec) 状态=$(state)），先 sudo /usr/local/bin/can_recover.sh"
    exit 1
fi

SINCE=$(date '+%Y-%m-%d %H:%M:%S')
echo "起始: TEC=$(tec) 状态=$(state) tx=$(txp)  内核基线时刻=$SINCE"

probe() {
    local label="$1" frame="$2" out="$LOG.$2"
    hr
    echo "▶ $label：cansend $IFACE $frame"
    local t0 x0
    t0=$(tec); x0=$(txp)

    timeout 4 candump -L "$IFACE" > "$out" 2>&1 &
    local cd=$!
    sleep 0.3
    if ! cansend "$IFACE" "$frame"; then
        echo "  cansend 失败"; kill $cd 2>/dev/null; wait $cd 2>/dev/null; return 1
    fi
    sleep 2.5
    kill $cd 2>/dev/null; wait $cd 2>/dev/null

    local t1 x1 s1 bugs
    t1=$(tec); x1=$(txp); s1=$(state)
    bugs=$(journalctl -k --since "@$(date -d '-20 seconds' +%s)" 2>/dev/null | grep -c 'echo_skb')

    echo "  TEC $t0 → $t1 (Δ$((t1-t0)))   tx_packets +$((x1-x0))   状态=$s1"
    echo "  抓包里的 004/005 帧:"
    grep -E ' 00[45]#' "$out" | sed 's/^/    /'
    echo "  近 20 秒 echo_skb BUG 数: $bugs"

    if [ "$bugs" -gt 0 ]; then
        echo "  ❌ 出现 echo_skb BUG → 帧可能没真正发出去，本帧结果作废"
        return 2
    fi
    if [ $((t1-t0)) -ge 8 ]; then
        echo "  ❌ 发出去了但没人 ACK（TEC +$((t1-t0))）"
    elif [ $((x1-x0)) -ge 1 ]; then
        echo "  ✅ 发出去了且被 ACK"
    else
        echo "  ⚠️ tx_packets 没涨，未上总线"
    fi
}

probe "心跳对照帧" "004#0000000000000000"
RC=$?
if [ "$RC" -eq 2 ]; then
    hr; echo "脏驱动中止。请先 sudo /usr/local/bin/can_recover.sh 再重跑"; exit 2
fi

probe "零占空比指令帧" "004#0300000000000000"
RC=$?
hr
echo "结束: TEC=$(tec) 状态=$(state) tx=$(txp)"
if [ "$RC" -eq 2 ]; then
    echo "驱动已被占死，需要 sudo /usr/local/bin/can_recover.sh"
fi
