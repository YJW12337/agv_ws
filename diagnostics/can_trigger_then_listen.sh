#!/bin/bash
# 触发一次（第 10 秒的第一对 duty 帧）之后立刻停掉我们所有发送，静听 60 秒。
#
# 要分辨的两件事：
#   · 底盘自己掉线   → 静听期间 0x002/0x003 会出现 ~100ms 的空洞
#   · 只是我们发不出去 → 静听期间底盘帧依然平滑，空洞 0
#
# 为什么能分辨：bus-off 只发生在「我们发帧失败」时。停止发送后控制器
# 会自动恢复（restart-ms 100），恢复后只是接收方，底盘若正常就该连续发帧。
#
# 安全性：不发 /cmd_vel，第 10 秒那一对 duty 帧是零占空比（03 00 00...）。
# 用法：./diagnostics/can_trigger_then_listen.sh [listen_seconds]

set -u

DUR=12          # 节点运行时长：保证第 10 秒那一对 duty 帧发出去
LISTEN="${1:-60}"
IFACE="${IFACE:-can0}"
TRIG_LOG=/tmp/can_trigger_capture.log
LISTEN_LOG=/tmp/can_listen_capture.log
NODELOG=/tmp/can_trigger_node.log

tec()   { ip -details link show "$IFACE" 2>/dev/null | grep -o 'berr-counter tx [0-9]*' | awk '{print $3}'; }
state() { ip -details link show "$IFACE" 2>/dev/null | grep -o 'can state [A-Z-]*' | awk '{print $3}'; }
stat_of() { cat "/sys/class/net/$IFACE/statistics/$1" 2>/dev/null || echo 0; }
hr() { printf '%s\n' "──────────────────────────────────────────────────────────"; }

pkill -x turn_on_robot 2>/dev/null
sleep 0.5
if pgrep -x turn_on_robot >/dev/null 2>&1; then echo "节点没停掉"; exit 1; fi

echo "起始: TEC=$(tec) 状态=$(state) tx=$(stat_of tx_packets) rx=$(stat_of rx_packets)"
if [ "$(state)" != "ERROR-ACTIVE" ] || [ "$(tec)" != "0" ]; then
    echo "⚠️ 驱动不干净，先 sudo /usr/local/bin/can_recover.sh"; exit 1
fi

set +u
source /opt/ros/humble/setup.bash 2>/dev/null
source /home/yu/cleaner/install/setup.bash 2>/dev/null
set -u

PF=$(mktemp /tmp/trigger_XXXX.yaml)
cat > "$PF" <<EOF
/serial_can_bridge_node:
  ros__parameters:
    duty_send_period_ms: 10000
    heartbeat_period_ms: 100
EOF
chmod 644 "$PF"

hr
echo "▶ 阶段 1：节点 duty=10000ms 心跳=100ms 跑 ${DUR}s（第一对 duty 帧在第 10 秒）"
hr
# -L：epoch 时间戳，便于精确算帧间隔
timeout "$((DUR + 4))" candump -L "$IFACE" > "$TRIG_LOG" 2>&1 &
CD=$!
sleep 0.5
timeout "$((DUR + 3))" ros2 run turn_on_robot turn_on_robot \
    --ros-args --params-file "$PF" > "$NODELOG" 2>&1 &
sleep 1

START=$(date +%s)
PT=$(stat_of tx_packets); PR=$(stat_of rx_packets)
while [ $(( $(date +%s) - START )) -lt "$DUR" ]; do
    sleep 1
    CT=$(stat_of tx_packets); CR=$(stat_of rx_packets)
    printf "  t=%2ds TEC=%-4s %-14s TX+%-4s RX+%-4s\n" \
        "$(( $(date +%s) - START ))" "$(tec)" "$(state)" \
        "$((CT-PT))" "$((CR-PR))"
    PT=$CT; PR=$CR
done

# 立刻停掉我们所有的发送
pkill -x turn_on_robot 2>/dev/null
kill $CD 2>/dev/null; wait $CD 2>/dev/null
rm -f "$PF"
sleep 0.3

echo
echo "  节点日志: $(grep -o '占空比发送:.*' "$NODELOG" | tail -1)"
echo "  阶段 1 抓包: $(wc -l < "$TRIG_LOG") 行"
echo "  停发后状态: TEC=$(tec) 状态=$(state)"

hr
echo "▶ 阶段 2：完全不发帧，静听 ${LISTEN}s"
hr
timeout "$((LISTEN + 3))" candump -L "$IFACE" > "$LISTEN_LOG" 2>&1
echo "  静听结束: $(wc -l < "$LISTEN_LOG") 行  TEC=$(tec) 状态=$(state)"

hr
echo "════ 阶段 2 分析：底盘帧（0x002/0x003）帧间隔 ════"
awk '
    $2=="can0" && ($3 ~ /^002#/ || $3 ~ /^003#/) {
        ts=$1; gsub(/[()]/,"",ts)
        if (first=="") first=ts
        if (prev!="") {
            d = ts - prev
            n++
            if (d > max) { max = d; maxat = prev }
            if (d > 0.050) { gaps++; if (gaps<=15) printf "   空洞 %.3fs @ %.6f\n", d, prev }
        }
        prev = ts
    }
    END {
        span = prev - first
        printf "  底盘帧总数=%d  平均间隔=%.3fms  最大间隔=%.1fms  空洞(>50ms)=%d\n",
               n+1, (n>0 ? span*1000/n : 0), max*1000, gaps+0
        if (max > 0) printf "  最大间隔位置: %.6f\n", maxat
    }
' "$LISTEN_LOG"

echo
echo "════ 阶段 2 各 ID 帧数 ════"
awk '$2=="can0"{print $3}' "$LISTEN_LOG" | cut -d'#' -f1 | sort | uniq -c | sort -rn | head -8

echo
echo "════ 阶段 1 尾部（触发前后 20 帧底盘帧）════"
grep -E ' (002|003)#' "$TRIG_LOG" | tail -20 | sed 's/^/  /'
echo
echo "结束状态: TEC=$(tec) 状态=$(state)"
echo "如需重置: sudo /usr/local/bin/can_recover.sh"
