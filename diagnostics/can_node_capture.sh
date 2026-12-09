#!/bin/bash
# 抓一次「节点发 0x0004/0x0005 把总线搞崩」的完整现场。
#
# 已知（2026-10-17）：
#   · 同一状态下 0x006 发 60 帧/秒 → TEC=0，600 帧零异常（RX 稳定 700/秒）
#   · 节点用 0x0004/0x0005 发 60 帧/秒 → 21 秒内 36 次 bus-off
#   · CAN 的 ACK 是控制器对任何有效帧无条件回复，与 ID 无关
#   ⇒ 必须看现场：到底是「没人 ACK」、「底盘自己掉线」还是「出现错误帧」
#
# 抓包判读：
#   · 0x002/0x003 是底盘帧，若在崩溃期间中断 → 底盘自己 bus-off 了
#   · 0x004/0x005 是节点帧，只有我们自己发
#   · 错误帧（-e）会以 2xxxxxxx 的 ID 出现，末字节含错误类型
#
# 不需要 root。跑完驱动大概率是脏的，需要：
#   sudo /usr/local/bin/can_recover.sh
#
# 用法：./diagnostics/can_node_capture.sh [duty_period_ms] [seconds] [heartbeat_period_ms]

set -u

PERIOD="${1:-100}"
DUR="${2:-12}"
HEARTBEAT="${3:-50}"
IFACE="${IFACE:-can0}"
LOG="/tmp/can_node_capture.log"
NODELOG="/tmp/can_node_capture_node.log"

tec()   { ip -details link show "$IFACE" 2>/dev/null | grep -o 'berr-counter tx [0-9]*' | awk '{print $3}'; }
state() { ip -details link show "$IFACE" 2>/dev/null | grep -o 'can state [A-Z-]*' | awk '{print $3}'; }
stat_of() { cat "/sys/class/net/$IFACE/statistics/$1" 2>/dev/null || echo 0; }

pkill -x turn_on_robot 2>/dev/null
sleep 0.5
if pgrep -x turn_on_robot >/dev/null 2>&1; then echo "节点没停掉"; exit 1; fi

echo "起始: TEC=$(tec) 状态=$(state) tx=$(stat_of tx_packets) rx=$(stat_of rx_packets)"
if [ "$(state)" != "ERROR-ACTIVE" ]; then
    echo "⚠️ 驱动不干净，先 sudo /usr/local/bin/can_recover.sh"; exit 1
fi

set +u
source /opt/ros/humble/setup.bash 2>/dev/null
source /home/yu/cleaner/install/setup.bash 2>/dev/null
set -u

PF=$(mktemp /tmp/node_cap_XXXX.yaml)
cat > "$PF" <<EOF
/serial_can_bridge_node:
  ros__parameters:
    duty_send_period_ms: ${PERIOD}
    heartbeat_period_ms: ${HEARTBEAT}
EOF
chmod 644 "$PF"

# -L（log 格式）和 -e（人类可读错误帧）不能同时用，会直接打 "options!" 然后退出。
timeout "$((DUR + 6))" candump -t a -e "$IFACE" > "$LOG" 2>&1 &
CANDUMP_PID=$!
sleep 0.5

timeout "$((DUR + 4))" ros2 run turn_on_robot turn_on_robot \
    --ros-args --params-file "$PF" > "$NODELOG" 2>&1 &
sleep 1

echo "▶ duty=${PERIOD}ms 心跳=${HEARTBEAT}ms 跑 ${DUR}s，抓包 → $LOG"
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

pkill -x turn_on_robot 2>/dev/null
sleep 1
kill $CANDUMP_PID 2>/dev/null; wait $CANDUMP_PID 2>/dev/null
rm -f "$PF"

echo
echo "════ 抓包分析（$(wc -l < "$LOG") 行）════"
echo "-- 各 ID 帧数 --"
awk '$2=="can0"{print $3}' "$LOG" | sort | uniq -c | sort -rn | head -12

echo "-- 错误帧（-e 人类可读格式，含 ERRORFRAME）--"
grep -A4 'ERRORFRAME' "$LOG" | head -30
echo "  错误帧总数: $(grep -c 'ERRORFRAME' "$LOG")"

echo "-- 每秒底盘帧数（0x002+0x003）--"
grep -E ' (002|003) ' "$LOG" | awk -F'[.(]' '{print $2}' | uniq -c | tail -20

echo
echo "结束: TEC=$(tec) 状态=$(state)"
echo "节点日志尾部:"; tail -6 "$NODELOG" | sed 's/^/  /'
echo
echo "⚠️ 驱动现在大概率是脏的，收尾请跑：sudo /usr/local/bin/can_recover.sh"
