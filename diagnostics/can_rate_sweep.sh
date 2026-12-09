#!/bin/bash
# 找出 0x0004/0x0005 持续发送的「安全速率」。
#
# 背景（2026-10-17，已证伪）：
#   · 2ms 帧间距节流实测生效（发送侧最小 2.06ms），但默认配置仍 80ms 内 bus-off
#   · 抓包里的 0.26ms 间隔是驱动回显被重发压缩的假象，不是真实发送节奏
#   ⇒ 变量不是「突发间距」，更可能是「持续帧率」
#
# 每一档都从干净驱动开始，跑固定时长，看是否保持 ERROR-ACTIVE。
# 全部零占空比（无 cmd_vel），车不动。
#
# 用法：./diagnostics/can_rate_sweep.sh [每档秒数]

set -u

DUR="${1:-8}"
IFACE="${IFACE:-can0}"
LOG="/tmp/can_rate_sweep.log"
: > "$LOG"

tec()   { ip -details link show "$IFACE" 2>/dev/null | grep -o 'berr-counter tx [0-9]*' | awk '{print $3}'; }
state() { ip -details link show "$IFACE" 2>/dev/null | grep -o 'can state [A-Z-]*' | awk '{print $3}'; }
txpkts(){ cat "/sys/class/net/$IFACE/statistics/tx_packets" 2>/dev/null || echo 0; }

recover() {
    echo 0 | sudo -S /usr/local/bin/can_recover.sh >/dev/null 2>&1
    sleep 1
}

set +u
source /opt/ros/humble/setup.bash 2>/dev/null
source /home/yu/cleaner/install/setup.bash 2>/dev/null
set -u

# 标签 duty心跳_ms hb周期_ms 预计总帧率(帧/s)
CASES=(
  "duty-only  10000 200"
  "duty-only  10000  50"
  "duty-only  10000  20"
  "hb-only      200 10000"
  "hb-only       50 10000"
  "hb-only       20 10000"
  "both         200   200"
  "both          50    50"
  "both          20    50"
)

run_case() {
    local label="$1" duty="$2" hb="$3"
    pkill -x turn_on_robot 2>/dev/null; sleep 0.3
    recover
    local st; st=$(state)
    if [ "$st" != "ERROR-ACTIVE" ]; then
        echo "$label duty=${duty}ms hb=${hb}ms : 驱动不干净($st)" | tee -a "$LOG"
        return 2
    fi

    local pf; pf=$(mktemp /tmp/rate_XXXX.yaml)
    cat > "$pf" <<EOF
/serial_can_bridge_node:
  ros__parameters:
    duty_send_period_ms: ${duty}
    heartbeat_period_ms: ${hb}
EOF
    local tx0; tx0=$(txpkts)
    local nodlog; nodlog=$(mktemp /tmp/rate_node_XXXX.log)
    timeout "$((DUR + 2))" ros2 run turn_on_robot turn_on_robot \
        --ros-args --params-file "$pf" > "$nodlog" 2>&1 &
    local pid=$!
    sleep "$DUR"
    local tx1; tx1=$(txpkts)
    local st1; st1=$(state); local tec1; tec1=$(tec)
    kill $pid 2>/dev/null; pkill -x turn_on_robot 2>/dev/null; wait $pid 2>/dev/null
    rm -f "$pf"
    local rate=$(( (tx1 - tx0) / DUR ))
    local expect=0
    if [ "$duty" != "10000" ]; then expect=$(( expect + 2000/duty )); fi
    if [ "$hb"   != "10000" ]; then expect=$(( expect + 2000/hb )); fi
    printf "%-10s duty=%-5s hb=%-5s 期望≈%3d帧/s 实发=%3d帧/s  状态=%-14s TEC=%s\n" \
        "$label" "$duty" "$hb" "$expect" "$rate" "$st1" "$tec1" | tee -a "$LOG"
    if [ "$st1" != "ERROR-ACTIVE" ] || [ "$tec1" != "0" ]; then
        echo "           └─ 节点日志: $(grep -iE 'CAN 发送丢弃|节流|TXTRACE' "$nodlog" | tail -2 | tr '\n' ' ')" | tee -a "$LOG"
        return 1
    fi
    return 0
}

echo "═══ CAN 持续速率扫描（每档 ${DUR}s，零占空比）═══" | tee -a "$LOG"
for c in "${CASES[@]}"; do
    # shellcheck disable=SC2086
    set -- $c
    run_case "$1" "$2" "$3"
    rc=$?
    if [ $rc -eq 2 ]; then echo "驱动无法恢复，中止"; break; fi
done
echo
echo "结束状态: $(state) TEC=$(tec)"
echo "⚠️ 若最后非 ACTIVE/TEC=0，请重置: sudo /usr/local/bin/can_recover.sh"
