#!/bin/bash
# 用节点自带的参数改变占空比发送频率，观察 mttcan 的 TEC 是否还会冲上去。
#
# 用途：bisect 六轮（0x123 探针）全过后，剩下的差异只有节点真实帧
#       （ID 0x0004/0x0005 + 占空比/心跳载荷）。本脚本不动 ID，
#       只改频率，用来判断「是不是 100Hz 的电机帧把总线拖垮」。
#
# 安全性：不发布 /cmd_vel，节点内部目标占空比 = 0，发出的都是
#         `03 00 00 ...`（零占空比）和 `00 NN ...`（心跳）。车不会动。
#
# 前置条件：驱动必须是干净的
#   sudo /usr/local/bin/can_recover.sh
#   ip -details link show can0   必须是 ERROR-ACTIVE、berr-counter tx 0
#
# 用法：
#   ./diagnostics/can_rate_test.sh 200 20     # 5Hz 占空比（+心跳≈45帧/秒）
#   ./diagnostics/can_rate_test.sh 100 20     # 10Hz（+心跳≈65帧/秒）
#   ./diagnostics/can_rate_test.sh 50  20     # 20Hz（+心跳≈105帧/秒）
#   ./diagnostics/can_rate_test.sh 20  20     # 50Hz（与线上配置一致，140帧/秒）

set -u

PERIOD="${1:-200}"
DURATION="${2:-20}"
IFACE="${IFACE:-can0}"

stat_of() { cat "/sys/class/net/$IFACE/statistics/$1" 2>/dev/null || echo 0; }
tec()   { ip -details link show "$IFACE" 2>/dev/null | grep -o 'berr-counter tx [0-9]*' | awk '{print $3}'; }
state() { ip -details link show "$IFACE" 2>/dev/null | grep -o 'can state [A-Z-]*' | awk '{print $3}'; }

# 注意：节点进程名是 turn_on_robot，但 ros2 run 的 argv 是 install/ 下的符号链接路径。
# 用 pkill -f 容易误伤调用者的 shell，所以只按进程名匹配。
if pgrep -x turn_on_robot >/dev/null 2>&1; then
    echo "turn_on_robot 已在运行，先停掉：pkill -x turn_on_robot"
    exit 1
fi

T0_TEC=$(tec); T0_STATE=$(state)
echo "起始: TEC=${T0_TEC:-?} 状态=${T0_STATE:-?}  tx=$(stat_of tx_packets) rx=$(stat_of rx_packets)"
if [ "${T0_TEC:-1}" != "0" ] || [ "$T0_STATE" != "ERROR-ACTIVE" ]; then
    echo "⚠️  驱动不干净，先跑：sudo /usr/local/bin/can_recover.sh"
    exit 1
fi

# ROS 的 setup.bash 会引用未定义变量（AMENT_TRACE_SETUP_FILES 等），
# 本脚本开着 set -u，非交互 shell 会直接退出。source 期间必须临时关掉。
set +u
source /opt/ros/humble/setup.bash 2>/dev/null
source /home/yu/cleaner/install/setup.bash 2>/dev/null
set -u

# ⚠️ 不能用 `-p duty_send_period_ms:=...`：节点名是硬编码的 serial_can_bridge_node，
# 而 -p 的覆盖规则按节点名匹配（可执行文件叫 turn_on_robot），会被静默忽略。
# 用带节点名的参数文件才可靠。
PARAM_FILE="$(mktemp /tmp/can_rate_test_XXXX.yaml)"
cat > "$PARAM_FILE" <<EOF
/serial_can_bridge_node:
  ros__parameters:
    duty_send_period_ms: ${PERIOD}
EOF

echo "▶ duty_send_period_ms=${PERIOD}ms，跑 ${DURATION}s（零占空比，不发 cmd_vel）"
echo "  参数文件: $PARAM_FILE"
timeout "$((DURATION + 4))" ros2 run turn_on_robot turn_on_robot \
    --ros-args --params-file "$PARAM_FILE" \
    > /tmp/can_rate_test_node.log 2>&1 &
NODE_WRAPPER=$!
sleep 2

# 校验参数真的生效了（上一版就是在这里被静默忽略，白跑一轮）
ACTUAL=$(timeout 5 ros2 param get /serial_can_bridge_node duty_send_period_ms 2>/dev/null | tail -1)
echo "  实际生效值: ${ACTUAL:-<查不到>}"
case "$ACTUAL" in
    *"$PERIOD"*) ;;
    *) echo "  ⚠️  参数没生效，本次结果不可信";;
esac

PT=$(stat_of tx_packets); PR=$(stat_of rx_packets)
MAX_TEC=0; BAD=0; BOFF=0; PREV_STATE=""

for i in $(seq 1 "$DURATION"); do
    sleep 1
    CT=$(stat_of tx_packets); CR=$(stat_of rx_packets)
    TV=$(tec); SV=$(state)
    [ -n "${TV:-}" ] && [ "$TV" -gt "$MAX_TEC" ] && MAX_TEC=$TV
    [ "$SV" = "BUS-OFF" ] && BOFF=$((BOFF + 1))
    [ "$SV" != "ERROR-ACTIVE" ] && BAD=$((BAD + 1))
    printf "  t=%3ds  TX+%-5s RX+%-5s TEC=%-4s %s\n" \
        "$i" "$((CT-PT))" "$((CR-PR))" "${TV:-?}" "${SV:-?}"
    PT=$CT; PR=$CR; PREV_STATE=$SV
done

pkill -x turn_on_robot 2>/dev/null
pkill -f 'ros2 run turn_on_robot turn_on_robot$' 2>/dev/null
sleep 1

echo
echo "────────────────────────────────────────────"
echo "  period=${PERIOD}ms  最大 TEC=$MAX_TEC  非 ACTIVE 窗口=$BAD  BUS-OFF 窗口=$BOFF"
if [ "$MAX_TEC" -eq 0 ] && [ "$BAD" -eq 0 ]; then
    echo "  ✅ 全程健康 —— 这个频率没问题"
else
    echo "  ❌ 出错了 —— 这个频率会拖垮总线"
    echo "  注意：失败后驱动留下被占死的 echo_skb 槽位，下一次测试前必须"
    echo "        sudo /usr/local/bin/can_recover.sh，否则结果不可信。"
fi
echo "  节点日志: /tmp/can_rate_test_node.log"
