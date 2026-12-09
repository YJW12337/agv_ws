#!/bin/bash
# 恢复被 mttcan 驱动 TX 卡死（can_put_echo_skb BUG / bus-off 死循环）的 can0。
#
# 症状：RX 照常（底盘一直在发），TX 一帧都出不去（tx_packets 不涨），
#       只能 unbind/bind 驱动，重启 ROS 节点没用。
#
# 安装：
#   sudo install -m 755 diagnostics/can_recover.sh /usr/local/bin/
#   # 允许 turn_on_robot 节点免密调用（只授权这一个脚本，不给全量 sudo）
#   echo 'yu ALL=(root) NOPASSWD: /usr/local/bin/can_recover.sh' \
#     | sudo tee /etc/sudoers.d/can-recover >/dev/null
#   sudo chmod 440 /etc/sudoers.d/can-recover
#   sudo visudo -c          # 校验语法，必须显示 parsed OK
#
# 手动执行（不用加 sudo，脚本自己会用不上，直接 sudo 跑）：
#   sudo /usr/local/bin/can_recover.sh

set -u

DEV="c310000.mttcan"
DRV="/sys/bus/platform/drivers/mttcan"
IFACE="can0"
BITRATE="500000"
RESTART_MS="100"

log() { echo "[can-recover] $*"; }

if [ "$(id -u)" -ne 0 ]; then
    log "需要 root 权限运行"
    exit 1
fi

if [ ! -e "$DRV/$DEV" ]; then
    log "找不到设备 $DRV/$DEV —— mttcan 驱动是否已加载？"
    ls "$DRV" 2>/dev/null | tr '\n' ' '
    echo
    exit 1
fi

log "unbind $DEV"
echo "$DEV" > "$DRV/unbind" || { log "unbind 失败"; exit 1; }

# 等驱动真正释放：这段窗口里 send() 会返回 ENODEV，属正常
sleep 1

log "bind $DEV"
echo "$DEV" > "$DRV/bind" || { log "bind 失败"; exit 1; }
sleep 1

if [ ! -d "/sys/class/net/$IFACE" ]; then
    log "$IFACE 没出现，恢复失败"
    exit 1
fi

# 驱动重新 bind 后接口是 down 的，bitrate / restart-ms 也要重设。
# restart-ms 尤其重要：没有它就 bus-off 之后不会自动恢复。
log "配置 $IFACE bitrate=$BITRATE restart-ms=$RESTART_MS 并 up"
ip link set "$IFACE" type can bitrate "$BITRATE" restart-ms "$RESTART_MS" || exit 1
ip link set "$IFACE" up || exit 1

log "完成"
ip -details link show "$IFACE" | sed -n '1,4p'
exit 0
