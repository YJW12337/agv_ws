#!/bin/bash
# can0 开机上电 + TX 通路自检 + TX 死了就自动重探 mttcan 驱动。
#
# ── 为什么需要这个 ────────────────────────────────────────────────
# 实测（2026-10-17）本机 mttcan 会出现「接口起来了、但 TX 通路是死的」状态：
#   · RX 完全正常：底盘一直发，705 帧/秒，rx_errors=0 / rx_crc_errors=0
#   · TX 一帧都出不去：tx_packets 不涨；37 分钟只有 718 帧
#   · berr-counter tx=168 = 21×8 —— CAN 里 TEC 每次 +8 只有一种来源：
#     我们发出去的帧没有任何节点 ACK。（RX 正常证明位定时是对的）
#   · 驱动报 can_put_echo_skb: BUG! echo_skb N is occupied!  一次开机 284 条
#   · 然后 error warning → error passive → bus off 死循环（已 69 次）
#   · 因为帧永远「发送中」不完成，驱动 echo_skb 槽位全被占死 → 新帧进不去
#     → 内核 qdisc 堵满（backlog 11p，而 qlen 只有 10，dropped 17.7 万）
#   · 连完全独立的 cansend 进程都 write: No buffer space available
#
# 最坑的一点：ip link 显示 UP / LOWER_UP / carrier 1，一切「看起来正常」，
# 但 TX 是死的。所以只检查接口 up 毫无意义 —— 必须真发一帧看 tx_packets 涨不涨。
#
# 解法：unbind/bind mttcan，驱动重新 probe（重跑 prod-settings / MRAM /
# 控制器初始化），TX 通路重建。这就是以前每次开机都要手动复位一次驱动的原因。
#
# ── 安装 ─────────────────────────────────────────────────────────
#   sudo install -m 755 diagnostics/can_bringup_verify.sh /usr/local/bin/
#   sudo install -m 644 diagnostics/can-bringup.service /etc/systemd/system/
#   sudo systemctl daemon-reload
#   sudo systemctl enable --now can-bringup.service
#
#   # 然后把 crontab 里那条 @reboot 的 ip link 删掉！它没带 restart-ms，
#   # 而且会和本服务抢 can0：
#   crontab -e
#
#   # 手动跑一次看结果：
#   sudo /usr/local/bin/can_bringup_verify.sh

set -u

DEV="c310000.mttcan"
DRV="/sys/bus/platform/drivers/mttcan"
IFACE="can0"
BITRATE="500000"
RESTART_MS="100"

# 探针帧 ID。底盘用 0x0002/0x0003 发、我们用 0x0004/0x0005 发，
# 0x123 完全空闲。⚠️ 别改成 0x0004/0x0005 —— 那是给电机的占空比指令，
# 开机发出去车会动。
PROBE_ID="${PROBE_ID:-123}"

MAX_ATTEMPTS="${MAX_ATTEMPTS:-4}"   # 最多重探几次
BUS_WAIT="${BUS_WAIT:-8}"           # 等总线出现流量最多几秒

log() { echo "[can-bringup] $*"; }

if [ "$(id -u)" -ne 0 ]; then
    log "需要 root 权限运行"
    exit 1
fi

stat_of() { cat "/sys/class/net/$IFACE/statistics/$1" 2>/dev/null || echo 0; }

bring_up() {
    ip link set "$IFACE" down 2>/dev/null
    # restart-ms 必须带：没有它 bus-off 之后不会自动恢复，一次 bus-off 就永久废掉。
    ip link set "$IFACE" type can bitrate "$BITRATE" restart-ms "$RESTART_MS" || return 1
    ip link set "$IFACE" up || return 1
    return 0
}

reprobe() {
    log "unbind $DEV"
    echo "$DEV" > "$DRV/unbind" || { log "unbind 失败"; return 1; }
    sleep 1
    log "bind $DEV"
    echo "$DEV" > "$DRV/bind" || { log "bind 失败"; return 1; }
    sleep 1
    [ -d "/sys/class/net/$IFACE" ] || { log "$IFACE 没回来"; return 1; }
    return 0
}

# 总线 1 秒内有帧 = 至少还有一个节点活着（底盘上电）
wait_for_bus() {
    local a b i=0
    a=$(stat_of rx_packets)
    while [ "$i" -lt "$BUS_WAIT" ]; do
        sleep 1
        i=$((i + 1))
        b=$(stat_of rx_packets)
        if [ "$((b - a))" -gt 0 ]; then
            log "总线活跃：${BUS_WAIT} 秒内收到 $((b - a)) 帧"
            return 0
        fi
    done
    return 1
}

# 发 3 帧探针，看 tx_packets 涨不涨。这是唯一可靠的判据 ——
# send() 的返回值/errno 都不能用（ENOBUFS 只是背压，帧还在流）。
tx_works() {
    local a b
    a=$(stat_of tx_packets)
    for _ in 1 2 3; do
        cansend "$IFACE" "${PROBE_ID}#00" 2>/dev/null
        sleep 0.1
    done
    sleep 0.3
    b=$(stat_of tx_packets)
    [ "$((b - a))" -gt 0 ]
}

main() {
    command -v cansend >/dev/null || { log "找不到 cansend（装 can-utils）"; exit 1; }

    local waited=0
    while [ "$waited" -lt 10 ]; do
        [ -e "$DRV/$DEV" ] && break
        sleep 1
        waited=$((waited + 1))
    done
    [ -e "$DRV/$DEV" ] || { log "找不到 $DRV/$DEV —— mttcan 驱动没加载？"; exit 1; }

    local attempt
    for attempt in $(seq 1 "$MAX_ATTEMPTS"); do
        log "——— 第 $attempt/$MAX_ATTEMPTS 次尝试 ———"
        if ! bring_up; then
            log "ip link 配置 $IFACE 失败"
            exit 1
        fi

        if ! wait_for_bus; then
            log "总线上 ${BUS_WAIT} 秒内一帧都没有 —— 底盘大概没上电。"
            log "TX 需要别的节点 ACK 才能发出，这时无法判断驱动好坏，跳过重探。"
            log "接口已 up 且带 restart-ms $RESTART_MS，底盘上电后会自己恢复。"
            exit 0
        fi

        if tx_works; then
            if [ "$attempt" -eq 1 ]; then
                log "✅ TX 自检通过（首次 probe 就是好的），无需重探。"
            else
                log "✅ TX 自检通过 —— 重探 $((attempt - 1)) 次后恢复。"
                log "   说明本次开机的首次 probe 确实建出了坏掉的 TX 通路。"
            fi
            ip -details link show "$IFACE" | sed -n '1,3p'
            exit 0
        fi

        log "❌ TX 自检失败：总线有流量（RX 正常）但 tx_packets 一帧没涨 —— TX 通路卡死"
        if [ "$attempt" -lt "$MAX_ATTEMPTS" ]; then
            reprobe || log "重探失败，继续重试"
        fi
    done

    log "重探 $MAX_ATTEMPTS 次后 TX 仍然不通。按顺序检查："
    log "  1) 底盘是否上电（TX 必须有别的节点 ACK 才发得出去）"
    log "  2) CAN_H / CAN_L 接线、120Ω 终端电阻"
    log "  3) journalctl -b -k | grep -i mttcan  看 echo_skb / bus off"
    log "  4) ip -details -statistics link show $IFACE  看 TEC 和 tx_packets"
    ip -details -statistics link show "$IFACE" 2>/dev/null | sed -n '1,14p'
    exit 1
}

main "$@"
