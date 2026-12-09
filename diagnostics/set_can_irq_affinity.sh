#!/bin/bash
# 把喧闹的 PCI-MSI 中断从 CPU0 上赶走，给 mttcan 留出干净的 CPU0。
#
# 背景（实机数据，2026-10-16）：
#   /proc/interrupts 里 can0 / rtl88x2ce / eno1 / nvme 全部压在 CPU0，CPU1-5 为 0，
#   因为 irqbalance 没在跑、GIC 默认就近选 CPU0。WiFi 关联时 rtl88x2ce 在 CPU0 上
#   长时间占中断 → mttcan 的 TX 完成中断被延迟错过 → 驱动 echo_skb 记账错位
#   → bus-off 自恢复死循环 → TX 永久卡死（RX 仍正常），只能 unbind/bind 救。
#
# /proc/irq/*/smp_affinity_list 重启即失效，所以本脚本由 systemd 服务开机跑一次。
#
# 安装：
#   sudo install -m 755 diagnostics/set_can_irq_affinity.sh /usr/local/bin/
#   sudo tee /etc/systemd/system/can-irq-affinity.service >/dev/null <<'EOF'
#   [Unit]
#   Description=Pin mttcan IRQ to CPU0 and move WiFi/NVMe/NIC IRQs off CPU0
#   After=network.target
#   Wants=network.target
#
#   [Service]
#   Type=oneshot
#   ExecStart=/usr/local/bin/set_can_irq_affinity.sh
#   RemainAfterExit=yes
#
#   [Install]
#   WantedBy=multi-user.target
#   EOF
#   sudo systemctl daemon-reload && sudo systemctl enable --now can-irq-affinity.service
#
# 注意：不要和 irqbalance 同时用，两者会互相抢。

set -u

CAN_CPU="${CAN_CPU:-0}"        # mttcan(can0) 留在 CPU0
OTHERS="${OTHERS:-1-5}"        # WiFi / NVMe / 网口 全部赶出 CPU0

log() { echo "[can-irq-affinity] $*"; }

# 按 /proc/interrupts 里的设备名找 IRQ 号。
# PCI-MSI 的编号每次开机都可能变，绝不能写死数字。
find_irq() {
    grep -iE "$1" /proc/interrupts 2>/dev/null | awk -F: '{print $1}' | tr -d ' '
}

set_affinity() {
    local irq="$1" mask="$2" name="$3"
    [ -e "/proc/irq/$irq/smp_affinity_list" ] || return 0
    if echo "$mask" > "/proc/irq/$irq/smp_affinity_list" 2>/dev/null; then
        log "IRQ $irq -> CPU $mask   ($name)"
    else
        log "IRQ $irq 设置失败（可能不可设亲和）  ($name)"
    fi
}

main() {
    # 等接口/设备都枚举完再动手，最多等 15 秒
    local waited=0
    while [ "$waited" -lt 15 ]; do
        [ -d /sys/class/net/can0 ] && break
        sleep 1
        waited=$((waited + 1))
    done

    # CAN：独占 CAN_CPU
    local found_can=0
    for irq in $(find_irq 'can0|mttcan'); do
        set_affinity "$irq" "$CAN_CPU" "can0"
        found_can=1
    done
    [ "$found_can" -eq 1 ] || log "没找到 can0 的中断，检查 mttcan 驱动是否加载"

    # 其余高频中断：全部推离 CPU0
    for pat in 'rtl88|wlP1p1s0|wlan' 'nvme' 'eno1|eth'; do
        for irq in $(find_irq "$pat"); do
            set_affinity "$irq" "$OTHERS" "$pat"
        done
    done

    log "完成。当前分布："
    grep -iE 'can0|rtl88|nvme|eno1' /proc/interrupts | cut -c1-100
}

main "$@"
