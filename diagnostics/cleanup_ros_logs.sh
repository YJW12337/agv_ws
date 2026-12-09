#!/bin/bash
# 清理 ROS 2 日志目录（默认 ~/.ros/log）。
#
# 背景：rclcpp/rclpy 每次节点启动都会在该目录写一份日志，ROS 本身不做轮转。
# 本机反复启停导航栈后这个目录能涨到 2GB 以上（2 万多个小文件），既占磁盘，
# 也让频繁重启后的排查变慢。这里做两段处理：
#   1) 删除 RETENTION_DAYS 天以前的日志；
#   2) 兜底：目录仍大于 MAX_MB 时，按修改时间从旧到新删，直到低于 MAX_MB。
#
# 用法：cleanup_ros_logs.sh            # 正常清理
#       cleanup_ros_logs.sh --dry-run  # 只打印会删什么，不真删
#
# 设计为可放进 cron 每日跑：不依赖 ROS 环境，不碰 ~/.ros 下的其它目录。

set -u

LOG_DIR="${ROS_LOG_DIR:-$HOME/.ros/log}"
RETENTION_DAYS="${ROS_LOG_RETENTION_DAYS:-7}"
MAX_MB="${ROS_LOG_MAX_MB:-800}"
DRY_RUN=0
[ "${1:-}" = "--dry-run" ] && DRY_RUN=1

[ -d "$LOG_DIR" ] || exit 0

size_mb() {
  du -sm "$LOG_DIR" 2>/dev/null | cut -f1
}

before_mb=$(size_mb)
echo "[$(date +%F' '%T)] 清理 $LOG_DIR（当前 ${before_mb}MB，保留 ${RETENTION_DAYS} 天，上限 ${MAX_MB}MB）"

# 1) 按时间清理：只处理该目录下第一层的文件和目录，避免误删更深的 session 数据。
if [ "$DRY_RUN" -eq 1 ]; then
  find "$LOG_DIR" -mindepth 1 -maxdepth 1 -mtime +"$RETENTION_DAYS" -printf 'would delete: %p\n'
else
  find "$LOG_DIR" -mindepth 1 -maxdepth 1 -mtime +"$RETENTION_DAYS" -exec rm -rf {} +
fi

# 2) 大小兜底：最旧的先删。只删文件，不为了凑大小去删刚写入的目录。
while [ "$(size_mb)" -gt "$MAX_MB" ]; do
  oldest=$(find "$LOG_DIR" -mindepth 1 -maxdepth 1 -type f -printf '%T@ %p\n' 2>/dev/null \
           | sort -n | head -1 | cut -d' ' -f2-)
  [ -z "$oldest" ] && break
  if [ "$DRY_RUN" -eq 1 ]; then
    echo "would delete (size): $oldest"
    break
  fi
  rm -f -- "$oldest"
done

echo "[$(date +%F' '%T)] 完成：${before_mb}MB -> $(size_mb)MB"
