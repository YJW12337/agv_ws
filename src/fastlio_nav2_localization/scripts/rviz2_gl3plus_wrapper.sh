#!/bin/bash
# 用独立 mount namespace 把 GL3Plus plugins.cfg 覆盖到 RViz2 默认位置，
# 避免直接改 /opt/ros 下的系统文件。
set -e

OUR_PLUGINS_CFG="$(dirname "$0")/../../share/fastlio_nav2_localization/rviz/plugins.cfg"
DUMMY_PLUGINS_CFG="/opt/ros/humble/share/rviz_rendering/ogre_media/plugins.cfg"

if [ ! -f "$OUR_PLUGINS_CFG" ]; then
    echo "ERROR: plugins.cfg not found at $OUR_PLUGINS_CFG" >&2
    exit 1
fi

exec unshare -m --map-root-user bash -c '
    mount --bind "$1" "$2"
    shift 2
    exec /opt/ros/humble/lib/rviz2/rviz2 "$@"
' -- "$OUR_PLUGINS_CFG" "$DUMMY_PLUGINS_CFG" "$@"
