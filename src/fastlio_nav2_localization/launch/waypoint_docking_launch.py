# ============================================================================
# waypoint_docking_launch.py — 多点临时停靠点 启动文件
#
# 启动 waypoint_docking 编排器 + path_follower 底层执行器 (都在本包内).
#
# 使用流程:
#   1. 遥控机器人到停靠点, 依次调:
#        ros2 service call /waypoint_docking/add_current std_srvs/srv/Trigger
#   2. (可选) 保存 / 查看:
#        ros2 service call /waypoint_docking/save std_srvs/srv/Trigger
#        ros2 service call /waypoint_docking/list std_srvs/srv/Trigger
#   3. 开始执行:
#        ros2 service call /waypoint_docking/start std_srvs/srv/Trigger
#   4. 跳过当前停靠 (提前离开):
#        ros2 service call /waypoint_docking/skip std_srvs/srv/Trigger
#
# 也可直接用 YAML 文件启动 (points_file 指定预编辑好的停靠点):
#   ros2 launch fastlio_nav2_localization waypoint_docking_launch.py \
#     points_file:=mapping_sessions/<session>/dock_points_<ts>.yaml
#
# 一条完整路线 + 沿途停靠点 (停靠点沿真实路线走, 复现弯道/绕障):
#   1. 用 path_recorder 录一条完整路线 (遥控走完整圈) → recorded_path_*.yaml
#   2. 用 add_current 在沿途每个停靠位置记下停靠点 → ~/save 保存
#   3. 回放时指定路线 + 停靠点:
#      ros2 launch fastlio_nav2_localization waypoint_docking_launch.py \
#        route_file:=mapping_sessions/<session>/recorded_path_<ts>.yaml \
#        points_file:=mapping_sessions/<session>/dock_points_<ts>.yaml
# ============================================================================

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("fastlio_nav2_localization")

    points_file = LaunchConfiguration("points_file")
    robot_frame = LaunchConfiguration("robot_frame")
    pointcloud_topic = LaunchConfiguration("pointcloud_topic")
    dds_localhost_only = LaunchConfiguration("dds_localhost_only")
    route_file = LaunchConfiguration("route_file")
    continue_to_route_end = LaunchConfiguration("continue_to_route_end")
    default_stay_sec = LaunchConfiguration("default_stay_sec")
    correction_wait_timeout_sec = LaunchConfiguration("correction_wait_timeout_sec")
    arrive_tolerance = LaunchConfiguration("arrive_tolerance")
    arrive_loose_tolerance = LaunchConfiguration("arrive_loose_tolerance")
    arrive_settle_sec = LaunchConfiguration("arrive_settle_sec")
    controller_type = LaunchConfiguration("controller_type")
    turn_mode = LaunchConfiguration("turn_mode")
    waypoint_tolerance = LaunchConfiguration("waypoint_tolerance")
    in_place_skip_deg = LaunchConfiguration("in_place_skip_deg")
    straight_steer_enabled = LaunchConfiguration("straight_steer_enabled")
    straight_steer_vx = LaunchConfiguration("straight_steer_vx")
    straight_steer_max_wz = LaunchConfiguration("straight_steer_max_wz")
    avoid_comp_max_residual_m = LaunchConfiguration("avoid_comp_max_residual_m")
    max_speed = LaunchConfiguration("max_speed")
    max_angular_speed = LaunchConfiguration("max_angular_speed")
    lookahead_base = LaunchConfiguration("lookahead_base")
    lookahead_min = LaunchConfiguration("lookahead_min")
    lookahead_max = LaunchConfiguration("lookahead_max")
    cross_track_gain = LaunchConfiguration("cross_track_gain")
    steering_gain = LaunchConfiguration("steering_gain")
    interp_step = LaunchConfiguration("interp_step")
    regulated_min_radius = LaunchConfiguration("regulated_min_radius")
    regulated_min_speed = LaunchConfiguration("regulated_min_speed")
    corner_rotate_enabled = LaunchConfiguration("corner_rotate_enabled")
    corner_rotate_deg = LaunchConfiguration("corner_rotate_deg")
    corner_rotate_lookahead = LaunchConfiguration("corner_rotate_lookahead")
    corner_rotate_align_tol = LaunchConfiguration("corner_rotate_align_tol")
    corner_exit_baseline = LaunchConfiguration("corner_exit_baseline")
    corner_relock_cooldown = LaunchConfiguration("corner_relock_cooldown")
    path_merge_inplace_enabled = LaunchConfiguration("path_merge_inplace_enabled")
    min_wp_span = LaunchConfiguration("min_wp_span")
    goal_tolerance_linear = LaunchConfiguration("goal_tolerance_linear")
    log_enabled = LaunchConfiguration("log_enabled")
    obstacle_stop_dist = LaunchConfiguration("obstacle_stop_dist")
    obstacle_min_range = LaunchConfiguration("obstacle_min_range")
    obstacle_half_width = LaunchConfiguration("obstacle_half_width")
    obstacle_height_min = LaunchConfiguration("obstacle_height_min")
    obstacle_height_max = LaunchConfiguration("obstacle_height_max")
    obstacle_min_points = LaunchConfiguration("obstacle_min_points")
    obstacle_clear_time = LaunchConfiguration("obstacle_clear_time")
    # 黄线排斥介入开关
    enable_yellow_line_avoid = LaunchConfiguration("enable_yellow_line_avoid")
    yellow_line_color_topic = LaunchConfiguration("yellow_line_color_topic")
    yellow_line_k_offset = LaunchConfiguration("yellow_line_k_offset")
    yellow_line_max_bias = LaunchConfiguration("yellow_line_max_bias_angular")
    yellow_line_deadband = LaunchConfiguration("yellow_line_offset_deadband")
    yellow_line_invert_steer = LaunchConfiguration("yellow_line_invert_steer")
    yellow_line_process_rate = LaunchConfiguration("yellow_line_process_rate_hz")
    yellow_line_publish_debug = LaunchConfiguration("yellow_line_publish_debug")
    yellow_line_log_enabled = LaunchConfiguration("yellow_line_log_enabled")
    yellow_line_straight_only = LaunchConfiguration("yellow_line_straight_only")
    yellow_line_active_segments = LaunchConfiguration("yellow_line_active_segments")
    yellow_line_min_straight_len = LaunchConfiguration("yellow_line_min_straight_len_m")
    yellow_line_max_lateral_error = LaunchConfiguration("yellow_line_max_lateral_error_m")
    yellow_offset_measured_enable = LaunchConfiguration("yellow_offset_measured_enable")
    yellow_offset_measured_hold_sec = LaunchConfiguration("yellow_offset_measured_hold_sec")
    yellow_offset_measured_max_m = LaunchConfiguration("yellow_offset_measured_max_m")
    avoid_comp_lateral_enable = LaunchConfiguration("avoid_comp_lateral_enable")
    yellow_line_segment_margin = LaunchConfiguration("yellow_line_segment_margin_m")
    yellow_line_steer_mode = LaunchConfiguration("yellow_line_steer_mode")
    yellow_line_lane_k = LaunchConfiguration("yellow_line_lane_k")
    yellow_line_near_row_frac = LaunchConfiguration("yellow_line_near_row_frac")
    yellow_line_lat_full_m = LaunchConfiguration("yellow_line_lat_full_m")
    yellow_line_lat_max_m = LaunchConfiguration("yellow_line_lat_max_m")
    yellow_line_max_turn_deg_per_episode = LaunchConfiguration("yellow_line_max_turn_deg_per_episode")
    yellow_line_angle_hold_ratio = LaunchConfiguration("yellow_line_angle_hold_ratio")
    yellow_line_angle_hold_overrides = LaunchConfiguration("yellow_line_angle_hold_ratio_overrides")
    yellow_line_segment_topic = LaunchConfiguration("yellow_line_segment_topic")

    # path_follower 的参数只写一份；开关关闭时它直接发 /cmd_vel（老链路），
    # 开启时把它重映射到 /cmd_vel_raw，由黄线排斥节点处理后仍发回 /cmd_vel，
    # 所以底盘侧（turn_on_robot cmd_vel_topic）完全不用改。
    follower_parameters = [{
        "lookahead_base": lookahead_base,
        "lookahead_min": lookahead_min,
        "lookahead_max": lookahead_max,
        "max_speed": max_speed,
        "max_angular_speed": max_angular_speed,
        "controller_type": controller_type,
        "turn_mode": turn_mode,
        "waypoint_tolerance": waypoint_tolerance,
        "straight_steer_enabled": straight_steer_enabled,
        "in_place_skip_deg": in_place_skip_deg,
        "straight_steer_vx": straight_steer_vx,
        "straight_steer_max_wz": straight_steer_max_wz,
        "avoid_comp_max_residual_m": avoid_comp_max_residual_m,
        "avoid_measured_offset_enable": yellow_offset_measured_enable,
        "avoid_measured_offset_hold_sec": yellow_offset_measured_hold_sec,
        "avoid_measured_offset_max_m": yellow_offset_measured_max_m,
        "avoid_comp_lateral_enable": avoid_comp_lateral_enable,
        "cross_track_gain": cross_track_gain,
        "steering_gain": steering_gain,
        "interp_step": interp_step,
        "regulated_min_radius": regulated_min_radius,
        "regulated_min_speed": regulated_min_speed,
        "corner_rotate_enabled": corner_rotate_enabled,
        "corner_rotate_deg": corner_rotate_deg,
        "corner_rotate_lookahead": corner_rotate_lookahead,
        "corner_rotate_align_tol": corner_rotate_align_tol,
        "corner_exit_baseline": corner_exit_baseline,
        "corner_relock_cooldown": corner_relock_cooldown,
        "path_merge_inplace_enabled": path_merge_inplace_enabled,
        "min_wp_span": min_wp_span,
        "goal_tolerance_linear": goal_tolerance_linear,
        "global_frame": "map",
        "robot_frame": robot_frame,
        "obstacle_enabled": True,
        "pointcloud_topic": pointcloud_topic,
        "obstacle_stop_dist": obstacle_stop_dist,
        "obstacle_min_range": obstacle_min_range,
        "obstacle_half_width": obstacle_half_width,
        "obstacle_height_min": obstacle_height_min,
        "obstacle_height_max": obstacle_height_max,
        "obstacle_min_points": obstacle_min_points,
        "obstacle_clear_time": obstacle_clear_time,
        "auto_start": True,
        "log_enabled": log_enabled,
    }]

    def follower_node(condition, remappings):
        return Node(
            package="fastlio_nav2_localization",
            executable="path_follower_node",
            name="path_follower",
            output="screen",
            parameters=follower_parameters,
            remappings=remappings,
            condition=condition,
        )

    return LaunchDescription([
        # DDS 只走回环：必须和 nav2_bevplace_fastlio_odom_launch.py 一致，否则本 launch
        # 的节点和定位/底盘互不可见（follower 查不到 map->base_link、收不到点云）。
        DeclareLaunchArgument(
            "dds_localhost_only",
            default_value="true",
            description="DDS 只走回环（ROS_LOCALHOST_ONLY=1 + CYCLONEDDS_URI）。"
            "必须和定位 launch 用同一个值；需要笔记本远程看话题时两边都设 false。",
        ),
        SetEnvironmentVariable(
            "ROS_LOCALHOST_ONLY", "1", condition=IfCondition(dds_localhost_only)
        ),
        SetEnvironmentVariable(
            "CYCLONEDDS_URI",
            "file://"
            + os.path.join(pkg_share, "config", "cyclonedds_localhost.xml"),
            condition=IfCondition(dds_localhost_only),
        ),
        DeclareLaunchArgument(
            "robot_frame", default_value="base_link",
            description="TF 子帧。URDF 里 base_footprint 与 base_link 的 origin 都是 0 0 0，"
            "但 FAST-LIO 当 odom 时只发布 odom->base_link，base_footprint 会从 tf 树里消失。"),
        DeclareLaunchArgument(
            "pointcloud_topic", default_value="/cloud_registered_imu",
            description="遇障停用的点云（ROS 轴、imu_link 系）。轮速/原始雷达模式可改成 "
            "/cloud_registered_imu_raw；指向没人发布的 topic 时避障会静默失效。"),
        DeclareLaunchArgument(
            "points_file", default_value="",
            description="预编辑停靠点 YAML 的完整路径 (空 = 不自动加载, 用 add_current 录点)."),
        DeclareLaunchArgument(
            "route_file", default_value="",
            description="完整路线 (path_recorder 的 recorded_path YAML). 指定后停靠点沿路线走, 空=2点直线."),
        DeclareLaunchArgument(
            "continue_to_route_end", default_value="true",
            description="最后一个停靠点停靠结束后, 继续沿录制路线走到路线终点再结束 (默认 true). "
                        "关掉 = 老行为: 末点停完直接 FINISHED, 路线剩余部分不走."),
        DeclareLaunchArgument(
            "default_stay_sec", default_value="10.0",
            description="默认停靠时长 (s). 2026-12-02 由 30 缩到 10，把时间让给停靠纠偏投票."),
        DeclareLaunchArgument(
            "correction_wait_timeout_sec", default_value="70.0",
            description="停靠后等待 verifier 纠偏的最长时间 (s)。需大于 verifier 的 "
                        "docking_correction_timeout_sec(65s)，保证纠偏先收工、车再起步。"),
        DeclareLaunchArgument(
            "arrive_tolerance", default_value="2.0",
            description="停靠点到达判定距离 (m). 2026-12-04 用户要求 2.0m 内 + 朝向 ±10° 即到站，"
                        "不再强制先停稳 2s（停稳由 BEVPlace 的 stationary 门控把关）。"
                        "1.0→1.5→2.0：follower 按进度判到达会停在 1.04m，2.0m 留足余量。"
                        " 必须 > goal_tolerance_linear, 否则 follower 停在判定圈外、编排器永远不进入停靠."),
        DeclareLaunchArgument(
            "arrive_loose_tolerance", default_value="0.0",
            description="宽松到达判定距离 (m)：follower 停在圈外、但已停稳 arrive_settle_sec 秒时也算到达。"
                        "2026-12-04 默认 0=关闭；2.0m/10° 已由 arrive_tolerance 覆盖."),
        DeclareLaunchArgument(
            "arrive_settle_sec", default_value="2.0",
            description="宽松到达要求的原地停稳时长 (s)：窗口内位置变化 <0.05m、朝向 <3°. "
                        "默认宽松到达关闭，所以只在 arrive_loose_tolerance>0 时生效."),
        DeclareLaunchArgument(
            "controller_type", default_value="rpp",
            description="path_follower 控制器: rpp / stanley / pure_pursuit (turn_mode=arc 时生效)."),
        DeclareLaunchArgument(
            "turn_mode", default_value="in_place",
            description="转向方式: in_place=只支持原地转向(直行→停稳→原地转→直行); "
                        "arc=老行为(边走边转 + 大拐角停转)."),
        DeclareLaunchArgument(
            "in_place_skip_deg", default_value="30.0",
            description="换 waypoint 时，下一段与车头夹角小于此值就不停车、继续直行 (度)。"
                        "太小(3°)会在直道每个 waypoint 触发原地转，造成 ±13° 左右甩。"),
        DeclareLaunchArgument(
            "waypoint_tolerance", default_value="0.25",
            description="原地转向模式的中间 waypoint 到达半径 (m)。ip_arrived 还有一条"
                        "「已越过端点且横向 < 3×此值（0.75m）也算到达」的判据，"
                        "所以定位有 0.4~0.7m 横向偏差时也不会卡住等点。"
                        "调大会切弯更多，本路线拐角外 0.3~0.4m 就有障碍，建议不超过 0.25。"),
        DeclareLaunchArgument(
            "straight_steer_enabled", default_value="true",
            description="直线段边走边转纠偏: true=直行段内的角度差按限速边走边转修回来; "
                        "false=老行为(直行 ω 恒为 0, 横向偏出 in_place_max_cte 就停车重瞄). "
                        "两者都只在路径点自身的转角上原地转向."),
        DeclareLaunchArgument(
            "straight_steer_vx", default_value="0.12",
            description="纠偏时的限速 (m/s). 底盘带速转向滞后 ~0.6s, 速度越低越不像画弧."),
        DeclareLaunchArgument(
            "straight_steer_max_wz", default_value="0.25",
            description="纠偏角速度上限 (rad/s). 只是抹平角度差, 不该超过 max_angular_speed."),
        DeclareLaunchArgument(
            "yellow_offset_measured_enable", default_value="false",
            description="path_follower 内部的动态 Δcte 偏移。定位层已做横向冻结并扣 lat_offset 时"
                        "默认关闭，避免重复扣除；仅在不用定位层冻结时开启。",
        ),
        DeclareLaunchArgument(
            "yellow_offset_measured_hold_sec", default_value="15.0",
            description="最后一次避让 active 后继续测量 Δcte 的时长 (s)，覆盖保持航向继续漂的部分。",
        ),
        DeclareLaunchArgument(
            "yellow_offset_measured_max_m", default_value="4.0",
            description="动态 offset 限幅 (m)。",
        ),
        DeclareLaunchArgument(
            "avoid_comp_lateral_enable", default_value="false",
            description="path_follower 是否再做横向补偿。定位层已冻结横向并扣 lat_offset 时设 false，"
                        "只保留航向补偿 comp_h，避免横向被扣两次。",
        ),
        DeclareLaunchArgument(
            "avoid_comp_max_residual_m", default_value="0.10",
            description="黄线补偿残差限幅 (m)：comp_c 只能抵消 cte±slack 以内的偏移。"
                        "防直道累积的 lat_acc(推停后不清零)在重瞄后变成假偏差 → "
                        "停靠点前每3s停车重瞄的蛇形。0=关闭(全额使用补偿)."),
        DeclareLaunchArgument(
            "max_speed", default_value="0.25",
            description="path_follower 最大线速度 (m/s)."),
        DeclareLaunchArgument(
            "max_angular_speed", default_value="0.4",
            description="path_follower 最大角速度 (rad/s). 拐角停转的原地转速度上限."),
        DeclareLaunchArgument(
            "lookahead_base", default_value="1.0",
            description="纯跟踪前视基础距离 (m)."),
        DeclareLaunchArgument(
            "lookahead_min", default_value="0.8",
            description="纯跟踪前视距离下限 (m), 弯道处 Ld 的地板 (越大摆头越小)."),
        DeclareLaunchArgument(
            "lookahead_max", default_value="1.5",
            description="纯跟踪前视距离上限 (m), 直线段看得更远、越过拐角."),
        DeclareLaunchArgument(
            "cross_track_gain", default_value="1.0",
            description="Stanley 横向误差修正增益."),
        DeclareLaunchArgument(
            "steering_gain", default_value="2.0",
            description="Stanley 转向总增益."),
        DeclareLaunchArgument(
            "interp_step", default_value="0.05",
            description="路径插值密度 (m)."),
        DeclareLaunchArgument(
            "regulated_min_radius", default_value="0.5",
            description="RPP 曲率限速转弯半径 (m)."),
        DeclareLaunchArgument(
            "regulated_min_speed", default_value="0.08",
            description="RPP 急弯最低速度 (m/s)."),
        DeclareLaunchArgument(
            "corner_rotate_enabled", default_value="true",
            description="拐角停转: 前方转角 > corner_rotate_deg 时停下原地转向再继续."),
        DeclareLaunchArgument(
            "corner_rotate_deg", default_value="30.0",
            description="拐角停转触发角 (度). 原地转(turn_mode=in_place)模式下不生效, "
                        "改用 in_place_skip_deg."),
        DeclareLaunchArgument(
            "corner_rotate_lookahead", default_value="0.4",
            description="离拐角多近开始停转 (m)."),
        DeclareLaunchArgument(
            "corner_rotate_align_tol", default_value="5.0",
            description="原地转向完成判定 (度)."),
        DeclareLaunchArgument(
            "corner_exit_baseline", default_value="1.0",
            description="拐角出口朝向的测量基线 (m): 从拐角点沿路径再往前这么多米取方向. "
                        "太短会被录制时的原地拖动/小折角带偏, 把车头扳到错误朝向和纯跟踪对打."),
        DeclareLaunchArgument(
            "corner_relock_cooldown", default_value="3.0",
            description="同一个拐角转完后的冷却 (s), 冷却内不再原地锁转 (防「锁→反着转→再锁」极限环)."),
        DeclareLaunchArgument(
            "path_merge_inplace_enabled", default_value="true",
            description="原地转向合并开关 (默认 true). 把原地打转留下的密集点折成一个角点; "
                        "不做几何平滑, 其它点一个都不动."),
        DeclareLaunchArgument(
            "min_wp_span", default_value="0.50",
            description="选下一个目标 waypoint 的最小前视距离 (m). 密集段点距只有 5cm, "
                        "拿太近的点算方位角会原地乱转."),
        DeclareLaunchArgument(
            "goal_tolerance_linear", default_value="0.2",
            description="path_follower 终点判定距离 (m). 必须 < arrive_tolerance, "
                        "follower 停在离停靠点这么远的地方, 需落在 0.4 到达圈内."),
        DeclareLaunchArgument(
            "log_enabled", default_value="true",
            description="是否输出导航日志到 地图文件夹/导航log."),
        DeclareLaunchArgument(
            "obstacle_stop_dist", default_value="0.80",
            description="前向最远检测距离 (m, 距雷达). 输入是 ROS 轴云, x 为前向; "
                        "旧版这里误当 z 用, 实际窗压在车顶前沿上, 会假报障碍."),
        DeclareLaunchArgument(
            "obstacle_min_range", default_value="0.30",
            description="前向最近检测距离 (m, 距雷达). 屏蔽车头/雷达护罩附近的自身回波."),
        DeclareLaunchArgument(
            "obstacle_half_width", default_value="0.30",
            description="障碍检测横向半宽 ±y (m)."),
        DeclareLaunchArgument(
            "obstacle_height_min", default_value="0.08",
            description="障碍检测离地高度下界 (m)."),
        DeclareLaunchArgument(
            "obstacle_height_max", default_value="0.45",
            description="障碍检测离地高度上界 (m)."),
        DeclareLaunchArgument(
            "obstacle_min_points", default_value="15",
            description="触发避障停下的最少障碍点数 (5 点太容易踩到雨滴/自反射噪声)."),
        DeclareLaunchArgument(
            "obstacle_clear_time", default_value="1.0",
            description="障碍清除后恢复跟踪的延时 (s)."),

        # ---- 黄线排斥介入（默认关，按需开启）----
        DeclareLaunchArgument(
            "enable_yellow_line_avoid",
            default_value="false",
            description="黄线排斥介入开关。true = 启动黄线识别 + 排斥节点，把 path_follower 的 "
                        "cmd_vel 改走 /cmd_vel_raw -> 黄线排斥 -> /cmd_vel，底盘无需改动；"
                        "false = 老链路（path_follower 直接发 /cmd_vel）。"
                        "注意：开启时需要相机驱动已在运行，否则识别节点收不到图像，排斥自动失效（安全降级）。",
        ),
        DeclareLaunchArgument(
            "yellow_line_color_topic", default_value="/camera/color/image_raw",
            description="黄线识别订阅的 RGB 话题。",
        ),
        DeclareLaunchArgument(
            "yellow_line_k_offset", default_value="0.60",
            description="排斥角速度增益：wz_bias = k * offset_norm（rad/s per unit offset）。",
        ),
        DeclareLaunchArgument(
            "yellow_line_max_bias_angular", default_value="0.25",
            description="叠加的角速度上限 (rad/s)，防止把车甩过头。",
        ),
        DeclareLaunchArgument(
            "yellow_line_offset_deadband", default_value="0.05",
            description="黄线居中死区（归一化偏移），线在正前方时不介入。",
        ),
        DeclareLaunchArgument(
            "yellow_line_invert_steer", default_value="false",
            description="相机镜像/倒装时置 true，反转排斥转向方向。",
        ),
        DeclareLaunchArgument(
            "yellow_line_process_rate_hz", default_value="15.0",
            description="黄线识别处理频率 (Hz)，0 = 每帧都算。15Hz 足够且省 Jetson CPU。",
        ),
        DeclareLaunchArgument(
            "yellow_line_publish_debug", default_value="false",
            description="是否发布 /yellow_line_detector/debug_image（调参时开，日常关掉省带宽）。",
        ),
        DeclareLaunchArgument(
            "yellow_line_log_enabled", default_value="true",
            description="黄线排斥 CSV 日志开关。写入 地图文件夹/导航log/yellow_line_avoid_<时间>.csv，"
                        "列含 active/gate/line_detected/offset/bias/输入输出角速度，用于事后确认是否真的介入。",
        ),
        DeclareLaunchArgument(
            "yellow_line_straight_only", default_value="true",
            description="只在录制的长直线段上启用黄线排斥。门控节点读 route_file 自动识别长直线段"
                        "（默认 >50m，正好的 6 条清扫行 + 1 条回程），转弯/换道段自动关闭。"
                        "false = 只要 path_follower 在跟踪就启用（老行为）。",
        ),
        DeclareLaunchArgument(
            "yellow_line_active_segments", default_value="1,2,3,4",
            description="允许触发黄线排斥的直线段编号（从 1 开始，按行进顺序）。"
                        "当前 5 段路线默认 1-4：第 5 段是回程最后一条直线，不触发。"
                        "老的 7 段路线需要前 6 段时传 1,2,3,4,5,6。",
        ),
        DeclareLaunchArgument(
            "yellow_line_segment_margin_m", default_value="1.0",
            description="直段首尾各留多少米不放行黄线排斥（进弯、原地转、换段都用这个区间）。",
        ),
        DeclareLaunchArgument(
            "yellow_line_steer_mode", default_value="lane",
            description="lane = 用左右两条线的中点当车道中心、把中心拉回图像中心（两侧都有平行线时用这个，"
                        "不会在两条线之间来回推）；line = 老行为，只挑一条线往反方向推。",
        ),
        DeclareLaunchArgument(
            "yellow_line_lane_k", default_value="0.60",
            description="lane 模式的增益 (rad/s per unit 归一化车道误差)；与 max_bias_angular 一起决定最大转向量。",
        ),
        DeclareLaunchArgument(
            "yellow_line_near_row_frac", default_value="0.85",
            description="选线近场门：可见段最低行 ≥ 该比例·(H−1) 的黄线才参与推，再在其中选最近的. "
                        "0.85H 对应地面横向 ±0.70m，覆盖 lat_max 0.55；远处的碎片(靠消失点)因此被排除. "
                        "<=0 = 退回旧的「底行 offset 最小」选线.",
        ),
        DeclareLaunchArgument(
            "yellow_line_lat_full_m", default_value="0.35",
            description="黄线触发带全幅段 (m)：|横向距离| 以内给全幅推力，超出到 lat_max 只给 edge_gain(半幅).",
        ),
        DeclareLaunchArgument(
            "yellow_line_lat_max_m", default_value="0.55",
            description="黄线触发带外沿 (m)：线比这更远就不推（也是避让的自然停车条件：让开到 >0.55m 就停）.",
        ),
        DeclareLaunchArgument(
            "yellow_line_max_turn_deg_per_episode", default_value="0.0",
            description="单次介入的转角预算 (度)，0=关闭. 2026-11-28 关闭：10 度预算会让贴近的线"
                        "一次就锁死整段（15:38 轮末段锁了 58s）—— 现在以「线离开 lat_max」为自然停车条件。",
        ),
        DeclareLaunchArgument(
            "yellow_line_angle_hold_ratio", default_value="1.0",
            description="避让结束后航向补偿 angle_acc 的默认保留比例：0=完全回正，1.0=完全不恢复。"
                        "2026-12-03 用户要求所有直道都一样，默认 1.0（全都不恢复）。",
        ),
        DeclareLaunchArgument(
            "yellow_line_angle_hold_ratio_overrides", default_value="",
            description="可选按直道段号覆盖 angle_hold_ratio，格式 \"2=0.5,4=0.8\"（必须用 '='，"
                        "不能用 ':'，YAML 会把 '3:1.0' 解析成六十进制 181.0）。"
                        "默认空 = 所有段都用上面的 1.0。",
        ),
        DeclareLaunchArgument(
            "yellow_line_segment_topic", default_value="/yellow_line_segment_gate/segment",
            description="门控节点发布的当前直道段号话题；避让节点在每次避让 episode 开始时锁存段号。",
        ),
        DeclareLaunchArgument(
            "yellow_line_min_straight_len_m", default_value="50.0",
            description="识别长直线段的最短长度 (m)。该路径 6 条清扫行 83~94m、回程 68m，"
                        "换道连接 4~31m；50m 正好分出 7 条。",
        ),
        DeclareLaunchArgument(
            "yellow_line_max_lateral_error_m", default_value="2.5",
            description="门控判定「偏出路线」的横向距离 (m)。超过它门控关闭、黄线避让停用。"
                        "黄线避让本身会把车推开 1.5m 量级，2026-12-01 由 1.5 放宽到 2.5，"
                        "避免「避让→偏出路线→门控关闭→不再避让」的自我锁死。",
        ),

        # ---- waypoint_docking 编排器 ----
        Node(
            package="fastlio_nav2_localization",
            executable="waypoint_docking_node",
            name="waypoint_docking",
            output="screen",
            parameters=[{
                "robot_frame": robot_frame,
                "global_frame": "map",
                "points_file": points_file,
                "route_file": route_file,
                "continue_to_route_end": continue_to_route_end,
                "default_stay_sec": default_stay_sec,
                "correction_wait_timeout_sec": correction_wait_timeout_sec,
                "arrive_tolerance": arrive_tolerance,
                "arrive_loose_tolerance": arrive_loose_tolerance,
                "arrive_settle_sec": arrive_settle_sec,
                "dock_rate": 10.0,
                "output_dir": os.path.expanduser("~/cleaner/mapping_sessions"),
            }],
        ),

        # ---- path_follower 底层执行器 ----
        # 黄线介关闭：老链路，path_follower 直接发 /cmd_vel。
        follower_node(UnlessCondition(enable_yellow_line_avoid), []),
        # 黄线介入开启：path_follower 发 /cmd_vel_raw，经黄线节点处理后仍发 /cmd_vel。
        follower_node(
            IfCondition(enable_yellow_line_avoid),
            [("cmd_vel", "/cmd_vel_raw")],
        ),

        # ---- 直线段门控：只有前 N 条长直线段放行黄线排斥 ----
        Node(
            package="yellow_line_detector",
            executable="route_segment_gate_node",
            name="yellow_line_segment_gate",
            output="screen",
            respawn=True,
            respawn_delay=2.0,
            condition=IfCondition(enable_yellow_line_avoid),
            parameters=[{
                "route_file": route_file,
                "global_frame": "map",
                "robot_frame": robot_frame,
                "straight_only": yellow_line_straight_only,
                "active_segments": yellow_line_active_segments,
                "segment_margin_m": yellow_line_segment_margin,
                "min_straight_len_m": yellow_line_min_straight_len,
                "max_lateral_error_m": yellow_line_max_lateral_error,
            }],
        ),

        # ---- 黄线识别（开关开启时才启动）----
        Node(
            package="yellow_line_detector",
            executable="yellow_line_detector_node",
            name="yellow_line_detector",
            output="screen",
            respawn=True,
            respawn_delay=2.0,
            condition=IfCondition(enable_yellow_line_avoid),
            parameters=[{
                "color_topic": yellow_line_color_topic,
                "process_rate_hz": yellow_line_process_rate,
                "publish_debug": yellow_line_publish_debug,
            }],
        ),

        # ---- 黄线排斥介入（/cmd_vel_raw -> /cmd_vel）----
        # stale_policy=silent：path_follower 空闲/结束后不再发 /cmd_vel，
        # 键盘遥控照常能直接控制 /cmd_vel，不会被本节点持续零速顶掉。
        Node(
            package="yellow_line_detector",
            executable="yellow_line_avoid_node",
            name="yellow_line_avoid",
            output="screen",
            respawn=True,
            respawn_delay=2.0,
            condition=IfCondition(enable_yellow_line_avoid),
            parameters=[{
                "input_topic": "/cmd_vel_raw",
                "output_topic": "/cmd_vel",
                "line_metrics_topic": "/yellow_line_detector/metrics",
                "line_list_topic": "/yellow_line_detector/lines",
                "steer_mode": yellow_line_steer_mode,
                "lane_k": yellow_line_lane_k,
                "near_line_row_frac": yellow_line_near_row_frac,
                "lat_full_m": yellow_line_lat_full_m,
                "lat_max_m": yellow_line_lat_max_m,
                "max_turn_deg_per_episode": yellow_line_max_turn_deg_per_episode,
                "angle_hold_ratio": yellow_line_angle_hold_ratio,
                "angle_hold_ratio_overrides": yellow_line_angle_hold_overrides,
                "segment_topic": yellow_line_segment_topic,
                "k_offset": yellow_line_k_offset,
                "max_bias_angular": yellow_line_max_bias,
                "offset_deadband": yellow_line_deadband,
                "invert_steer": yellow_line_invert_steer,
                "stale_policy": "silent",
                "enable_topic": "/yellow_line_segment_gate/active",
                "log_enabled": yellow_line_log_enabled,
            }],
        ),
    ])
