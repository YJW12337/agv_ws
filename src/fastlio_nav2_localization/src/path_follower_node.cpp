//=============================================================================
// path_follower_node.cpp — 纯跟踪路径回放器 (自包含, 不依赖 scrubber_ws)
//
// 算法: Pure Pursuit — 在路径上找前视距离 Ld 处的目标点,
//       由几何关系计算圆弧曲率, 转换成差速底盘的 vx + ω.
//
// 功能:
//   - 订阅 /teach_path (nav_msgs::Path) 获取回放路径
//   - 通过 TF (map→base_footprint) 获取机器人位姿
//   - (可选) 订阅点云检测前方障碍
//   - 发布 /cmd_vel (geometry_msgs::Twist)
//
// 服务:
//   ~/start_follow   开始跟踪
//   ~/stop           停止
//   ~/pause          暂停
//   ~/resume         恢复
//
// 参数:
//   lookahead_base / lookahead_kv / max_speed / max_angular_speed ...
//=============================================================================

#include <algorithm>
#include <atomic>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <ctime>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

// ==================================================================
// 工具
// ==================================================================
static inline double normalize_angle(double a) {
  while (a > M_PI)  a -= 2.0 * M_PI;
  while (a < -M_PI) a += 2.0 * M_PI;
  return a;
}
static inline double quat_yaw(double x, double y, double z, double w) {
  return std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
}
static inline double clamp(double v, double lo, double hi) {
  return std::max(lo, std::min(hi, v));
}

// 死区: |v| <= d 记 0, 否则扣掉死区。对着定位噪声做闭环会摆头, 留一点死区。
static inline double deadband(double v, double d) {
  if (std::abs(v) <= d) return 0.0;
  return v > 0.0 ? (v - d) : (v + d);
}

// 本地墙钟时间 "HH:MM:SS.mmm" (日志用, 便于与真人操作/其他系统时间对齐)
static std::string wall_time_str() {
  using namespace std::chrono;
  auto now = system_clock::now();
  auto ms = duration_cast<milliseconds>(now.time_since_epoch()) % 1000;
  auto t = system_clock::to_time_t(now);
  std::tm tm;
  localtime_r(&t, &tm);
  std::ostringstream ss;
  ss << std::put_time(&tm, "%H:%M:%S") << "."
     << std::setw(3) << std::setfill('0') << ms.count();
  return ss.str();
}
// 日志文件名时间戳 "YYYY-MM-DD_HH-MM-SS"
static std::string wall_ts_filename() {
  auto t = std::time(nullptr);
  std::tm tm;
  localtime_r(&t, &tm);
  std::ostringstream ss;
  ss << std::put_time(&tm, "%Y-%m-%d_%H-%M-%S");
  return ss.str();
}

// ==================================================================
// PathFollowerNode
// ==================================================================
class PathFollowerNode : public rclcpp::Node {
public:
  struct Vec2d { double x, y; };
  enum class State { IDLE, FOLLOWING, PAUSED, OBSTACLE, FINISHED };

  PathFollowerNode() : Node("path_follower") {
    // ---- 参数 ----
    la_base_     = declare_parameter("lookahead_base", 0.8);
    la_kv_       = declare_parameter("lookahead_kv", 0.3);
    la_min_      = declare_parameter("lookahead_min", 0.8);   // 前视下限: 弯道处 Ld 的地板 (越大摆头越小)
    la_max_      = declare_parameter("lookahead_max", 1.5);   // 前视上限: 直线段看得更远、越过拐角

    max_vx_      = declare_parameter("max_speed", 0.25);
    max_wz_      = declare_parameter("max_angular_speed", 0.4);
    accel_vx_    = declare_parameter("accel_linear", 0.5);
    accel_wz_    = declare_parameter("accel_angular", 1.0);

    goal_tol_xy_ = declare_parameter("goal_tolerance_linear", 0.4);
    goal_tol_a_  = declare_parameter("goal_tolerance_angular", 10.0 * M_PI / 180.0);  // 终点朝向容差 (rad) ±10°

    // 终点细调 (2026-12-03): 到终点圈后先按原逻辑粗转到 ±goal_tol_a_，再用一半的
    // 原地转向速度做细调，收敛到 ±goal_fine_align_tol_deg_。停靠点现在放在原地转
    // 拐点上，docking 的到达判据是航向差 < ±10°；粗转正好卡在 10° 边界，定位修正
    // 的 yaw 抖动很容易把它顶到 10° 外，导致不触发。留出细调余量后稳定触发。
    goal_fine_align_tol_deg_ = declare_parameter("goal_fine_align_tol_deg", 3.0);
    goal_fine_align_speed_ratio_ = declare_parameter("goal_fine_align_speed_ratio", 0.5);
    if (goal_fine_align_tol_deg_ < 0.1) {
      RCLCPP_WARN(get_logger(), "goal_fine_align_tol_deg=%.2f 太小, 回退 3.0",
                  goal_fine_align_tol_deg_);
      goal_fine_align_tol_deg_ = 3.0;
    }
    if (goal_fine_align_speed_ratio_ <= 0.0 || goal_fine_align_speed_ratio_ > 1.0) {
      RCLCPP_WARN(get_logger(), "goal_fine_align_speed_ratio=%.2f 超出 (0,1], 回退 0.5",
                  goal_fine_align_speed_ratio_);
      goal_fine_align_speed_ratio_ = 0.5;
    }

    // 控制器参数
    //   rpp          = 纯跟踪转向 + 曲率限速 (等效 Nav2 Regulated Pure Pursuit)
    //   stanley      = 朝向误差 + 横向误差纠偏
    //   pure_pursuit = 普通纯跟踪 (无限速)
    controller_type_ = declare_parameter<std::string>("controller_type", "rpp");
    k_cte_       = declare_parameter("cross_track_gain", 1.0);
    k_steer_     = declare_parameter("steering_gain", 2.0);
    interp_step_ = declare_parameter("interp_step", 0.05);
    regulated_min_radius_ = declare_parameter("regulated_min_radius", 0.5);
    regulated_min_speed_  = declare_parameter("regulated_min_speed", 0.08);

    // 拐角停转: 前方路径转角 > corner_rotate_deg 且离拐角足够近时, 停下原地转向到
    // 拐角后的朝向再继续 (代替边走边转的弧线切角)。阈值单位度
    // (默认 40), 否则 30~40° 的弯被路径去抖动抹平、检测不到。
    corner_rotate_enabled_       = declare_parameter("corner_rotate_enabled", true);
    corner_rotate_deg_           = declare_parameter("corner_rotate_deg", 30.0);
    corner_rotate_lookahead_m_   = declare_parameter("corner_rotate_lookahead", 0.4);   // 离拐角多近开始停转 (m)
    corner_rotate_align_tol_deg_ = declare_parameter("corner_rotate_align_tol", 5.0);   // 转向完成判定 (度)
    // 拐角停转滞回: 「转完」判定是 align_tol(5°)，但「重新进入」要 > align_tol + 滞回(8°)。
    // 只用同一个 5° 门限时，转完交回纯跟踪后残余角误差涨到 6° 就又触发原地转，和纯跟踪
    // 来回拉锯（实测 14:38 那轮在同一个拐角反复 2~3 次、浪费 3.5s）。
    corner_rotate_hysteresis_deg_ = declare_parameter("corner_rotate_hysteresis", 8.0);
    // 转完停稳时长: 底盘占空比有 ~0.5s 滞后(10 帧平滑)，转完立刻起步会用残留角速度画出弧线。
    corner_settle_sec_ = declare_parameter("corner_settle_sec", 0.3);
    // 拐角前视夹紧的下限 (m)。原来硬编码 0.15：前视点离车只有 0.15m 时纯跟踪增益是
    // Ld=0.8 时的 5 倍以上，θe 30° 就算出 κ≈6.7、直接顶到最大角速度往反方向掰。
    corner_lookahead_min_ = declare_parameter("corner_lookahead_min", 0.35);
    // 单次原地转的超时兜底 (s)：定位跳变/被卡住时别在原地死转。
    corner_rotate_timeout_sec_ = declare_parameter("corner_rotate_timeout", 15.0);
    // 出弯阶段 (转完停稳 → 恢复巡航之间)：
    //   原地转的目标朝向是录制 waypoint 的车头朝向, 而拐角后那 0.3~1m 路径本身还在弯里,
    //   所以转完交回纯跟踪时 θe 还有 ~15~20°, 此时若按巡航速度跑、前视又被拐角夹到 0.35m,
    //   κ=2sinθe/Ld≈1.9 → ω 直接顶到 0.45 反方向掰，车头甩出去十几度再拉回来(这就是
    //   "原地转完衔接直走小幅摆动")。出弯阶段用「长前视(不受拐角夹紧) + 低速」把残余
    //   朝向误差磨掉再提速。SITL 实测：θe 24°→ 出弯 ω 从 0.45 降到 0.05 量级。
    corner_exit_vx_     = declare_parameter("corner_exit_vx", 0.12);      // 出弯限速 (m/s)
    corner_exit_align_deg_ = declare_parameter("corner_exit_align", 5.0);  // |θe| 小于它即可出弯(度)
    corner_exit_sec_    = declare_parameter("corner_exit_sec", 2.0);      // 出弯阶段超时兜底 (s)
    // 拐角「出口朝向」的测量基线 (m)：从拐角点沿密集路径再往前这么多米，取整段的方向当目标朝向。
    // 原来用相邻两点的 seg2（基线=抽稀步长 0.05~0.5m）或录制 waypoint 的 yaw，两者在示教时
    // 原地被拖动/绕行的位置都会读错：实测 16:21 那条路径在 (3.55,0.0) 处两者都是 0°(朝东)，
    // 而路径实际要往南 1m —— 拐角停转把车头扳到东、纯跟踪立刻满舵往南掰，两边对打，
    // 17s 内同一个拐角锁了 4 次(摆头)。基线拉长到 1m 就能跨过这种局部糊点。
    corner_exit_baseline_ = declare_parameter("corner_exit_baseline", 1.0);
    // 同一个拐角转完后的冷却 (s)：冷却期内不再原地锁转，交给纯跟踪。防止
    // 「锁→出弯残余误差超门限→再锁→反着转」的极限环（见 corner_in_cooldown）。
    corner_relock_cooldown_ = declare_parameter("corner_relock_cooldown", 3.0);

    // ---- 转向方式 ----
    //   in_place (默认) = 路径点自己的转角都靠原地转向: 每到一个真转角先停稳, 再原地转
    //                    到「朝向下一个 waypoint」, 然后直行过去。直行段内的角度差
    //                    (漂移/残差) 由 straight_steer_* 那组参数边走边转修, 不停车
    //                    (关掉 straight_steer_enabled 就退回「直行 ω≡0 + 停车重瞄」)。
    //     为什么转角要原地转: 底盘是占空比开环 (CAN 0x0004/0x0005) + duty_smooth_divisor=30
    //     的 0.6s 一阶平滑, 带线速度转向时实际角速度只有指令的 85~90%、且滞后 0.6s,
    //     纯跟踪闭环必然摆头 —— 实测 83° 的弯跑成 101°, 松手后还余转 20~26°,
    //     再触发 ±13° 来回磨 5s。原地转时底盘跟得上 (实测 1.28~1.38 倍指令),
    //     角度反而准, 而且陀螺运动门控是开的, EKF 直接用陀螺积分航向。
    //     同理, 直行段的纠偏也只修几度的量、并且限速到 straight_steer_vx, 不是转弯。
    //   arc = 老行为: RPP/Stanley 边走边转, 只在大拐角 (corner_rotate_deg) 停转。
    turn_mode_ = declare_parameter<std::string>("turn_mode", "in_place");
    if (turn_mode_ != "in_place" && turn_mode_ != "arc") {
      RCLCPP_WARN(get_logger(), "未知 turn_mode='%s', 回退 in_place", turn_mode_.c_str());
      turn_mode_ = "in_place";
    }
    // 中间 waypoint 的到达半径 (m): 进圈, 或沿上一段方向越过端点, 都算到达。
    waypoint_tolerance_ = declare_parameter("waypoint_tolerance", 0.15);
    // 越过端点判据的横向合理性兜底 (m)。2026-11-26 用户要求"到达判定不受横向偏差影响"：
    // 11-26 10:04 轮黄线避让把车横向推离示教线 1.5 m、补偿又把 cte 藏住，经过 waypoint
    // 时 |lateral| > 3×tol(0.75) → 到达永远不判 → 目标索引卡在 #4 开了 79 m，过道尽头
    // 的原地转向也没触发。现在越过端点只看「沿路径进度」，横向只用这个 3 m 的合理性门
    // 兜底（远大于避让上限 lane_max_offset_m=2.0，正常横向偏差不会影响判定）。
    // 设 <=0 关闭该兜底（纯沿进度判定）。
    // 2026-11-30 3.0 → 6.0：FAST-LIO 有固定横偏、黄线也可能把车让开 1~2 m，到达/终点判定
    // 的横向兜底要盖住这个量级，否则"沿路径进度越过端点"会被横向门挡住、过道尽头不判到达。
    arrive_lateral_sanity_m_ = declare_parameter("arrive_lateral_sanity_m", 6.0);
    // 选"下一个目标 waypoint"时的最小前视距离 (m): 到达一个点后, 往后跳过所有离车
    // 不足这么远的点再定目标。录制端现在存的是 odom 原始点, 密集段点距只有 5cm,
    // 拿 5cm 外的点算方位角, 横向抖 2cm 就是 20 多度 → 原地乱转。
    // 只影响"瞄哪个点", 不删点不改点 (路径本身保持录制原样)。
    min_wp_span_ = declare_parameter("min_wp_span", 0.50);
    // 原地转的完成判据 (度)。比拐角停转的 5° 更严: 直行期间车头不控, 残余误差会以
    // sin(误差)×距离 的速度放大成横向偏差, 5° 跑 3m 就偏 0.26m。
    // 这个值同时就是「转完的落点残差」—— 判据是 remain=|θe|-|实测ω|·τ ≤ tol, 按设计
    // 就是预判停在差 tol 的地方。实测(含 τ=0.6 仿真的)残差 ≈ tol: 2° → 2~3°, 0.7° → 1~2°。
    // 调太小会在起步死区附近磨时间(底盘纯旋转强制 ≥rotate_breakaway_duty, 小角度是一跳一跳的),
    // 保守取 0.7°: 5° 小转的残差 1.2°, 90° 大转 2.3°。
    // 顺带: 小于 tol 的转角直接判完成、一步不走 (2° 的偏差走 sin2°×3m=0.1m 横向, 可接受)。
    in_place_align_tol_deg_ = declare_parameter("in_place_align_tol", 0.7);
    // 共线判据 (度): 到 waypoint 时若朝下一个 waypoint 的方位和当前车头夹角 ≤ 它, 就
    // 不停车、不转向, 直接继续直行。缓弯/密集点上相邻 waypoint 几乎共线, 每个都
    // 停一次(含 0.6~1.4s 停稳)是不可接受的; 偏出来的横向误差交给 DRIVE 段的边走边转纠偏
    // (straight_steer_*, 老行为才是 in_place_max_cte_ 停车重瞄)。
    // 换 waypoint 时「下一段与车头夹角小于此值就不停车、继续直行」。
    // 2026-11-21 15:33 实测：3° 太紧 —— 车横向偏 0.3~0.5m、waypoint 在 4.7m 外时，
    // 方位角偏差 atan(0.4/4.7)≈5° 就超过 3°，于是每个 waypoint 都停车原地转，
    // 出现 ±13° 的左右甩动。真实拐角 80~95°，放到 8° 不会漏掉。
    // 2026-11-30 8 → 30（用户要求"对跟踪的朝向不做要求"）：黄线补偿会让车头保持
    // 避让偏航（2026-12-03 起 angle_hold_ratio=1.0，所有段都不恢复），在稀疏 waypoint
    // 的直道上每个点都可能超过 8° → 每个点都停一下原地转。放到 30° 后：真实拐角
    // （80~95°）照旧停转，避让/横向偏移带来的 10~25° 由直行段的边走边转
    // （straight steer）在行驶中修，不再停车。
    in_place_skip_deg_ = declare_parameter("in_place_skip_deg", 30.0);
    // 直行偏离 → 停车重瞄 的冷却时间。2026-11-21 16:14 实测：cte=0.40、避让补偿 −0.25，
    // 有效偏差 0.65 超过 0.6 → 停车重瞄；转完偏差不变 → 立刻再触发，5Hz 死循环卡死 45s。
    // 冷却 + 「重瞄后先朝 waypoint 收敛」两条一起解决。
    cte_reaim_cooldown_sec_ = declare_parameter("cte_reaim_cooldown_sec", 3.0);
    // 刹车提前量 (rad): 角误差小于它开始线性降速, 减小过冲。
    in_place_brake_rad_ = declare_parameter("in_place_brake_rad", 0.5);
    // 转完停稳的最短时长 (s): 底盘占空比有 ~0.6s 滞后, 不等人会把起步画成一道弧。
    // 实际还会再等实测角速度掉到 in_place_settle_wz 以下 (见 control_in_place 的 SETTLE)。
    in_place_settle_sec_ = declare_parameter("in_place_settle_sec", 0.6);
    // 停稳判据: 实测角速度低于它才算停稳 (rad/s)。实测底盘一阶滞后 τ≈0.6s, 0.32 rad/s
    // 的残余要 1.2s 才衰减到 0.04; 不等它, 起步第一秒会带着几度/秒的角速度画弧。
    in_place_settle_wz_ = declare_parameter("in_place_settle_wz", 0.04);
    // 直行段的横向偏差带宽 (m): 只在 straight_steer_enabled=false (老行为) 时用 ——
    // 那时直行不控车头, 偏出「起步点→waypoint」这条线超过它就停车重瞄 (还是原地转)。
    in_place_max_cte_ = declare_parameter("in_place_max_cte", 0.20);
    // 松手后的滑行时间常数 (s): 用来预判「现在松手还会转过头多少」= |实测角速度|×它。
    // 与底盘 duty_smooth_divisor 的时间常数 (30×0.02=0.6s) 对齐。
    in_place_coast_tau_ = declare_parameter("in_place_coast_tau", 0.6);
    // 原地转的「目标角」取法：到目标 waypoint 的距离 ≥ 它 → 用朝目标点的方位角；
    // < 它 → 改用该 waypoint 的存储朝向。2026-11-24 15:29 第 6 条直道后实测：最后两个
    // waypoint 只差 0.27 m，方位角随位置抖 ±30°/10cm，车原地满幅来回转 15s 直到超时。
    rotate_bearing_min_dist_ = declare_parameter("rotate_bearing_min_dist", 0.6);

    // ---- 直行段的边走边转纠偏 (DRIVE 相位) ----
    // 直线段上的角度差 (定位漂移、上一步原地转的残差) 以前是「直行 ω≡0 → 横向偏出
    // in_place_max_cte → 停车重瞄」。但 cte ≈ 行驶距离×sin(航向误差), 段长压到 5m 后
    // 0.2m 门限必然在段末触发, 而那时离目标点只剩几十厘米 —— 朝这么近的点测方位角
    // 完全病态 (0.05m 处里程计抖 5cm 就是几十度), 实测原地转 60~120° 再转回来。
    //
    // 现在: 直行段按基线 (起步点→waypoint) 的航向差 + 横向偏差做闭环, 以
    // straight_steer_vx 限速边走边转把它修回来, 不再停车重瞄。
    //   straight_steer_enabled = false 就是老行为 (直行 ω 恒为 0 + 停车重瞄), 留作退路。
    // 底盘是占空比开环 + 0.6s 一阶平滑, 带速转向只有指令的 85~90% 且滞后, 所以增益
    // 不能大、速度必须压下来, 否则就是历史上那个「边走边转必摆头」。
    straight_steer_enabled_ = declare_parameter("straight_steer_enabled", true);
    straight_steer_k_theta_ = declare_parameter("straight_steer_k_theta", 1.0);  // (rad/s)/rad
    straight_steer_k_cte_   = declare_parameter("straight_steer_k_cte", 0.6);    // (rad/s)/m
    // 黄线避让补偿：避让节点把「实际加进去的转角/横向位移」发布过来，这里从参考里扣掉，
    // 让跟踪器不把避让当成跟踪误差反过来修正（否则两边对拉、各修一半）。
    // 注意：只改控制用的参考，日志里的 cte/θe 仍是真实值。
    // 直行基线锚定方式：
    //   true  = 用「上一个 waypoint → 下一个 waypoint」这条**路径段**当基线（推荐）。
    //           每次换 waypoint 时参考线不变，航向误差不会阶跃，避免每 4.7m 一次
    //           9° 的右打回摆；cte 也变成相对真实路径的偏差。
    //   false = 老行为：基线从「车当前所在位置」指向下一个 waypoint。
    //           问题：车的偏移被基线吸收（cte≈0），换点时航向误差阶跃 → 来回摆。
    straight_baseline_from_path_ = declare_parameter("straight_baseline_from_path", true);
    avoid_comp_enable_ = declare_parameter("avoid_comp_enable", true);
    avoid_comp_topic_ = declare_parameter<std::string>(
        "avoid_comp_topic", "/yellow_line_avoid/applied");
    // 补偿残差限幅 (m)：黄线补偿只允许抵消「实际还测得到的偏移」——
    // 实际用 comp_c_eff = clamp(comp_c, cte−slack, cte+slack)。
    // 2026-11-27 15:34 轮：直道里黄线把 lat_acc 累到 −1.0/−1.25 m（推停后不清零，
    // 只衰减 angle_acc），到直道末→停靠点的短腿上每次重瞄都把 cte 基线重置成 ≈0，
    // 冻结的 comp_c 于是变成永远消不掉的假偏差：cte_eff≈1.0 > straight_steer_max_cte(当时 0.6，现 2.0)
    // → 每 3 s 一次「停车重瞄」；直行段 c=cte−comp_c≈+1.0 → wz 饱和 −0.25 右转，
    // 每段画 30~40° 右弧再原地转回来 → 停靠点前 84 s / 110 s 的蛇形。
    // 限幅后残差最多 ±slack。0 = 关闭（退回全额使用补偿）。
    avoid_comp_max_residual_m_ = declare_parameter("avoid_comp_max_residual_m", 0.10);
    // 动态黄线偏移（2026-12-01）：不再用固定的 lat_acc 账本，而是用每次避让 episode 的
    // 实测 Δcte 作为“已知横移”，从控制用的 cte 里扣掉。offset 从该段第一次 active 开始
    // 记 cte0，之后 offset = cte − cte0；最后一次 active 后再跟 hold_sec 秒（覆盖避让后
    // 仍带着保持航向继续漂的那段），然后冻结。换路径时清零。
    avoid_measured_offset_enable_ = declare_parameter("avoid_measured_offset_enable", true);
    avoid_measured_offset_hold_sec_ = declare_parameter("avoid_measured_offset_hold_sec", 15.0);
    avoid_measured_offset_max_m_ = declare_parameter("avoid_measured_offset_max_m", 4.0);
    // 横向补偿开关：当定位层已经做“横向冻结 + 持续扣 offset”时置 false，
    // 避免 path_follower 再扣一次；航向补偿 comp_h 仍然保留。
    avoid_comp_lateral_enable_ = declare_parameter("avoid_comp_lateral_enable", true);
    // 位姿航向的固定偏置 (deg)：map->base_link 的 yaw 恒定比车的真实运动方向高这个值。
    // 2026-11-24 实测（位置差分得到的运动方位 vs 位姿 yaw，11-21/11-23/11-24 三个 run、
    // +x/−x/−y 三个方向、十几条长廊）：差值全部 +1.83~+2.18°，同号恒定，不随距离/时间变，
    // 且在当天第一次行进中纠偏之前就存在 —— 是雷达/IMU 相对底盘前进轴的安装偏置，
    // 不是漂移（走廊里 yaw 弱可观，匹配也拉不回来）。
    // 后果：h = 路径方位 − yaw 恒偏 −1.9°，与 cte 项平衡后车稳态停在 cte ≈ −0.05 m。
    // 处理：控制/日志统一用「底盘航向」= 位姿 yaw − 本偏置；录制的路径 yaw 同样在
    // path_cb 里扣掉，保证「位姿 yaw 与路径 yaw」仍在同一帧里比较。位置/cte 不动。
    // 注：只改本节点的输入，不改 TF/验证器；RViz 里 pose 箭头仍是传感器帧的 yaw。
    pose_yaw_offset_rad_ = declare_parameter("pose_yaw_offset_deg", 1.9) * M_PI / 180.0;
    // 修正角速度上限 (rad/s): 只是「抹平角度差」, 不是转弯, 别超 max_angular_speed。
    straight_steer_max_wz_  = declare_parameter("straight_steer_max_wz", 0.25);
    // 纠偏时的限速 (m/s): 底盘带速转向有滞后, 速度越低越不像画弧。
    straight_steer_vx_      = declare_parameter("straight_steer_vx", 0.12);
    // 死区: 太小会对着定位噪声来回修 (摆头), 太大会把偏差养大。
    straight_steer_dead_deg_ = declare_parameter("straight_steer_dead_deg", 0.5);
    straight_steer_dead_m_   = declare_parameter("straight_steer_dead_m", 0.02);
    // 横向偏出这么多就不再指望「边走边转」兜回来 (车宽量级), 退回停车重瞄。
    // 2026-11-30 用户定调：0.60 → **2.0**。黄线纠正造成的横向偏移（cte 涨到 1 m 级）是
    // 允许的、要让它继续涨：只要黄线还在触发带内就继续纠正，跟踪器不要因为残差大就
    // 停车重瞄/往回拉。2.0 与 `lane_max_offset_m` 对齐，只留一个"定位整体跑飞"的兜底
    // （超过 2 m 才停）。到点/停靠的判定不受横向影响：旋转点/终点走"沿路径进度越过端点"
    // （横向 3 m 兜底），停靠点有 1.0 m 宽松到达 → 照样能触发定位修正。
    straight_steer_max_cte_  = declare_parameter("straight_steer_max_cte", 4.0);

    // 定位修正偏移平滑: 录制路径时 map->odom 修正会在真弯后引入横向偏移/静止毛球,
    // 回放时这些假弯会让机器人乱转。这里在收到路径后做几何去抖动, 保留真实大转角。
    // 原地转向合并: 录制端原样存 odom, 原地打转留下的一串密集点在这里折成一个角点.
    // 只有「位置几乎不动、朝向转了一大截」的段会被折; 其它点一个都不动 (无几何平滑).
    path_merge_inplace_enabled_ = declare_parameter("path_merge_inplace_enabled", true);
    inplace_merge_dist_ = declare_parameter("inplace_merge_dist", 0.30);  // 累计位移上限 (m)
    inplace_merge_deg_  = declare_parameter("inplace_merge_deg", 30.0);   // 累计转角阈值 (度)

    obs_enabled_  = declare_parameter("obstacle_enabled", true);
    // ---- 障碍检测窗（输入是 raw_rslidar_to_ros_cloud.py 的 ROS 轴云：x 前 / y 左 / z 上）----
    // 坐标原点在 imu_link，装在 base_footprint 前方 0.37m、离地 0.29m。
    //
    // 历史坑：这段判断最初是给 FAST-LIO body 系（z 前 / x 下）的 /cloud_registered_imu 写的，
    // 后来输入改成 ROS 轴云却没跟着改，x/z 互换了。于是「前向 0~20cm、离地 0~20cm」
    // 实际变成「雷达上方 10~20cm、前方 0~20cm 的一条薄片」—— 正好压在车顶/雷达护罩前沿上，
    // 车一动就冒出 5~12 个自返回点触发假障碍（2026-10-23 导航日志：同一组点在 4 个
    // 完全不同的世界位置/航向反复出现，最近值恒在 0.10~0.13m，就是窗口下边界本身）。
    obs_min_fwd_  = declare_parameter("obstacle_min_range", 0.30);   // 前向最近 (m, 距雷达)
    obs_max_fwd_  = declare_parameter("obstacle_stop_dist", 0.80);   // 前向最远 (m, 距雷达)
    obs_half_y_   = declare_parameter("obstacle_half_width", 0.30);  // 横向 ±y (m)
    obs_h_min_    = declare_parameter("obstacle_height_min", 0.08);  // 离地高度下限 (m)
    obs_h_max_    = declare_parameter("obstacle_height_max", 0.45);  // 离地高度上限 (m)
    obs_lidar_z_  = declare_parameter("obstacle_lidar_height", 0.29); // 雷达离地高度 (m)
    obs_min_pts_  = declare_parameter("obstacle_min_points", 15);    // 5 点太容易踩到噪声
    obs_clear_s_  = declare_parameter("obstacle_clear_time", 1.0);
    // 障碍点云输入：方案一用原始稳定云 /cloud_registered_imu_raw（BEST_EFFORT），
    // 避免订阅 /cloud_registered_imu（odom bridge 已改 RELIABLE，BEST_EFFORT subscriber 连不上）。
    pointcloud_topic_ = declare_parameter<std::string>("pointcloud_topic", "/cloud_registered_imu_raw");

    ctrl_hz_      = declare_parameter("control_rate", 20.0);
    // 停止保持时长：到点/停止/暂停后**继续**按控制频率发这么多秒零速再彻底静默。
    // 原因见 control_loop 里的 stop_hold_publish()：底盘 serial_connect 只在收到 cmd_vel
    // 时才把内部占空比发一次 CAN，且内部有 STEP_COUNT=10 的每帧 1/10 步平滑 —— 上游发一帧
    // 零速它只走 1/10 步，最后一帧 CAN 里仍是残留前进占空比，之后没人再发就永久保持，
    // 表现就是「到点不停、继续往前爬」。发够 1.5s(20Hz=30 帧) 才能把占空比压过电机死区。
    stop_hold_sec_ = declare_parameter("stop_hold_sec", 1.5);
    // 恢复软启动时长 (s)：暂停期间底盘已经按 τ≈0.6s 把占空比衰减到 0、PID 状态也清零，
    // 恢复后直接从 0 叠到起步地板（原地转是 rotate_breakaway_duty=120）会「蹦一下」。
    // 这里在恢复后再发一段零速，让起步和正常原地转的起步基线一致（正常起步前面还有
    // 0.6s 的 IpPhase::SETTLE，占空比只衰减到 ~40%，台阶小得多）。
    // 设 0 关闭（恢复立即下发）。
    resume_settle_sec_ = declare_parameter("resume_settle_sec", 0.4);
    // 暂停期间人工绕行后恢复：把目标索引前移到当前位置前方最近的 waypoint，
    // 被绕过的点不再回头跟踪。只向前搜（不回头），最近点离车超过 resume_resync_max_dist_m
    // 就放弃（说明人工把车开离了这条路，交给人重新给路径）。
    resume_resync_enable_ = declare_parameter("resume_resync_enable", true);
    resume_resync_max_dist_m_ = declare_parameter("resume_resync_max_dist_m", 5.0);
    // 默认 base_link 而不是 base_footprint：URDF 里 base_footprint_to_base_link 的
    // origin 是 0 0 0（两帧完全重合），但 FAST-LIO 当 odom 的模式下 odom->base_link 是
    // 动态发布的，base_link 有了第二个父级之后 tf2 只保留动态那条，base_footprint 变成
    // 孤立帧（tf 树里根本不存在），继续用它会一直 "map->base_footprint 不存在"。
    // 换成 base_link 对轮速 odom 模式同样成立（静态链 base_footprint->base_link 恒等）。
    robot_frame_  = declare_parameter<std::string>("robot_frame", "base_link");
    global_frame_ = declare_parameter<std::string>("global_frame", "map");
    // 诊断用：nav 日志要把 map->base 拆成 odom->base 与 map->odom 两段，
    // 区分「yaw 跳变来自 odom(FAST-LIO)」还是「map->odom 被纠偏改了」。
    odom_frame_   = declare_parameter<std::string>("odom_frame", "odom");
    auto_start_   = declare_parameter("auto_start", false);

    // ---- 导航日志 (输出到 地图文件夹/导航log) ----
    log_enabled_ = declare_parameter("log_enabled", true);
    log_rate_    = declare_parameter("log_rate", 10.0);
    {
      std::string output_dir = declare_parameter<std::string>(
          "output_dir",
          std::string(getenv("HOME") ? getenv("HOME") : ".") + "/cleaner/mapping_sessions");
      if (!output_dir.empty() && output_dir[0] == '~') {
        const char* home = getenv("HOME");
        if (home) output_dir = std::string(home) + output_dir.substr(1);
      }
      std::string sub = declare_parameter<std::string>("log_subdir", "导航log");
      log_dir_ = output_dir + "/" + sub;
    }
    if (log_enabled_) open_log();

    // ---- TF ----
    tf_buffer_   = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    // ---- pub / sub ----
    cmd_vel_pub_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
    obs_cloud_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("~/obstacle_points", 5);
    // [offset, cte-offset, active]：动态黄线偏移，供门控/日志核对。
    avoid_offset_pub_ = create_publisher<std_msgs::msg::Float32MultiArray>(
      "/path_follower/yellow_offset", 10);
    // 自动跟踪激活标志：turn_on_robot 据此临时关闭轮速 yaw 死区。
    if (avoid_comp_enable_) {
      avoid_comp_sub_ = create_subscription<std_msgs::msg::Float32MultiArray>(
        avoid_comp_topic_, 10,
        [this](const std_msgs::msg::Float32MultiArray::SharedPtr msg) {
          if (msg->data.size() >= 2) {
            avoid_angle_comp_.store(static_cast<float>(msg->data[0]));
            avoid_lat_comp_.store(static_cast<float>(msg->data[1]));
          }
          // data[2] = 黄线是否正在出力（方案一"实测对账"用）
          if (msg->data.size() >= 3) {
            avoid_active_.store(msg->data[2] > 0.5f);
          }
        });
      RCLCPP_INFO(get_logger(), "黄线避让补偿: 订阅 %s", avoid_comp_topic_.c_str());
    }
    tracking_active_pub_ = create_publisher<std_msgs::msg::Bool>(
        "/path_tracking/active", rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable());
    publish_tracking_active();
    path_sub_    = create_subscription<nav_msgs::msg::Path>(
        "teach_path", rclcpp::QoS(rclcpp::KeepLast(1)).transient_local(),
        std::bind(&PathFollowerNode::path_cb, this, std::placeholders::_1));

    // ---- 陀螺 yaw 角速度（只写日志，不参与控制）----
    // 目的：nav_follow 日志里的 yaw/wz 全是轮速 odom 算的，一旦「轮速说没偏、车实际偏了」
    // 就分不清是真转向还是打滑。这里订阅**未经运动门控**的原始 IMU（门控只作用于 /imu/data），
    // 直行时也能拿到真实角速度，逐行写进日志就能直接对拍。
    // 轴/刻度/零偏必须和 imu_republish.yaml 一致，否则这一列和 odom 不可比。
    gyro_topic_ = declare_parameter<std::string>("gyro_topic", "/rslidar_imu_data");
    gyro_axis_  = declare_parameter<std::string>("gyro_axis", "y");
    gyro_scale_ = declare_parameter<double>("gyro_scale", 1.046);
    gyro_bias_  = declare_parameter<double>("gyro_bias", -0.004804);
    gyro_sub_ = create_subscription<sensor_msgs::msg::Imu>(
        gyro_topic_, rclcpp::SensorDataQoS(),
        std::bind(&PathFollowerNode::gyro_cb, this, std::placeholders::_1));

    if (obs_enabled_) {
      auto sensor_qos = rclcpp::QoS(rclcpp::KeepLast(5))
          .reliability(RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT);
      cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
          pointcloud_topic_, sensor_qos,
          std::bind(&PathFollowerNode::cloud_cb, this, std::placeholders::_1));
    }

    // ---- 服务 ----
    using std::placeholders::_1; using std::placeholders::_2;
    srv_start_  = create_service<std_srvs::srv::Trigger>("~/start_follow",
                    std::bind(&PathFollowerNode::start_cb, this, _1, _2));
    srv_stop_   = create_service<std_srvs::srv::Trigger>("~/stop",
                    std::bind(&PathFollowerNode::stop_cb, this, _1, _2));
    srv_pause_  = create_service<std_srvs::srv::Trigger>("~/pause",
                    std::bind(&PathFollowerNode::pause_cb, this, _1, _2));
    srv_resume_ = create_service<std_srvs::srv::Trigger>("~/resume",
                    std::bind(&PathFollowerNode::resume_cb, this, _1, _2));

    // ---- 控制循环 ----
    int ms = static_cast<int>(1000.0 / ctrl_hz_);
    ctrl_timer_ = create_wall_timer(std::chrono::milliseconds(ms),
                                    std::bind(&PathFollowerNode::control_loop, this));

    RCLCPP_INFO(get_logger(),
      "PathFollower 就绪: Ld=%.1f+%.1f*v v=%.1f ω=%.1f obs=%s",
      la_base_, la_kv_, max_vx_, max_wz_, obs_enabled_ ? "on" : "off");
  }

private:
  // ======================== 服务 ========================
  void start_cb(const std_srvs::srv::Trigger::Request::SharedPtr,
                std_srvs::srv::Trigger::Response::SharedPtr res) {
    if (!path_ || path_->poses.size() < 2) {
      res->success = false; res->message = "没有路径, 请先通过 /teach_path 发布"; return;
    }
    path_idx_ = 0;
    dense_idx_ = 0;
    last_cmd_ = geometry_msgs::msg::Twist();
    hold_active_ = false;
    corner_lock_ = false;
    settle_active_ = false;
    corner_exit_ = false;
    corner_done_valid_ = false;
    reset_ip_state();
    obs_clear_ = rclcpp::Time(0);
    state_ = State::FOLLOWING;
    RCLCPP_INFO(get_logger(), "▶ 开始跟踪: %zu waypoints", path_->poses.size());
    log_event("start_follow 手动开始跟踪, waypoints=" + std::to_string(path_->poses.size()));
    res->success = true; res->message = "开始跟踪";
  }

  void stop_cb(const std_srvs::srv::Trigger::Request::SharedPtr,
               std_srvs::srv::Trigger::Response::SharedPtr res) {
    state_ = State::IDLE;
    obs_clear_ = rclcpp::Time(0);
    publish_stop();
    log_event("stop 停止跟踪");
    res->success = true; res->message = "已停止";
  }

  void pause_cb(const std_srvs::srv::Trigger::Request::SharedPtr,
                std_srvs::srv::Trigger::Response::SharedPtr res) {
    if (state_ == State::FOLLOWING) {
      state_ = State::PAUSED; publish_stop();
      log_event("pause 暂停跟踪");
      res->success = true; res->message = "已暂停";
    } else { res->success = false; res->message = "不在跟踪中"; }
  }

  void resume_cb(const std_srvs::srv::Trigger::Request::SharedPtr,
                 std_srvs::srv::Trigger::Response::SharedPtr res) {
    if (state_ == State::PAUSED) {
      state_ = State::FOLLOWING;
      // 暂停期间控制环整段 return，下列状态都停在暂停前那一刻，恢复前必须作废：
      //  · hold_active_：暂停短于 stop_hold_sec 时保持窗口还没走完，别带进跟踪；
      //  · ip_have_prev_/yaw_rate_：update_yaw_rate 只在控制环里跑，暂停期间的
      //    差分基准是旧的。ROTATE 的「预判过冲 coast」和 SETTLE 的 quiet 判据都用它，
      //    带着暂停前的角速度会让判据误判（提前判到位 / 等不到停稳、只能等 2s 兜底）。
      hold_active_ = false;
      ip_have_prev_ = false;
      yaw_rate_ = 0.0;
      // 转角 deadline 是绝对时间，暂停久了恢复时已过期 → 会把这次转角当超时放弃。
      if (ip_phase_ == IpPhase::ROTATE) begin_ip_rotate();
      // 恢复软启动：先发一段零速再起步（原因见 resume_settle_sec_ 的声明处）。
      if (resume_settle_sec_ > 0.0) {
        resume_settle_deadline_ =
          std::chrono::steady_clock::now() + sec_dur(resume_settle_sec_);
        resume_settle_active_ = true;
      }
      // 人工绕行后的路径重同步（在软启动之前把目标索引定好）
      if (resume_resync_enable_) {
        if (auto pose = get_pose()) {
          resync_after_pause(*pose);
        } else {
          log_event("resume 取不到位姿，跳过路径重同步");
        }
      }
      {
        std::ostringstream note;
        note << "resume 恢复跟踪";
        if (resume_settle_active_) note << ", 软启动 " << std::fixed <<
          std::setprecision(2) << resume_settle_sec_ << "s";
        log_event(note.str());
      }
      res->success = true; res->message = "已恢复";
    } else { res->success = false; res->message = "未暂停"; }
  }

  // ======================== 回调 ========================
  void path_cb(const nav_msgs::msg::Path::SharedPtr msg) {
    if (msg->poses.size() < 2) return;
    bool first = (path_ == nullptr);
    // path_loader 按 1Hz 反复重发同一条路径: 已经跑完 (FINISHED) 的那条不要再重新起步，
    // 否则 auto_start 每秒把状态拉回 FOLLOWING、又立刻判到终点，反复打「到达终点」，
    // 还每秒翻转一次 /path_tracking/active（底盘 yaw 死区跟着抖）。
    const std::string sig = path_sig(*msg);
    const bool sig_changed = (!last_msg_sig_.empty() && sig != last_msg_sig_);
    last_msg_sig_ = sig;
    if (auto_start_ && state_ == State::FINISHED && !last_msg_sig_.empty() &&
        last_msg_sig_ == finished_sig_) {
      return;
    }
    // 换了一条路径 (waypoint 数变了, 例如停靠点编排器一段段地发) → 原地转向的目标索引
    // 可能越界或停在旧路径的点上, 必须重置。path_loader 按 1Hz 重发同一条路径时
    // waypoint 数不变, 不会误重置。
    const bool new_path = (last_raw_path_n_ != 0 && last_raw_path_n_ != msg->poses.size());
    last_raw_path_n_ = msg->poses.size();
    if (first || new_path || sig_changed) {
      reset_ip_state();
      // 只有**真的换了路径**才清黄线避让补偿。1Hz 重发同一条路径时不能清，
      // 否则「保持偏移不回」每秒被清零一次，等于没生效。
      avoid_angle_comp_.store(0.0f);
      avoid_lat_comp_.store(0.0f);
      avoid_meas_correction_ = 0.0;
      avoid_active_prev_ = false;
      avoid_cte0_ = 0.0;
      avoid_measured_offset_ = 0.0;
      avoid_measured_offset_base_ = 0.0;
      avoid_measured_offset_cte0_ = 0.0;
      avoid_measured_offset_seeded_ = false;
      avoid_measured_offset_measuring_ = false;
      avoid_measured_offset_active_prev_ = false;
    }
    path_ = msg;
    if (path_merge_inplace_enabled_) {
      auto merged = merge_in_place_turns(msg);
      if (merged && merged->poses.size() >= 2 && merged->poses.size() != msg->poses.size()) {
        RCLCPP_INFO(get_logger(),
          "🔀 原地转向合并: %zu → %zu waypoints", msg->poses.size(), merged->poses.size());
        path_ = merged;
      }
    }
    // 位姿 yaw 已扣掉安装偏置（pose_yaw_offset_deg），录制路径里的 yaw 是旧帧（与原始
    // 位姿同帧），这里同步扣掉，保证「位姿 yaw vs 路径 yaw」比较仍在同一帧
    // （终点朝向 yaw_error_to_last / 拐角回退用录制 yaw）。位置一个都不动。
    if (std::abs(pose_yaw_offset_rad_) > 1e-9) {
      auto shifted = std::make_shared<nav_msgs::msg::Path>(*path_);
      for (auto & ps : shifted->poses) {
        const double y = normalize_angle(
          quat_yaw(ps.pose.orientation.x, ps.pose.orientation.y,
                   ps.pose.orientation.z, ps.pose.orientation.w) - pose_yaw_offset_rad_);
        ps.pose.orientation.x = 0.0;
        ps.pose.orientation.y = 0.0;
        ps.pose.orientation.z = std::sin(0.5 * y);
        ps.pose.orientation.w = std::cos(0.5 * y);
      }
      path_ = shifted;
    }
    build_dense_path();
    if (first) RCLCPP_INFO(get_logger(),
      "📥 收到路径: %zu waypoints → 插值 %zu 点", msg->poses.size(), dense_path_.size());
    log_event("收到路径 waypoints=" + std::to_string(msg->poses.size()) +
              " 插值点=" + std::to_string(dense_path_.size()));
    // auto_start 模式: 空闲/已结束时收到新路径直接开始跟踪 (供 waypoint_docking 等编排器用)
    if (auto_start_ && (state_ == State::IDLE || state_ == State::FINISHED)) {
      path_idx_ = 0;
      dense_idx_ = 0;
      last_cmd_ = geometry_msgs::msg::Twist();
      hold_active_ = false;
      corner_lock_ = false;
      settle_active_ = false;
      corner_exit_ = false;
      corner_done_valid_ = false;
      reset_ip_state();
      obs_clear_ = rclcpp::Time(0);
      state_ = State::FOLLOWING;
      RCLCPP_INFO(get_logger(), "▶ 自动开始跟踪: %zu waypoints", msg->poses.size());
      log_event("auto_start 自动开始跟踪, waypoints=" + std::to_string(msg->poses.size()));
    }
  }

  // 原地转向合并 (id 不变: 只合并, 不做任何几何平滑).
  //
  // 录制端现在把 odom 原样存盘, 不再折叠原地打转: 车停下原地转时位置只漂几厘米、
  // 朝向却转了几十度, 于是路径上出现「0.05m 间距、60~80° 朝向差」的一串密集点.
  // 回放时这串点必须折成**一个角点**, 否则原地转向状态机会盯着几厘米外的点算方位角
  // (0.05m 处抖 2cm 就是 20 多度), 原地乱转。
  // 折叠规则: 位置累计移动 < merge_dist 且 朝向累计变化 > merge_deg 的一段连续点 →
  // 保留段首位置 (角点就在那儿) + 段末朝向 (转完后的出弯方向)。
  // 只丢点、不改点: 没被判为原地转向的点原样保留, 位置一个都不动。
  nav_msgs::msg::Path::SharedPtr merge_in_place_turns(
      const nav_msgs::msg::Path::SharedPtr src) const {
    if (!src || src->poses.size() < 3) return src;

    std::vector<std::array<double, 3>> pts;
    pts.reserve(src->poses.size());
    for (const auto& p : src->poses) {
      pts.push_back({p.pose.position.x, p.pose.position.y,
                     quat_yaw(p.pose.orientation.x, p.pose.orientation.y,
                              p.pose.orientation.z, p.pose.orientation.w)});
    }

    const double turn_rad = inplace_merge_deg_ * M_PI / 180.0;
    const size_t n = pts.size();
    std::vector<std::array<double, 3>> out;
    out.reserve(n);
    size_t i = 0;
    while (i < n) {
      size_t j = i;
      double cum_d = 0.0, cum_yaw = 0.0;
      while (j + 1 < n) {
        const double d = std::hypot(pts[j + 1][0] - pts[j][0], pts[j + 1][1] - pts[j][1]);
        if (cum_d + d > inplace_merge_dist_) break;
        cum_d += d;
        cum_yaw += std::fabs(normalize_angle(pts[j + 1][2] - pts[j][2]));
        ++j;
      }
      // 段尾不折 (终点位置/朝向要原样留给终点判定)
      if (j > i && j + 1 < n && cum_yaw > turn_rad) {
        out.push_back({pts[i][0], pts[i][1], pts[j][2]});  // 段首位置 + 段末朝向
        i = j + 1;
      } else {
        out.push_back(pts[i]);
        ++i;
      }
    }
    if (out.size() < 2 || out.size() == n) return src;  // 没合并出东西, 原样返回

    auto res = std::make_shared<nav_msgs::msg::Path>();
    res->header = src->header;
    res->poses.resize(out.size());
    for (size_t k = 0; k < out.size(); ++k) {
      res->poses[k].header = src->header;
      res->poses[k].pose.position.x = out[k][0];
      res->poses[k].pose.position.y = out[k][1];
      res->poses[k].pose.position.z = 0.0;
      const double half = out[k][2] * 0.5;
      res->poses[k].pose.orientation.z = std::sin(half);
      res->poses[k].pose.orientation.w = std::cos(half);
    }
    return res;
  }

  // 路径插值加密: 相邻 waypoint 间按 interp_step_ 线性插值 (位置+yaw 最短角)
  void build_dense_path() {
    dense_path_.clear();
    dense_wp_.clear();
    if (!path_ || path_->poses.size() < 2) return;
    const auto& poses = path_->poses;
    for (size_t i = 0; i + 1 < poses.size(); ++i) {
      const auto& a = poses[i].pose;
      const auto& b = poses[i + 1].pose;
      double x0 = a.position.x, y0 = a.position.y;
      double x1 = b.position.x, y1 = b.position.y;
      double yaw0 = quat_yaw(a.orientation.x, a.orientation.y, a.orientation.z, a.orientation.w);
      double yaw1 = quat_yaw(b.orientation.x, b.orientation.y, b.orientation.z, b.orientation.w);
      double dist = std::hypot(x1 - x0, y1 - y0);
      int n = std::max(1, static_cast<int>(std::ceil(dist / interp_step_)));
      for (int j = 0; j < n; ++j) {
        double t = static_cast<double>(j) / static_cast<double>(n);
        double x = x0 + (x1 - x0) * t;
        double y = y0 + (y1 - y0) * t;
        double yaw = yaw0 + normalize_angle(yaw1 - yaw0) * t;
        dense_path_.push_back({x, y, yaw});
        dense_wp_.push_back(i + 1);  // 该密集点正在逼近的稀疏 waypoint 索引
      }
    }
    const auto& last = poses.back().pose;
    dense_path_.push_back({
      last.position.x, last.position.y,
      quat_yaw(last.orientation.x, last.orientation.y, last.orientation.z, last.orientation.w)});
    dense_wp_.push_back(poses.size() - 1);
  }

  // 原始 IMU 的 yaw 角速度 → ROS 帧 rad/s（不加运动门控），只供日志对拍
  void gyro_cb(const sensor_msgs::msg::Imu::SharedPtr msg) {
    const auto& av = msg->angular_velocity;
    const double raw = (gyro_axis_ == "x") ? av.x : ((gyro_axis_ == "z") ? av.z : av.y);
    gyro_wz_ = raw * gyro_scale_ - gyro_bias_;
    gyro_t_ = get_clock()->now();
    gyro_seen_ = true;
  }

  void cloud_cb(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
    if (!obs_enabled_) return;
    if (state_ != State::FOLLOWING && state_ != State::OBSTACLE) return;

    // 检测窗（ROS 轴）：前向 fwd∈[min_range,stop_dist]、横向 |lat|<=half_width、
    // 离地高度 hgt=z+lidar_height∈[height_min,height_max]。见参数声明处的说明。
    int count = 0;
    double min_fwd = 99.0;
    // 收集障碍点用于可视化
    std::vector<float> obs_x, obs_y, obs_z;
    sensor_msgs::PointCloud2ConstIterator<float> ix(*msg, "x"), iy(*msg, "y"), iz(*msg, "z");
    for (; ix != ix.end(); ++ix, ++iy, ++iz) {
      float x = *ix, y = *iy, z = *iz;
      if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) continue;
      const double fwd = x;                 // 距雷达的前向距离（雷达在车头前沿，≈距车头）
      const double lat = y;                 // 左正右负
      const double hgt = z + obs_lidar_z_;  // 离地高度
      if (fwd < obs_min_fwd_ || fwd > obs_max_fwd_) continue;
      if (lat < -obs_half_y_ || lat > obs_half_y_) continue;
      if (hgt < obs_h_min_ || hgt > obs_h_max_) continue;
      obs_x.push_back(x); obs_y.push_back(y); obs_z.push_back(z);
      ++count;
      if (fwd < min_fwd) min_fwd = fwd;
    }

    // 发布障碍点云到 ~/obstacle_points (robot_frame 下)
    if (count > 0) {
      sensor_msgs::msg::PointCloud2 obs_cloud;
      obs_cloud.header = msg->header;
      obs_cloud.height = 1;
      obs_cloud.width = static_cast<uint32_t>(count);
      sensor_msgs::PointCloud2Modifier modifier(obs_cloud);
      modifier.setPointCloud2Fields(3, "x", 1, sensor_msgs::msg::PointField::FLOAT32,
                                       "y", 1, sensor_msgs::msg::PointField::FLOAT32,
                                       "z", 1, sensor_msgs::msg::PointField::FLOAT32);
      sensor_msgs::PointCloud2Iterator<float> ox(obs_cloud, "x"), oy(obs_cloud, "y"), oz(obs_cloud, "z");
      for (int i = 0; i < count; ++i, ++ox, ++oy, ++oz) {
        *ox = obs_x[i]; *oy = obs_y[i]; *oz = obs_z[i];
      }
      obs_cloud_pub_->publish(obs_cloud);
    }

    auto now = get_clock()->now();
    dbg_obs_pts_ = count;
    dbg_obs_min_z_ = (count > 0) ? min_fwd : 0.0;  // 记录的是前向最近距离
    if (count >= obs_min_pts_) {
      if (state_ == State::FOLLOWING) {
        state_ = State::OBSTACLE;
        obs_clear_ = rclcpp::Time(0);
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
          "🛑 障碍减速: %d 点 前向最近=%.2fm", count, min_fwd);
        log_event("障碍减速, 点=" + std::to_string(count) +
                  " 前向最近=" + std::to_string(min_fwd) + "m");
      }
    } else if (state_ == State::OBSTACLE) {
      if (obs_clear_.nanoseconds() == 0) obs_clear_ = now;
      else if ((now - obs_clear_).seconds() >= obs_clear_s_) {
        state_ = State::FOLLOWING;
        obs_clear_ = rclcpp::Time(0);
        RCLCPP_INFO(get_logger(), "✅ 障碍清除, 恢复");
        log_event("障碍清除, 恢复跟踪");
      }
    }
  }

  // ======================== 控制循环 ========================
  void control_loop() {
    publish_tracking_active();
    // θe 只在纯跟踪里刷新：原地转/停稳期间它是上一轮的旧值(≈0)，直接用旧值判"出弯完成"
    // 会在出弯第一帧就误判通过(实测出弯限速一帧都没生效)。每轮先标记成"没算过"。
    theta_e_valid_ = false;
    if (state_ == State::IDLE || state_ == State::PAUSED || state_ == State::FINISHED) {
      stop_hold_publish();
      return;
    }

    // 恢复软启动：从 PAUSED 回到 FOLLOWING 后的头 resume_settle_sec_ 秒只发零速。
    // 暂停里底盘的占空比已衰减到 0、PID 状态清零，直接从 0 叠到起步地板会「蹦一下」；
    // 这段零速把起步基线拉回到和正常起步一致（正常起步前面有 IpPhase::SETTLE）。
    if (resume_settle_active_) {
      if (std::chrono::steady_clock::now() >= resume_settle_deadline_) {
        resume_settle_active_ = false;
      } else {
        geometry_msgs::msg::Twist cmd;  // 全零
        cmd_vel_pub_->publish(cmd);
        last_cmd_ = cmd;
        return;
      }
    }

    // 障碍物状态: 逐步减速至零
    if (state_ == State::OBSTACLE) {
      double dt = 1.0 / ctrl_hz_;
      double vx = smooth(last_cmd_.linear.x, 0.0, accel_vx_, dt);
      double wz = smooth(last_cmd_.angular.z, 0.0, accel_wz_, dt);
      geometry_msgs::msg::Twist cmd;
      cmd.linear.x = vx > 0.005 ? vx : 0.0;
      cmd.angular.z = std::abs(wz) > 0.01 ? wz : 0.0;
      cmd_vel_pub_->publish(cmd);
      last_cmd_ = cmd;
      // 障碍停车期间也记一行：2026-11-30 发现两次位姿 yaw 跳变恰好都在障碍停车里，
      // 旧代码这段时间不写日志，跳变时段完全看不到。
      if (auto robot = get_pose()) {
        log_nav(*robot, cmd.linear.x, cmd.angular.z, dist_to_last(robot->x, robot->y));
      }
      return;
    }

    // 1. 获取位姿
    auto robot = get_pose();
    if (!robot) { publish_stop(); return; }

    // 2. 找最近路径点 (稀疏, 用于序号展示)
    path_idx_ = find_closest(robot->x, robot->y, path_idx_);

    // 3. 检查终点
    double dist_end = dist_to_last(robot->x, robot->y);
    double yaw_err = yaw_error_to_last(*robot);

    // 到达终点圈: 先停稳, 若朝向偏差超过 goal_tol_a_(±10°) 则原地转到终点朝向,
    // 位置在圈内 + 朝向达标 + 停稳 才判定完成。
    // 2026-11-26 与 ip_arrived 同步：越过终点 0.10 m（只看沿路径进度，横向只留
    // arrive_lateral_sanity_m 兜底）也算进终点圈，避免被避让横向推开后永远进不了 0.4 m 圈。
    // 2026-12-03: 一旦进过终点圈/越过终点就锁存，直到 FINISHED。原地转的时候车位姿
    // 会绕转心漂 0.1~0.5m，原来每轮都按 dist_end<0.2m 重判，转出去就掉回 control_in_place
    // 再开回来，造成「转一下→开一下」的来回爬（14:40 #3 实测卡 30s）。
    if (dist_end < goal_tol_xy_ || passed_last(*robot)) {
      goal_capture_active_ = true;
    }
    if (goal_capture_active_) {
      const double dt = 1.0 / ctrl_hz_;
      const auto now_tp = std::chrono::steady_clock::now();
      update_yaw_rate(*robot, now_tp);   // 终点也要看实测角速度, 判断是否还在滑
      double vx = smooth(last_cmd_.linear.x, 0.0, accel_vx_, dt);
      double wz = smooth(last_cmd_.angular.z, 0.0, accel_wz_, dt);

      const double yaw_abs = std::abs(yaw_err);
      const double fine_tol = std::min(
          goal_fine_align_tol_deg_ * M_PI / 180.0, goal_tol_a_);
      // 松手判据 / 收工判据分开：
      //   stop_tol   剩余量（扣掉预判余转）已经会滑进这个带就松手；
      //   finish_tol 真正收工的角度。7° 给 docking 的 ±10° 留 3° 余量。
      // 7° 以内的小过冲不再反向细调（12-03 14:40 #3 实测会在 10~25° 来回摆 30s）。
      const double stop_tol = std::max(fine_tol, 5.0 * M_PI / 180.0);
      const double finish_tol = std::max(fine_tol, 7.0 * M_PI / 180.0);
      const double coast = std::abs(yaw_rate_) * in_place_coast_tau_;
      const double remain = yaw_abs - coast;
      constexpr double kCoarseBand = 30.0 * M_PI / 180.0;

      if (!goal_turn_logged_ && yaw_abs > finish_tol) {
        goal_turn_logged_ = true;
        log_event("终点原地转向开始, 剩余 " +
                  std::to_string(yaw_abs * 180.0 / M_PI) + "°");
      }

      if (vx <= 0.002 && remain > stop_tol) {
        const double dir = (yaw_err > 0.0) ? 1.0 : -1.0;
        double target_w;
        if (yaw_abs > kCoarseBand) {
          // 大角度粗转：保持原来的终点转向速度。
          const double scale = clamp(yaw_abs / 0.5, 0.05, 1.0);
          target_w = dir * max_wz_ * scale;
        } else {
          // ≤30° 的收尾段用一半原地转向速度，越接近 stop_tol 越慢；
          // 保底 5% max_wz 冲过底盘死区。
          const double span = std::max(kCoarseBand - stop_tol, 1e-3);
          const double ramp = clamp((yaw_abs - stop_tol) / span, 0.0, 1.0);
          const double scale = std::max(
              goal_fine_align_speed_ratio_ * (0.2 + 0.8 * ramp), 0.05);
          target_w = dir * max_wz_ * scale;
        }
        wz = smooth(last_cmd_.angular.z, target_w, accel_wz_, dt);
      }

      geometry_msgs::msg::Twist cmd;
      cmd.linear.x = vx > 0.002 ? vx : 0.0;
      cmd.angular.z = std::abs(wz) > 0.01 ? wz : 0.0;
      cmd_vel_pub_->publish(cmd);
      last_cmd_ = cmd;

      // 进入 finish_tol 后松手等实测角速度衰减；只有滑出 goal_tol_a_ 才重新转，
      // 7~10° 的小过冲保持等待，避免来回摆。
      const bool quiet = std::abs(yaw_rate_) <= in_place_settle_wz_;
      if (yaw_abs > goal_tol_a_) {
        goal_fine_since_valid_ = false;
      } else if (yaw_abs <= finish_tol && !goal_fine_since_valid_) {
        goal_fine_since_valid_ = true;
        goal_fine_since_ = now_tp;
      }
      const bool settle_timeout =
        goal_fine_since_valid_ &&
        (now_tp - goal_fine_since_) >= sec_dur(std::max(in_place_settle_sec_, 0.6) + 1.5);
      if (std::abs(vx) < 0.002 && yaw_abs <= finish_tol &&
          std::abs(wz) < 0.01 && (quiet || settle_timeout)) {
        state_ = State::FINISHED;
        finished_sig_ = last_msg_sig_;   // 记下跑完的是哪条路径 (见 path_cb 的重发判定)
        start_stop_hold();   // 结束后继续发一段零速，别让底盘停在残留占空比上
        RCLCPP_INFO(get_logger(), "✅ 到达终点 (最终yaw误差=%.1f°, 实测角速度=%.2f rad/s)",
                    yaw_err * 180.0 / M_PI, yaw_rate_);
        log_event("到达终点, 最终yaw误差=" +
                  std::to_string(yaw_err * 180.0 / M_PI) + "°");
      }
      return;
    }

    // 3.2 只支持原地转向 (turn_mode=in_place): 直行 → 到点停稳 → 原地转 → 再直行。
    //     行驶中角速度恒为 0, 不走纯跟踪的边走边转 (理由见构造里 turn_mode_ 的说明)。
    if (turn_mode_ == "in_place") {
      control_in_place(*robot, dist_end);
      return;
    }

    // 3.5 拐角停转: 前方转角 > corner_rotate_deg 且够近 → 先停稳再原地转向到拐角后朝向
    {
      // 原地转期间也要推进 dense_idx_: 纯跟踪没跑的时候它是冻住的，转完交回纯跟踪时
      // 拐角检测仍从前视"还没过角"的位置往前扫，前视点会落回拐角前那段 → 车头被往
      // 回掰（实测 θe 冲到 +30~+43°、Ld 夹到 0.15，车原地摆动 ±30° 反复 2~3 次）。
      if (state_ == State::FOLLOWING) advance_dense_idx(*robot);

      double cyaw = 0.0, cdist = 1e9, bend = 0.0;
      size_t cidx = 0;
      bool have_corner =
        corner_rotate_enabled_ && find_next_corner(robot->x, robot->y, cyaw, cdist, bend, &cidx);
      double yaw_to_corner = have_corner ? std::abs(normalize_angle(cyaw - robot->yaw)) : 0.0;
      const double exit_tol = corner_rotate_align_tol_deg_ * M_PI / 180.0;
      const double enter_tol = exit_tol + corner_rotate_hysteresis_deg_ * M_PI / 180.0;

      bool do_rotate = false;
      if (corner_lock_) {
        // 已锁定本次原地转: 目标朝向在进入时冻结(corner_lock_yaw_)，此后只认这一个朝向，
        // 不再每周期重新判定。原地转期间 dense_idx_ 可能在推进、拐角可能从扫描里消失，
        // 用"当前扫到的拐角"当退出条件会让车在没转到位时提前放手（回到摆动的老问题）。
        const double err = std::abs(normalize_angle(corner_lock_yaw_ - robot->yaw));
        if (err <= exit_tol) {
          corner_lock_ = false;                 // 转完 → 先停稳一小段再起步(并进入出弯阶段)
          begin_corner_settle();
          RCLCPP_INFO(get_logger(), "↻ 拐角停转完成: 剩余角误差 %.1f°", err * 180.0 / M_PI);
        } else if (std::chrono::steady_clock::now() >= corner_lock_deadline_) {
          corner_lock_ = false;                 // 兜底: 转太久(定位跳变/卡住)就放手，别在原地死转
          // 超时也要停稳: 否则放手瞬间底盘还带着 max_wz 的残余角速度就直接起步。
          begin_corner_settle();
          RCLCPP_WARN(get_logger(), "↻ 拐角停转超时 %.0fs，剩余角误差 %.1f°，放弃本次原地转",
                      corner_rotate_timeout_sec_, err * 180.0 / M_PI);
        } else {
          do_rotate = true;
        }
      } else if (have_corner && cdist < corner_rotate_lookahead_m_ &&
                 yaw_to_corner > enter_tol && !corner_in_cooldown(cidx)) {
        corner_lock_ = true;
        corner_lock_idx_ = cidx;
        corner_lock_yaw_ = cyaw;
        corner_lock_deadline_ = std::chrono::steady_clock::now() +
          std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double>(corner_rotate_timeout_sec_));
        do_rotate = true;
        RCLCPP_INFO(get_logger(), "↻ 拐角停转开始: 前方%.2fm 转角%.0f° 剩余%.0f°",
                    cdist, bend * 180.0 / M_PI, yaw_to_corner * 180.0 / M_PI);
      }

      if (do_rotate) {
        // 原地转的角速度目标就用锁定的朝向（含进入时的误差方向）。
        yaw_to_corner = std::abs(normalize_angle(corner_lock_yaw_ - robot->yaw));
        cyaw = corner_lock_yaw_;
        double dt = 1.0 / ctrl_hz_;
        double vx = smooth(last_cmd_.linear.x, 0.0, accel_vx_, dt);
        // 先停稳再转: 减速阶段不再转, 消除"边走边转"的弧线; 停稳后按剩余角误差原地转。
        double wz = smooth(last_cmd_.angular.z, 0.0, accel_wz_, dt);
        if (vx <= 0.002) {
          double dir = (normalize_angle(cyaw - robot->yaw) > 0.0) ? 1.0 : -1.0;
          // 越接近越慢, 保底 5% 角速度冲过起步死区(配合底盘 breakaway)
          double scale = clamp(yaw_to_corner / 0.5, 0.05, 1.0);
          double target_w = dir * max_wz_ * scale;
          wz = smooth(last_cmd_.angular.z, target_w, accel_wz_, dt);
        }
        geometry_msgs::msg::Twist cmd;
        cmd.linear.x = (vx > 0.002) ? vx : 0.0;
        cmd.angular.z = wz;
        cmd_vel_pub_->publish(cmd);
        last_cmd_ = cmd;
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 500,
          "↻ 拐角停转: 前方%.2fm 转角%.0f° 剩余%.0f° vx=%.2f ω=%.2f",
          cdist, bend * 180.0 / M_PI, yaw_to_corner * 180.0 / M_PI, vx, wz);
        log_nav(*robot, vx, wz, dist_end);
        return;
      }
    }

    // 3.6 拐角转完停稳: 底盘占空比有 ~0.5s 滞后，刚转完立刻起步会带着残余角速度起步画弧线。
    if (settle_publish_zero()) {
      log_nav(*robot, 0.0, 0.0, dist_end);
      return;
    }

    // 4. 目标速度 (终点平滑减速)
    double target_vx = compute_target_vx(dist_end);

    // RPP: 曲率限速 (急弯处降速, 防切角)
    if (controller_type_ == "rpp") {
      target_vx *= regulated_velocity_scale();
    }

    // 出弯阶段限速: 前视长、车速低 → 同样的 θe 算出的 ω 小一个量级，残余朝向误差
    // 慢慢磨平而不是甩一下再拉回来。
    if (corner_exit_) {
      target_vx = std::min(target_vx, corner_exit_vx_);
    }

    // 5. 平滑线速度
    double dt = 1.0 / ctrl_hz_;
    double vx = smooth(last_cmd_.linear.x, target_vx, accel_vx_, dt);

    // 6. 转向: Stanley 或 Pure Pursuit (rpp 用纯跟踪转向)
    double raw_wz = 0.0;
    if (controller_type_ == "stanley") {
      raw_wz = stanley_steer(*robot);
    } else {
      raw_wz = vx * pure_pursuit_curvature(*robot);
    }

    // 7. 平滑角速度 + 限幅
    double wz = smooth(last_cmd_.angular.z, raw_wz, accel_wz_, dt);
    wz = clamp(wz, -max_wz_, max_wz_);

    // 7.5 出弯阶段退出判定: 朝向误差收敛(或超时)就恢复巡航速度与正常前视。
    if (corner_exit_ &&
        ((theta_e_valid_ && std::abs(dbg_theta_e_) <= corner_exit_align_deg_ * M_PI / 180.0) ||
         std::chrono::steady_clock::now() >= corner_exit_deadline_)) {
      RCLCPP_INFO(get_logger(), "↗ 出弯完成: θe=%.1f° 恢复巡航", dbg_theta_e_ * 180.0 / M_PI);
      corner_exit_ = false;
    }

    geometry_msgs::msg::Twist cmd;
    cmd.linear.x = vx;
    cmd.angular.z = wz;
    cmd_vel_pub_->publish(cmd);
    last_cmd_ = cmd;

    // 诊断日志 (console)
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 500,
      "[%s] %s 机头=%.1f° θe=%.1f° cte=%.2fm vx=%.2f ω=%.2f 终=%.2fm %zu/%zu",
      state_name(), controller_type_.c_str(),
      robot->yaw * 180.0 / M_PI, dbg_theta_e_ * 180.0 / M_PI, dbg_cte_,
      vx, wz, dist_end, path_idx_, path_ ? path_->poses.size() : 0);

    // 导航日志 (文件, 便于离线分析)
    log_nav(*robot, vx, wz, dist_end);
  }

  // roll/pitch 只用于日志诊断（判断 yaw 漂移是否与姿态变化相关），不参与控制。
  struct Pose { double x, y, yaw; double roll{0.0}; double pitch{0.0}; };

  // ======================== 原地转向模式 ========================
  // 三相位循环。只有 path 自己的转角 (到 waypoint 时朝下一点的 bearing 偏差 >
  // in_place_skip_deg) 才停车原地转:
  //   ROTATE: 先把 vx 收干, 再原地转到「朝向下一个 waypoint」
  //   SETTLE: 只发零速, 等底盘把残余占空比放掉 (占空比一阶滞后 ~0.6s)
  //   DRIVE : 直行到 waypoint, 到点回 ROTATE
  //          直行段内的角度差 (定位漂移/上一步转的残差) 用 straight_steer_* 限速
  //          边走边转修回来 (straight_steer_enabled=false 则退回 ω≡0 + 停车重瞄)。
  // 转角为什么必须原地转: 见构造里 turn_mode_ 的说明。
  void control_in_place(const Pose& robot, double dist_end) {
    const auto& poses = path_->poses;
    const size_t last = poses.size() - 1;
    const double dt = 1.0 / ctrl_hz_;
    const auto now_tp = std::chrono::steady_clock::now();
    update_yaw_rate(robot, now_tp);

    // 选下一个目标点时离车至少这么远 (到达半径和最小前视取大)
    const double wp_span = std::max(waypoint_tolerance_, min_wp_span_);

    if (!ip_init_) {
      ip_init_ = true;
      ip_target_idx_ = 1;
      // 起跑时已经站在某些 waypoint 的到达圈里 → 直接跳过
      while (ip_target_idx_ < last && dist_to_wp(robot, ip_target_idx_) < wp_span) {
        ++ip_target_idx_;
      }
      begin_ip_rotate();
      RCLCPP_INFO(get_logger(), "↻ 原地转向模式: 首个目标 waypoint #%zu/%zu",
                  ip_target_idx_, last);
      log_event("原地转向模式开始, 首个目标 waypoint #" +
                std::to_string(ip_target_idx_));
    }
    // 路径被替换/变短时的兜底, 别越界
    if (ip_target_idx_ > last) ip_target_idx_ = last;

    // 到点 → 换下一个 waypoint (连续落在到达圈里的 waypoint 一并跳过)
    if (ip_phase_ == IpPhase::DRIVE && ip_arrived(robot, ip_target_idx_)) {
      cte_reaim_recovering_ = false;      // 到达 waypoint，恢复模式结束
      const size_t arrived = ip_target_idx_;
      size_t next = ip_target_idx_ + 1;
      while (next < last && dist_to_wp(robot, next) < wp_span) ++next;
      if (next > last) {
        // 正常走不到: 到最后一个点时 control_loop 3 的终点圈已经接管
        path_idx_ = arrived;
      } else {
        ip_target_idx_ = next;
        // 下一段和当前车头几乎同向 (缓弯/共线 waypoint) → 不停车不转向, 直接继续直行。
        // 仍然是纯直行(没有弧线), 只是省掉一次「停稳 0.6~1.4s + 原地转」;
        // 偏出来的横向误差交给下面的 in_place_max_cte_ 重瞄兜着。
        ip_line_from_idx_ = static_cast<int>(arrived);
        if (std::abs(bearing_err(robot, next)) <= in_place_skip_deg_ * M_PI / 180.0) {
          if (straight_baseline_from_path_) {
            // 基线 = 上一 waypoint → 下一 waypoint（路径段），不再跟着车走
            ip_line_x_ = poses[arrived].pose.position.x;
            ip_line_y_ = poses[arrived].pose.position.y;
          } else {
            ip_line_x_ = robot.x;
            ip_line_y_ = robot.y;
          }
          RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
            "→ waypoint #%zu 与车头共线(%.1f°), 不停车继续直行 #%zu",
            arrived, bearing_err(robot, next) * 180.0 / M_PI, next);
        } else {
          begin_ip_rotate();
          RCLCPP_INFO(get_logger(), "📍 到 waypoint #%zu → 下一目标 #%zu 原地转向",
                      arrived, ip_target_idx_);
          log_event("到 waypoint, 下一目标 #" + std::to_string(ip_target_idx_));
        }
      }
    }

    path_idx_ = ip_target_idx_;
    const double tx = poses[ip_target_idx_].pose.position.x;
    const double ty = poses[ip_target_idx_].pose.position.y;
    // 目标点几乎在脚下时，朝它的方位角被位置噪声主导（0.05m 处抖 5cm 就是几十度），
    // 原地转会满幅来回摆到超时（2026-11-24 15:29 第 6 条后实测）。近距离改用该
    // waypoint 的存储朝向（录制朝向，已在 path_cb 里和位姿同帧）。
    double target_yaw;
    if (std::hypot(tx - robot.x, ty - robot.y) >= rotate_bearing_min_dist_) {
      target_yaw = std::atan2(ty - robot.y, tx - robot.x);
    } else {
      const auto & q = poses[ip_target_idx_].pose.orientation;
      target_yaw = quat_yaw(q.x, q.y, q.z, q.w);
    }
    const double yaw_err = normalize_angle(target_yaw - robot.yaw);
    dbg_theta_e_ = yaw_err;
    dbg_cte_ = 0.0;
    dbg_ld_ = 0.0;
    dbg_lookahead_ = {tx, ty};
    theta_e_valid_ = true;

    geometry_msgs::msg::Twist cmd;
    if (ip_phase_ == IpPhase::ROTATE) {
      // 先停稳再转: vx 没归零就转, 底盘占空比滞后会把车画成一道弧 (就是这次要解决的问题)
      const double vx = smooth(last_cmd_.linear.x, 0.0, accel_vx_, dt);
      double wz = smooth(last_cmd_.angular.z, 0.0, accel_wz_, dt);
      const double tol = in_place_align_tol_deg_ * M_PI / 180.0;
      // 预判过冲: 现在松手, 底盘还会按当前角速度继续转 ~|ω|×τ。把这个余量算进判据,
      // 才不会「判到位→松手→又转过头几度→反向再转」地来回摆。
      const double coast = std::abs(yaw_rate_) * in_place_coast_tau_;
      const double remain = std::abs(yaw_err) - coast;
      if (vx <= 0.002 && remain <= tol) {
        RCLCPP_INFO(get_logger(), "↻ 原地转向完成: 剩余 %.1f° (角速度 %.2f rad/s, 预判余转 %.1f°)",
                    yaw_err * 180.0 / M_PI, yaw_rate_, coast * 180.0 / M_PI);
        log_event("原地转向完成, 剩余 " + std::to_string(yaw_err * 180.0 / M_PI) + "°");
        if (std::abs(yaw_rate_) <= in_place_settle_wz_) {
          // 本来就没转起来 (共线 waypoint / 误差已小于容差) → 没必要再等停稳
          enter_ip_drive(robot);
        } else {
          ip_phase_ = IpPhase::SETTLE;
          ip_settle_deadline_ = now_tp + sec_dur(in_place_settle_sec_);
        }
      } else if (now_tp >= ip_rotate_deadline_) {
        // 兜底: 定位跳变/被卡住时别在原地死转
        ip_phase_ = IpPhase::SETTLE;
        ip_settle_deadline_ = now_tp + sec_dur(in_place_settle_sec_);
        RCLCPP_WARN(get_logger(), "↻ 原地转向超时 %.0fs, 剩余 %.1f°, 放弃本次",
                    corner_rotate_timeout_sec_, yaw_err * 180.0 / M_PI);
        log_event("原地转向超时, 剩余 " + std::to_string(yaw_err * 180.0 / M_PI) + "°");
      } else if (vx <= 0.002) {
        const double dir = (yaw_err > 0.0) ? 1.0 : -1.0;
        // 误差小于刹车提前量后线性降速; 保底 5% 冲过起步死区 (配合底盘 breakaway)
        const double scale = clamp(std::abs(yaw_err) / std::max(in_place_brake_rad_, 1e-3),
                                   0.05, 1.0);
        wz = smooth(last_cmd_.angular.z, dir * max_wz_ * scale, accel_wz_, dt);
      }
      cmd.linear.x = vx > 0.002 ? vx : 0.0;
      cmd.angular.z = std::abs(wz) > 0.01 ? wz : 0.0;
    } else if (ip_phase_ == IpPhase::SETTLE) {
      // 全零: 等底盘把残余占空比放掉再起步 (否则起步是带着角速度出去的弧线)
      cmd.linear.x = 0.0;
      cmd.angular.z = 0.0;
      // 停稳判据 = 最短时长到了 且 实测角速度已经衰减到 in_place_settle_wz 以下;
      // 超时 2s 兜底 (角速度差分被噪声顶住时别一直等)。
      const bool quiet = std::abs(yaw_rate_) <= in_place_settle_wz_;
      if ((now_tp >= ip_settle_deadline_ && quiet) ||
          now_tp >= ip_settle_deadline_ + sec_dur(2.0)) {
        if (!quiet) {
          RCLCPP_WARN(get_logger(), "停稳等待超时, 残余角速度 %.2f rad/s 仍起步", yaw_rate_);
        }
        enter_ip_drive(robot);
      }
    } else {  // DRIVE
      // 到 waypoint 前按 accel_vx_ 匀减速刹车, 别冲着点撞过去
      const double d_rem = std::max(0.0, dist_to_wp(robot, ip_target_idx_) - waypoint_tolerance_);
      double tvx = std::min(compute_target_vx(dist_end),
                            std::sqrt(2.0 * accel_vx_ * d_rem));
      // 直行基线 = 起步点 → waypoint。航向差和横向偏差都按这条线的方向算:
      // 不能用「朝目标点的 bearing」, 那个在离点几十厘米时横向残差就主导了方位角
      // (0.05m 处抖 5cm 就是几十度), 正是之前段末大幅空转的根因。
      const double lx = tx - ip_line_x_, ly = ty - ip_line_y_;
      const double ll = std::hypot(lx, ly);
      double cte = 0.0, head_err = 0.0;
      if (ll > 1e-3) {
        cte = (lx * (robot.y - ip_line_y_) - ly * (robot.x - ip_line_x_)) / ll;
        head_err = normalize_angle(std::atan2(ly, lx) - robot.yaw);
        dbg_cte_ = cte;
      }
      double wz_target = 0.0;
      // 扣掉避让造成的转角/横移：跟踪器看到的仍是「按路径走」的世界。
      // comp_c 只允许抵消「实际测得到、且同向」的偏移：幅值最多 |cte|+slack，方向与 cte
      // 相反就直接丢掉。黄线推停后 lat_acc 永不清零，而每次重瞄/换 waypoint 都用当前位置
      // 重建 cte 基线（cte 变回 0）——不限幅的话补偿会变成消不掉的假 1 m 偏差
      // （见构造里 avoid_comp_max_residual_m 的说明）。注意不能用对称 clamp(comp, cte±slack)：
      // 那会在没有补偿（comp=0）但 cte 很大时凭空造出一个同向补偿，把正常重瞄也挡掉。
      const double comp_h = avoid_comp_enable_ ? avoid_angle_comp_.load() : 0.0;
      const double comp_c_raw = avoid_comp_enable_ ? avoid_lat_comp_.load() : 0.0;
      const bool avoid_active_now = avoid_active_.load();
      double comp_c = 0.0;

      if (!avoid_comp_lateral_enable_) {
        // 定位层已经冻结横向并持续扣 lat_offset，这里不再重复扣；只保留航向补偿 comp_h。
        comp_c = 0.0;
      } else if (avoid_comp_enable_ && avoid_measured_offset_enable_) {
        // 动态 offset（2026-12-01）：不用固定值，也不用开环 lat_acc，而是每次避让
        // episode 用实测 Δcte 记账：
        //   active 上升沿：base = 当前 offset，cte0 = 当前 cte（新 episode 重新取参考）
        //   active 期间 + 之后 hold_sec：offset = base + (cte − cte0)
        //   hold 结束：冻结（换路径/人工绕行时清零）
        // 控制用 cte − offset：避让造成的横移被导航“忽略”，但定位/RViz 仍是真实位姿。
        if (avoid_active_now && !avoid_measured_offset_active_prev_) {
          avoid_measured_offset_base_ = avoid_measured_offset_;
          avoid_measured_offset_cte0_ = cte;
          avoid_measured_offset_measuring_ = true;
          avoid_measured_offset_seeded_ = true;
        }
        if (avoid_active_now) {
          avoid_measured_offset_last_active_ = now_tp;
        }
        if (avoid_measured_offset_measuring_) {
          const double since_active =
            std::chrono::duration<double>(now_tp - avoid_measured_offset_last_active_).count();
          const bool keep_measuring =
            avoid_active_now || since_active <= avoid_measured_offset_hold_sec_;
          if (keep_measuring) {
            double v = avoid_measured_offset_base_ + (cte - avoid_measured_offset_cte0_);
            v = std::clamp(v, -avoid_measured_offset_max_m_, avoid_measured_offset_max_m_);
            avoid_measured_offset_ = v;
          } else {
            avoid_measured_offset_measuring_ = false;
          }
        }
        avoid_measured_offset_active_prev_ = avoid_active_now;
        comp_c = avoid_measured_offset_seeded_ ? avoid_measured_offset_ : 0.0;
      } else {
        comp_c = comp_c_raw;
        if (avoid_comp_enable_) {
          // legacy 方案一：lat_acc + 实测对账 + 残差限幅（保留作对照）。
          const bool active_now = avoid_active_now;
          if (active_now != avoid_active_prev_) {
            if (active_now) {
              avoid_cte0_ = cte;
              avoid_comp_raw0_ = comp_c_raw;
            } else {
              avoid_meas_correction_ +=
                (cte - avoid_cte0_) - (comp_c_raw - avoid_comp_raw0_);
            }
            avoid_active_prev_ = active_now;
          }
          comp_c += avoid_meas_correction_;
          if (active_now) {
            comp_c += (cte - avoid_cte0_) - (comp_c_raw - avoid_comp_raw0_);
          }
        }
        if (avoid_comp_max_residual_m_ > 0.0) {
          const double cap = std::abs(cte) + avoid_comp_max_residual_m_;
          if (std::abs(comp_c) > cap) {
            comp_c = (comp_c >= 0.0 ? cap : -cap);
          }
          if (comp_c * cte < 0.0) {
            comp_c = 0.0;   // 方向相反 = 过时/错误补偿，别让它把车往反方向带
          }
        }
      }
      if (avoid_offset_pub_) {
        std_msgs::msg::Float32MultiArray off_msg;
        off_msg.data = {
          static_cast<float>(comp_c),
          static_cast<float>(cte - comp_c),
          static_cast<float>(avoid_active_now ? 1.0 : 0.0)};
        avoid_offset_pub_->publish(off_msg);
      }
      if (straight_steer_enabled_) {
        const double cte_eff = std::abs(cte - comp_c);
        const bool cooling = (std::chrono::duration<double>(now_tp - last_cte_reaim_tp_).count()
                              < cte_reaim_cooldown_sec_);
        if (cte_eff > straight_steer_max_cte_ && !cooling) {
          // 偏得太多, 边走边转兜不回来 (车宽量级) → 停车重瞄，并进入恢复模式
          last_cte_reaim_tp_ = now_tp;
          cte_reaim_recovering_ = true;
          begin_ip_rotate();
          RCLCPP_WARN(get_logger(), "↺ 直行偏离 cte=%.2fm 有效=%.2fm > %.2fm, 停车重瞄 waypoint #%zu",
                      cte, cte_eff, straight_steer_max_cte_, ip_target_idx_);
          log_event("直行偏离 " + std::to_string(cte) + "m, 停车重瞄");
        } else {
          // 边走边转: wz = k_θ·航向差 − k_cte·cte (cte>0 = 车在基线左侧, 要往右修)。
          // 有偏差时限速, 偏得越多开得越慢 —— 底盘带速转向滞后 0.6s, 慢才不画弧。
          const double h = deadband(head_err + comp_h,
                                    straight_steer_dead_deg_ * M_PI / 180.0);
          const double c = deadband(cte - comp_c, straight_steer_dead_m_);
          wz_target = clamp(straight_steer_k_theta_ * h - straight_steer_k_cte_ * c,
                            -straight_steer_max_wz_, straight_steer_max_wz_);
          if (std::abs(h) > 1e-9 || std::abs(c) > 1e-9) {
            // 偏得越多开得越慢: 修正量满格时压到 straight_steer_vx, 只是抹平 1~2° 的
            // 小修不掉速 (否则整段路都在 0.1m/s 爬)。
            const double r = std::abs(wz_target) / std::max(straight_steer_max_wz_, 1e-3);
            tvx = std::min(tvx, straight_steer_vx_ +
                     (max_vx_ - straight_steer_vx_) * (1.0 - r) * (1.0 - r));
          }
        }
      } else if (std::abs(cte) > in_place_max_cte_) {
        // 老行为: 直行不做任何转向 (只把残余角速度放掉), 横向偏出基线就停车重瞄。
        // 直行时车头不控, 定位漂移 + 转向残余误差会以 sin(误差)×距离 的速度放大。
        begin_ip_rotate();
        RCLCPP_INFO(get_logger(), "↺ 直行偏离 %.2fm > %.2fm, 停车重瞄 waypoint #%zu",
                    cte, in_place_max_cte_, ip_target_idx_);
        log_event("直行偏离 " + std::to_string(cte) + "m, 停车重瞄");
      }
      const double vx = smooth(last_cmd_.linear.x, tvx, accel_vx_, dt);
      const double wz = smooth(last_cmd_.angular.z, wz_target, accel_wz_, dt);
      cmd.linear.x = vx > 0.002 ? vx : 0.0;
      cmd.angular.z = std::abs(wz) > 0.01 ? wz : 0.0;
    }

    cmd_vel_pub_->publish(cmd);
    last_cmd_ = cmd;

    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 500,
      "[%s] in_place/%s 机头=%.1f° θe=%.1f° cte=%.2fm vx=%.2f ω=%.2f 终=%.2fm %zu/%zu",
      state_name(), ip_phase_name(), robot.yaw * 180.0 / M_PI,
      yaw_err * 180.0 / M_PI, dbg_cte_, cmd.linear.x, cmd.angular.z,
      dist_end, ip_target_idx_, poses.size());
    if (straight_steer_enabled_ && ip_phase_ == IpPhase::DRIVE &&
        std::abs(cmd.angular.z) > 1e-3) {
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
        "   ↪ 边走边转纠偏: cte=%.3fm 限速 vx=%.2f ω=%.2f rad/s",
        dbg_cte_, cmd.linear.x, cmd.angular.z);
    }

    log_nav(robot, cmd.linear.x, cmd.angular.z, dist_end);
  }

  // 进入直行相位: 记下直线基线 (横向偏差按「这条线的起点 → waypoint」算)。
  void enter_ip_drive(const Pose& robot) {
    ip_phase_ = IpPhase::DRIVE;
    // 新的直行 leg：cte 基线要重建，避让段起点作废（累计的实测修正保留）
    avoid_active_prev_ = false;
    avoid_cte0_ = 0.0;
    // 动态 offset：cte 基线重建后不能跨基线继续算 Δcte；先冻结，下一次 active 重新取 cte0。
    // 已经累计的 offset 保留（它是 map 系真实横移）。
    avoid_measured_offset_measuring_ = false;
    avoid_measured_offset_active_prev_ = false;
    if (cte_reaim_recovering_) {
      // 重瞄恢复：先朝 waypoint 收敛，把横向偏差吃掉，到点后再换回路径基线
      ip_line_x_ = robot.x;
      ip_line_y_ = robot.y;
    } else if (straight_baseline_from_path_ && ip_line_from_idx_ >= 0 &&
        path_ && static_cast<size_t>(ip_line_from_idx_) < path_->poses.size())
    {
      ip_line_x_ = path_->poses[static_cast<size_t>(ip_line_from_idx_)].pose.position.x;
      ip_line_y_ = path_->poses[static_cast<size_t>(ip_line_from_idx_)].pose.position.y;
    } else {
      ip_line_x_ = robot.x;
      ip_line_y_ = robot.y;
    }
    RCLCPP_INFO(get_logger(), "▶ 直行到 waypoint #%zu (%.2fm) 机头=%.1f°",
                ip_target_idx_, dist_to_wp(robot, ip_target_idx_),
                robot.yaw * 180.0 / M_PI);
  }

  // 实测 yaw 角速度: 相邻两轮 TF 位姿差分 + 一阶低通。TF 与控制环同频时可能拿到同一帧
  // (差分=0), 低通把这种毛刺摊掉。
  void update_yaw_rate(const Pose& robot, std::chrono::steady_clock::time_point now_tp) {
    if (ip_have_prev_) {
      const double dts = std::chrono::duration<double>(now_tp - ip_prev_tp_).count();
      if (dts > 1e-3 && dts < 0.5) {
        const double w_meas = normalize_angle(robot.yaw - ip_prev_yaw_) / dts;
        yaw_rate_ = 0.7 * yaw_rate_ + 0.3 * w_meas;
      }
    }
    ip_prev_yaw_ = robot.yaw;
    ip_prev_tp_ = now_tp;
    ip_have_prev_ = true;
  }

  // 路径指纹 (waypoint 数 + 首尾坐标, 1mm 精度): 用来识别 path_loader 的 1Hz 重发。
  // 注意用收到的原始消息算, 不能用去抖动后的 path_->poses (点数会变)。
  std::string path_sig(const nav_msgs::msg::Path& m) {
    if (m.poses.size() < 2) return "";
    const auto& a = m.poses.front().pose.position;
    const auto& b = m.poses.back().pose.position;
    char buf[128];
    std::snprintf(buf, sizeof(buf), "%zu:%.3f,%.3f:%.3f,%.3f",
                  m.poses.size(), a.x, a.y, b.x, b.y);
    return buf;
  }

  // 暂停→人工绕行→恢复：把目标前移到当前位置前方最近的点，跳过被绕过的 waypoint。
  // 只从当前进度往后搜（不回头），所以被人工绕过（车已经开到它们前面）的点不会再被跟踪。
  void resync_after_pause(const Pose& robot) {
    if (!path_ || path_->poses.size() < 2) return;
    const auto& poses = path_->poses;
    const size_t last = poses.size() - 1;
    const double wp_span = std::max(waypoint_tolerance_, min_wp_span_);
    size_t from = (turn_mode_ == "in_place") ? ip_target_idx_ : path_idx_;
    if (from > last) from = last;

    size_t best = from;
    double bd = 1e18;
    for (size_t i = from; i <= last; ++i) {
      const double d = std::hypot(poses[i].pose.position.x - robot.x,
                                  poses[i].pose.position.y - robot.y);
      if (d < bd) { bd = d; best = i; }
    }
    if (bd > resume_resync_max_dist_m_) {
      RCLCPP_WARN(get_logger(),
                  "resume 重同步放弃: 最近 waypoint #%zu 距车 %.1fm > %.1fm",
                  best, bd, resume_resync_max_dist_m_);
      log_event("resume 重同步放弃: 最近 waypoint 距车 " + std::to_string(bd) + "m");
      return;
    }
    const size_t old_target = (turn_mode_ == "in_place") ? ip_target_idx_ : path_idx_;

    if (turn_mode_ == "in_place") {
      // 落在到达圈里的点一并跳过（和 begin 时的初始化规则一致）
      size_t k = best;
      while (k < last && dist_to_wp(robot, k) < wp_span) ++k;
      ip_init_ = true;              // 已初始化：别再走「从 #1 开始」的初始化分支
      ip_target_idx_ = k;
      ip_line_from_idx_ = (k > 0) ? static_cast<int>(k - 1) : -1;
      cte_reaim_recovering_ = false;
      ip_have_prev_ = false;
      yaw_rate_ = 0.0;
      // 人工绕行后旧的横向对账作废（车是被手动搬动的，不是避让造成的）
      avoid_meas_correction_ = 0.0;
      avoid_active_prev_ = false;
      avoid_cte0_ = 0.0;
      avoid_measured_offset_ = 0.0;
      avoid_measured_offset_base_ = 0.0;
      avoid_measured_offset_cte0_ = 0.0;
      avoid_measured_offset_seeded_ = false;
      avoid_measured_offset_measuring_ = false;
      avoid_measured_offset_active_prev_ = false;
      path_idx_ = k;
      begin_ip_rotate();
      RCLCPP_INFO(get_logger(),
                  "resume 路径重同步: 跳过 #%zu..#%zu, 新目标 #%zu/%zu (最近点距 %.1fm)",
                  old_target, (best > old_target ? best - 1 : old_target), k, last, bd);
      log_event("resume 路径重同步: 跳过 #" + std::to_string(old_target) + "..#" +
                std::to_string(best > old_target ? best - 1 : old_target) +
                ", 新目标 #" + std::to_string(k) + " 距 " + std::to_string(bd) + "m");
    } else {
      // 其他控制器：稀疏 + 密集索引都前移到离车最近的点（只向前）
      path_idx_ = best;
      if (!dense_path_.empty()) {
        size_t i0 = 0;
        while (i0 < dense_wp_.size() && dense_wp_[i0] < best) ++i0;
        if (i0 >= dense_path_.size()) i0 = dense_path_.size() - 1;   // best==last 的兜底
        size_t bi = i0;
        double bd2 = 1e18;
        for (size_t i = i0; i < dense_path_.size(); ++i) {
          const double dx = robot.x - dense_path_[i][0];
          const double dy = robot.y - dense_path_[i][1];
          const double d2 = dx * dx + dy * dy;
          if (d2 < bd2) { bd2 = d2; bi = i; }
        }
        dense_idx_ = bi;
      }
      RCLCPP_INFO(get_logger(), "resume 路径重同步: 稀疏 #%zu→#%zu (最近距 %.1fm)",
                  old_target, path_idx_, bd);
      log_event("resume 路径重同步: 稀疏 #" + std::to_string(old_target) + "→#" +
                std::to_string(path_idx_) + " 距 " + std::to_string(bd) + "m");
    }
  }

  void reset_ip_state() {
    ip_init_ = false;
    ip_line_from_idx_ = -1;
    ip_phase_ = IpPhase::ROTATE;
    ip_target_idx_ = 1;
    ip_have_prev_ = false;
    yaw_rate_ = 0.0;
    goal_fine_since_valid_ = false;
    goal_capture_active_ = false;
    goal_turn_logged_ = false;
  }

  void begin_ip_rotate() {
    ip_phase_ = IpPhase::ROTATE;
    ip_rotate_deadline_ = std::chrono::steady_clock::now() + sec_dur(corner_rotate_timeout_sec_);
  }

  static std::chrono::steady_clock::duration sec_dur(double s) {
    return std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(s));
  }

  double bearing_err(const Pose& r, size_t idx) {
    const auto& p = path_->poses[idx].pose.position;
    return normalize_angle(std::atan2(p.y - r.y, p.x - r.x) - r.yaw);
  }

  double dist_to_wp(const Pose& r, size_t idx) {
    const auto& p = path_->poses[idx].pose.position;
    return std::hypot(p.x - r.x, p.y - r.y);
  }

  // 到达中间 waypoint 的判定: 进到达圈, 或沿「上一 waypoint → 本 waypoint」方向越过端点
  // 且横向偏差不大。只看到达圈的话, 定位稍有偏移车就会绕着点打转。
  // 终点"越过"判据：沿最后一段方向越过终点 0.10 m（不看横向，只留合理性兜底）。
  bool passed_last(const Pose& r) const {
    if (!path_ || path_->poses.size() < 2) return false;
    const auto& b = path_->poses.back().pose.position;
    const auto& a = path_->poses[path_->poses.size() - 2].pose.position;
    const double sx = b.x - a.x, sy = b.y - a.y;
    const double sl = std::hypot(sx, sy);
    if (sl < 1e-3) return false;
    const double proj = ((r.x - b.x) * sx + (r.y - b.y) * sy) / sl;
    const double lateral = (-(r.y - b.y) * sx + (r.x - b.x) * sy) / sl;
    if (proj <= 0.10) return false;
    if (arrive_lateral_sanity_m_ <= 0.0) return true;
    return std::abs(lateral) < arrive_lateral_sanity_m_;
  }

  // 到达判定：进圈(waypoint_tolerance) 或 沿路径方向越过端点 0.10 m。
  // 越过端点这一支**不再受横向偏差影响**（2026-11-26，见 arrive_lateral_sanity_m 注释），
  // 只保留一个很松的合理性兜底，防止定位整体跑飞时"沿某方向越过"就误判到达。
  bool ip_arrived(const Pose& r, size_t idx) {
    if (dist_to_wp(r, idx) < waypoint_tolerance_) return true;
    if (!path_ || idx == 0 || idx >= path_->poses.size()) return false;
    const auto& a = path_->poses[idx - 1].pose.position;
    const auto& b = path_->poses[idx].pose.position;
    const double sx = b.x - a.x, sy = b.y - a.y;
    const double sl = std::hypot(sx, sy);
    if (sl < 1e-3) return false;
    const double proj = ((r.x - b.x) * sx + (r.y - b.y) * sy) / sl;   // >0 = 已越过端点
    const double lateral = (-(r.y - b.y) * sx + (r.x - b.x) * sy) / sl;
    if (proj <= 0.10) return false;
    if (arrive_lateral_sanity_m_ <= 0.0) return true;     // 纯沿进度判定
    return std::abs(lateral) < arrive_lateral_sanity_m_;
  }

  const char* ip_phase_name() {
    switch (ip_phase_) {
      case IpPhase::ROTATE: return "原地转";
      case IpPhase::SETTLE: return "停稳";
      case IpPhase::DRIVE:  return "直行";
      default:              return "?";
    }
  }

  // ======================== TF ========================
  std::optional<Pose> get_pose() {
    try {
      auto t = tf_buffer_->lookupTransform(
          global_frame_, robot_frame_, tf2::TimePointZero, tf2::durationFromSec(0.3));
      Pose p;
      p.x = t.transform.translation.x;
      p.y = t.transform.translation.y;
      p.yaw = quat_yaw(t.transform.rotation.x, t.transform.rotation.y,
                       t.transform.rotation.z, t.transform.rotation.w);
      // 扣掉雷达/IMU 相对底盘的固定安装偏置，之后所有控制/日志都按「底盘航向」算。
      p.yaw = normalize_angle(p.yaw - pose_yaw_offset_rad_);
      // 姿态只写日志：用来把「yaw 漂移大的段」和「roll/pitch 有变化的段」对上，
      // 判断漂移到底是不是姿态耦合引起的。
      const double qx = t.transform.rotation.x, qy = t.transform.rotation.y;
      const double qz = t.transform.rotation.z, qw = t.transform.rotation.w;
      const double sinr = 2.0 * (qw * qx + qy * qz);
      const double cosr = 1.0 - 2.0 * (qx * qx + qy * qy);
      p.roll = std::atan2(sinr, cosr);
      const double sinp = std::clamp(2.0 * (qw * qy - qz * qx), -1.0, 1.0);
      p.pitch = std::asin(sinp);
      return p;
    } catch (const tf2::TransformException&) { return std::nullopt; }
  }

  // ======================== 路径搜索 ========================
  size_t find_closest(double rx, double ry, size_t start) {
    if (!path_) return start;
    const auto& poses = path_->poses;
    size_t best = start;
    double best_d2 = 1e18;
    size_t end = std::min(poses.size(), start + 3);  // 每次至多前进2点, 防止跳过途经点
    for (size_t i = start; i < end; ++i) {
      double dx = rx - poses[i].pose.position.x;
      double dy = ry - poses[i].pose.position.y;
      double d2 = dx * dx + dy * dy;
      if (d2 < best_d2) { best_d2 = d2; best = i; }
    }
    return best;
  }

  std::optional<Vec2d> find_lookahead(double rx, double ry, double Ld, size_t start) {
    if (!path_) return std::nullopt;
    const auto& poses = path_->poses;
    for (size_t i = start; i < poses.size(); ++i) {
      double dx = poses[i].pose.position.x - rx;
      double dy = poses[i].pose.position.y - ry;
      if (std::hypot(dx, dy) >= Ld)
        return Vec2d{poses[i].pose.position.x, poses[i].pose.position.y};
    }
    const auto& last = poses.back().pose.position;
    return Vec2d{last.x, last.y};
  }

  double dist_to_last(double rx, double ry) {
    if (!path_) return 1e9;
    const auto& p = path_->poses.back().pose.position;
    return std::hypot(p.x - rx, p.y - ry);
  }

  double yaw_error_to_last(const Pose& r) {
    if (!path_) return 0.0;
    const auto& q = path_->poses.back().pose.orientation;
    double ty = quat_yaw(q.x, q.y, q.z, q.w);
    return normalize_angle(ty - r.yaw);
  }

  // 估算路径局部曲率 → 返回 Ld 缩放因子 [0.35, 1.0]
  // 直道=1.0, 急弯=0.35 (Ld 缩到 ~0.18m 咬紧弯道)
  double curvature_scale(size_t idx) {
    if (!path_ || path_->poses.size() < 3) return 1.0;
    const auto& poses = path_->poses;
    size_t i0 = idx > 0 ? idx - 1 : 0;
    size_t i1 = idx;
    size_t i2 = std::min(idx + 1, poses.size() - 1);
    if (i1 == i2) i1 = i0 > 0 ? i0 : 0;
    double x0 = poses[i0].pose.position.x, y0 = poses[i0].pose.position.y;
    double x1 = poses[i1].pose.position.x, y1 = poses[i1].pose.position.y;
    double x2 = poses[i2].pose.position.x, y2 = poses[i2].pose.position.y;
    // 两段方向向量的夹角
    double a1 = std::atan2(y1 - y0, x1 - x0);
    double a2 = std::atan2(y2 - y1, x2 - x1);
    double bend = std::abs(normalize_angle(a2 - a1));  // rad, [0, π]
    // bend 0→scale 1.0, bend π/2→scale 0.35, 线性插值
    constexpr double kMaxBend = M_PI / 2.0;  // 90°=最大缩放
    double ratio = std::min(bend / kMaxBend, 1.0);
    return 1.0 - 0.65 * ratio;  // [0.35, 1.0]
  }

  // 密集路径前向搜索: 在 [start, start+win] 内找最近点 (限制前跳, 防跳过途经点)
  size_t find_closest_dense(double rx, double ry, size_t start) {
    if (dense_path_.empty()) return 0;
    size_t best = start;
    double best_d2 = 1e18;
    size_t end = std::min(dense_path_.size(), start + 10);  // 0.05m×10 = 0.5m 前向窗口
    for (size_t i = start; i < end; ++i) {
      double dx = rx - dense_path_[i][0];
      double dy = ry - dense_path_[i][1];
      double d2 = dx * dx + dy * dy;
      if (d2 < best_d2) { best_d2 = d2; best = i; }
    }
    return best;
  }

  // 密集路径上找前视点: 从 start 向后找第一个距离 >= Ld 的点.
  // 相比稀疏 find_lookahead, 密集路径点间距 0.05m, 2 点路径也能平滑前视,
  // 不会因"机器人离起点超过 Ld"而把前视点跳回起点 (导致原地打转).
  std::optional<Vec2d> find_lookahead_dense(double rx, double ry, double Ld, size_t start) {
    if (dense_path_.empty()) return std::nullopt;
    for (size_t i = start; i < dense_path_.size(); ++i) {
      double dx = dense_path_[i][0] - rx;
      double dy = dense_path_[i][1] - ry;
      if (std::hypot(dx, dy) >= Ld)
        return Vec2d{dense_path_[i][0], dense_path_[i][1]};
    }
    return Vec2d{dense_path_.back()[0], dense_path_.back()[1]};
  }

  // 目标线速度: 以 accel_vx_ 匀减速, 正好在目标圈边缘减到 0
  double compute_target_vx(double dist_end) {
    double d = std::max(0.0, dist_end - goal_tol_xy_);   // 到目标圈的剩余距离
    return std::min(max_vx_, std::sqrt(2.0 * accel_vx_ * d));
  }

  // Pure Pursuit: 返回曲率 curv, 由调用方乘以 vx 得角速度
  double pure_pursuit_curvature(const Pose& robot) {
    double curv_scale = curvature_scale(path_idx_);
    double Ld = clamp((la_base_ + la_kv_ * std::abs(last_cmd_.linear.x)) * curv_scale,
                      la_min_, la_max_);
    // 前视点优先用密集路径 (2 点路径也能平滑前视, 避免前视点跳回起点导致原地打转)
    std::optional<Vec2d> tgt;
    if (!dense_path_.empty()) {
      dense_idx_ = find_closest_dense(robot.x, robot.y, dense_idx_);
      // 拐角前收短前视: 前方检测到急弯时, 前视点别越过拐角, 让车直着开到拐角前,
      // 由拐角停转分支接手做原地转, 避免纯跟踪提前画弧切角。
      if (corner_rotate_enabled_ && !corner_exit_) {
        double cyaw = 0.0, cdist = 1e9, bend = 0.0;
        if (find_next_corner(robot.x, robot.y, cyaw, cdist, bend) && cdist < Ld) {
          // 下限原来硬编码 0.15：Ld 越短纯跟踪增益越高(κ=2sinθe/Ld)，θe 30° 时 κ≈6.7
          // 会把车直接顶到最大角速度往反方向掰 —— 拐角停转后"回摆"的主因之一。
          Ld = std::max(corner_lookahead_min_, cdist - 0.10);
        }
      }
      tgt = find_lookahead_dense(robot.x, robot.y, Ld, dense_idx_);
    } else {
      tgt = find_lookahead(robot.x, robot.y, Ld, path_idx_);
    }
    if (!tgt) { dbg_theta_e_ = 0.0; dbg_cte_ = 0.0; dbg_ld_ = 0.0; return 0.0; }
    double dx = tgt->x - robot.x, dy = tgt->y - robot.y;
    double alpha = normalize_angle(std::atan2(dy, dx) - robot.yaw);
    dbg_theta_e_ = alpha;
    theta_e_valid_ = true;   // 本轮真的算过 θe (出弯判定用, 见 control_loop 7.5)
    dbg_cte_ = 0.0;
    dbg_ld_ = Ld;
    dbg_lookahead_ = {tgt->x, tgt->y};
    return 2.0 * std::sin(alpha) / std::max(Ld, 0.01);
  }

  // Stanley: 朝向误差 + 横向误差修正, 直接返回角速度目标 wz
  double stanley_steer(const Pose& robot) {
    if (dense_path_.empty()) { dbg_theta_e_ = 0.0; dbg_cte_ = 0.0; return 0.0; }
    dense_idx_ = find_closest_dense(robot.x, robot.y, dense_idx_);
    const auto& p = dense_path_[dense_idx_];
    double path_yaw = p[2];

    double theta_e = normalize_angle(path_yaw - robot.yaw);       // 朝向误差
    double dx = robot.x - p[0], dy = robot.y - p[1];
    double cte = std::cos(path_yaw) * dy - std::sin(path_yaw) * dx;  // 横向误差 (+ = 左偏)

    dbg_theta_e_ = theta_e;
    dbg_cte_ = cte;
    dbg_ld_ = 0.0;                        // Stanley 无前视点
    dbg_lookahead_ = {p[0], p[1]};        // 用最近路径点近似

    // steer = theta_e - atan(k_cte * cte / |v|)
    double steer = theta_e - std::atan2(k_cte_ * cte,
                                        std::max(std::abs(last_cmd_.linear.x), 0.1));
    return k_steer_ * steer;
  }

  // 三点 Menger 曲率 → 局部转弯半径 (米), 直线/退化返回大值。
  // 关键: 用密集路径 (interp_step_ 间距) 而非稀疏 waypoint 估曲率。
  //   90° 拐角只占 1 个 waypoint, 稀疏三点 Menger 会把它读成 ~0.7m 的大半径,
  //   导致 RPP 判定"不算急弯"、不降速, 满速冲进弯然后 pure pursuit 甩尾。
  //   密集路径 (0.05m) 能读出真实的小半径, 从而在急弯前真正降到 regulated_min_speed。
  // 窗口 ±0.3m、中心前视 0.3m: 拐角进入前 ~0.6m 就开始降速。
  double estimate_radius() {
    if (dense_path_.size() < 3) return 1e9;
    const size_t win = std::max<size_t>(1, static_cast<size_t>(0.3 / interp_step_));  // 0.3m
    size_t i1 = std::min(dense_idx_ + win, dense_path_.size() - 1);   // 中心前视 win
    size_t i0 = (i1 > win) ? i1 - win : 0;
    size_t i2 = std::min(i1 + win, dense_path_.size() - 1);
    double x0 = dense_path_[i0][0], y0 = dense_path_[i0][1];
    double x1 = dense_path_[i1][0], y1 = dense_path_[i1][1];
    double x2 = dense_path_[i2][0], y2 = dense_path_[i2][1];
    double a = std::hypot(x1 - x0, y1 - y0);
    double b = std::hypot(x2 - x1, y2 - y1);
    double c = std::hypot(x2 - x0, y2 - y0);
    double cross2 = std::abs((x1 - x0) * (y2 - y0) - (y1 - y0) * (x2 - x0));  // 2×面积
    if (cross2 < 1e-9 || a < 1e-6 || b < 1e-6 || c < 1e-6) return 1e9;
    double kappa = 2.0 * cross2 / (a * b * c);  // Menger 曲率 = 1/半径
    return 1.0 / std::max(kappa, 1e-6);
  }

  // 找前方最近的拐角: 在密集路径上从 dense_idx_ 向前扫, 相邻段朝向变化 > corner_rotate_deg_
  // 即视为拐角。返回 true 时 out_yaw=拐角后段朝向, out_dist=拐角到机器人距离, out_bend=转角(rad)。
  bool find_next_corner(double rx, double ry, double & out_yaw, double & out_dist, double & out_bend,
                        size_t * out_dense_idx = nullptr) {
    if (dense_path_.size() < 3) return false;
    const double thr = corner_rotate_deg_ * M_PI / 180.0;
    for (size_t i = dense_idx_; i + 2 < dense_path_.size(); ++i) {
      double x0 = dense_path_[i][0],     y0 = dense_path_[i][1];
      double x1 = dense_path_[i + 1][0], y1 = dense_path_[i + 1][1];
      double x2 = dense_path_[i + 2][0], y2 = dense_path_[i + 2][1];
      double seg1 = std::atan2(y1 - y0, x1 - x0);
      double seg2 = std::atan2(y2 - y1, x2 - x1);
      double bend = std::abs(normalize_angle(seg2 - seg1));
      if (bend > thr) {
        // 拐角后朝向: 用「从拐角点沿密集路径再前进 corner_exit_baseline_ 米」的方向。
        // 短基线(相邻两点)会把原地转/拖动录出来的小折角方向当真, 录制 waypoint 的 yaw
        // 又可能是转身「之前」的朝向 —— 两者单独用都在某条路径上翻过车, 所以按路径几何
        // 取一段长基线, 只有剩余路径太短(终点前)才回退到旧逻辑。
        out_yaw = seg2;
        if (!corner_exit_dir(i, out_yaw)) {
          // 回退: 原地转向型停靠点录制时位置会反方向漂移, 几何 seg2 读到的其实是那段
          // 漂移方向(可与真实朝向差 ~180°), 此时用稀疏 waypoint yaw 更接近示教车头朝向。
          if (i + 2 < dense_wp_.size() && path_ && dense_wp_[i + 2] < path_->poses.size()) {
            const auto& q = path_->poses[dense_wp_[i + 2]].pose.orientation;
            out_yaw = quat_yaw(q.x, q.y, q.z, q.w);
          }
        }
        out_dist = std::hypot(x1 - rx, y1 - ry);
        out_bend = bend;
        if (out_dense_idx) *out_dense_idx = i;   // 拐角在密集路径上的索引(用于锁定同一个拐角)
        return true;
      }
    }
    return false;
  }

  // 拐角出口朝向（长基线）: 从拐角点 (corner_i+1) 沿密集路径累计前进 corner_exit_baseline_
  // 米, 取「拐角点 → 该点」的方向。返回 false = 拐角后剩余路径太短(<0.25m, 通常是终点前),
  // 方向不可信, 由调用方回退。
  bool corner_exit_dir(size_t corner_i, double & out_yaw) {
    if (corner_i + 1 >= dense_path_.size()) return false;
    const double bx = dense_path_[corner_i + 1][0], by = dense_path_[corner_i + 1][1];
    double acc = 0.0;
    size_t j = corner_i + 2;
    for (; j < dense_path_.size(); ++j) {
      acc += std::hypot(dense_path_[j][0] - dense_path_[j - 1][0],
                        dense_path_[j][1] - dense_path_[j - 1][1]);
      if (acc >= corner_exit_baseline_) break;
    }
    if (j >= dense_path_.size()) j = dense_path_.size() - 1;
    const double dx = dense_path_[j][0] - bx, dy = dense_path_[j][1] - by;
    if (std::hypot(dx, dy) < 0.25) return false;
    out_yaw = std::atan2(dy, dx);
    return true;
  }

  // 同一个拐角刚转完的冷却判定。目标朝向选对后出弯残余误差也会有几度, 加上底盘 ~0.5s
  // 滞后, 可能又越过重新进入门限(align_tol+滞回)造成「锁→反着转→再锁」的极限环
  // (实测 16:25 那轮 17s 内同一个拐角锁了 4 次)。冷却期内交给纯跟踪自己扭。
  // 索引允许 ±2 漂移: 原地转期间 dense_idx_ 在推进, 同一拐角可能被扫到相邻索引。
  bool corner_in_cooldown(size_t cidx) {
    if (!corner_done_valid_) return false;
    if (std::chrono::steady_clock::now() >= corner_done_deadline_) return false;
    return cidx >= corner_done_idx_ && cidx <= corner_done_idx_ + 2;
  }

  // RPP 曲率限速: 半径 < regulated_min_radius 时线性降到 regulated_min_speed
  double regulated_velocity_scale() {
    double r = estimate_radius();
    double min_ratio = regulated_min_speed_ / std::max(max_vx_, 0.01);
    if (r >= regulated_min_radius_) return 1.0;
    double t = std::max(0.0, std::min(1.0, r / regulated_min_radius_));
    return min_ratio + (1.0 - min_ratio) * t;
  }

  // ======================== 速度 ========================
  double smooth(double cur, double tgt, double acc, double dt) {
    double d = tgt - cur;
    double m = acc * dt;
    if (d > m) return cur + m;
    if (d < -m) return cur - m;
    return tgt;
  }

  const char* state_name() {
    switch (state_) {
      case State::IDLE:     return "待机";
      case State::FOLLOWING:return "跟踪中";
      case State::PAUSED:   return "已暂停";
      case State::OBSTACLE: return "避障";
      case State::FINISHED: return "已完成";
      default:              return "未知";
    }
  }

  // 状态短码 (日志 CSV 用 ASCII, 便于 grep/脚本解析)
  const char* state_code() {
    switch (state_) {
      case State::IDLE:     return "IDLE";
      case State::FOLLOWING:return "FOLLOW";
      case State::PAUSED:   return "PAUSED";
      case State::OBSTACLE: return "OBSTACLE";
      case State::FINISHED: return "FINISHED";
      default:              return "?";
    }
  }

  void publish_stop() {
    geometry_msgs::msg::Twist cmd;
    cmd_vel_pub_->publish(cmd);
    last_cmd_ = cmd;
    start_stop_hold();
  }

  // 原地转/停稳期间推进"当前最近密集路径点"。纯跟踪不跑的时候它不更新，转完交回纯跟踪时
  // 拐角检测和前视都可能还落在拐角之前 —— 这是"原地转完往反方向摆"的根因（见 control_loop 3.5）。
  void advance_dense_idx(const Pose & robot) {
    if (dense_path_.empty()) return;
    const size_t before = dense_idx_;
    dense_idx_ = find_closest_dense(robot.x, robot.y, dense_idx_);
    if (dense_idx_ != before) {
      RCLCPP_DEBUG(get_logger(), "密集路径索引 %zu → %zu", before, dense_idx_);
    }
  }

  // 拐角转完的停稳窗口：这段时间只发零速，让底盘把残余占空比放掉（10 帧平滑 ≈0.5s）。
  // 同时进入「出弯阶段」：停稳结束后的第一时间前视仍被拐角夹到 0.35m、朝向误差还有十几度，
  // 直接按巡航速度跑会把车甩向反方向（见构造里 corner_exit_vx_ 的说明）。
  void begin_corner_settle() {
    arm_corner_exit();
    // 冷却窗口: 本次转到的这个拐角在 corner_relock_cooldown_ 秒内不再触发原地转。
    corner_done_idx_ = corner_lock_idx_;
    corner_done_valid_ = true;
    corner_done_deadline_ = std::chrono::steady_clock::now() +
                            std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                              std::chrono::duration<double>(corner_relock_cooldown_));
    if (corner_settle_sec_ <= 0.0) return;
    settle_deadline_ = std::chrono::steady_clock::now() +
                       std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                         std::chrono::duration<double>(corner_settle_sec_));
    settle_active_ = true;
  }

  // 出弯阶段: 长前视(不夹拐角) + 限速，直到 |θe| 收敛或超时。
  void arm_corner_exit() {
    if (corner_exit_sec_ <= 0.0) { corner_exit_ = false; return; }
    corner_exit_ = true;
    corner_exit_deadline_ = std::chrono::steady_clock::now() +
                            std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                              std::chrono::duration<double>(corner_settle_sec_ + corner_exit_sec_));
  }

  // 返回 true = 正处于拐角停稳窗口（已发出零速）。
  bool settle_publish_zero() {
    if (!settle_active_) return false;
    if (std::chrono::steady_clock::now() >= settle_deadline_) {
      settle_active_ = false;
      return false;
    }
    geometry_msgs::msg::Twist cmd;  // 全零
    cmd_vel_pub_->publish(cmd);
    last_cmd_ = cmd;
    return true;
  }

  // 停止/结束/暂停后开一段时间的零速保持窗口（见 stop_hold_publish）。
  void start_stop_hold() {
    if (stop_hold_sec_ <= 0.0) return;
    hold_deadline_ = std::chrono::steady_clock::now() +
                     std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                       std::chrono::duration<double>(stop_hold_sec_));
    hold_active_ = true;
  }

  // 停止保持：到点(FINISHED)/停止(IDLE)/暂停(PAUSED) 后不能立刻闭嘴 —— 底盘只在收到
  // cmd_vel 时才发一次 CAN，且内部有 STEP_COUNT=10 的 1/10 步平滑，一帧零速只走一步，
  // 最后一帧 CAN 里留着残留前进占空比就再也无人纠正（电机一直保持）→ 车到点不停。
  // 这里按控制频率连发 stop_hold_sec_ 秒零速，把底盘占空比压到电机死区以下再静默。
  void stop_hold_publish() {
    if (!hold_active_) return;
    if (std::chrono::steady_clock::now() >= hold_deadline_) {
      hold_active_ = false;
      return;
    }
    geometry_msgs::msg::Twist cmd;  // 全零
    cmd_vel_pub_->publish(cmd);
    last_cmd_ = cmd;
  }

  // 自动跟踪激活 = FOLLOWING 或 OBSTACLE（暂停/结束/空闲都算停止跟踪）。
  // 只在状态变化时发布一次，供 turn_on_robot 切换 yaw 死区。
  void publish_tracking_active() {
    if (!tracking_active_pub_) return;
    bool active = (state_ == State::FOLLOWING || state_ == State::OBSTACLE);
    if (active == last_tracking_active_) return;
    std_msgs::msg::Bool msg;
    msg.data = active;
    tracking_active_pub_->publish(msg);
    last_tracking_active_ = active;
  }

  void publish_turn(double yaw_err) {
    geometry_msgs::msg::Twist cmd;
    double dir = (yaw_err > 0) ? 1.0 : -1.0;
    double scale = clamp(std::abs(yaw_err) / 0.5, 0.05, 1.0);
    double target_w = dir * max_wz_ * scale;
    double dt = 1.0 / ctrl_hz_;
    cmd.angular.z = smooth(last_cmd_.angular.z, target_w, accel_wz_, dt);
    if (std::abs(cmd.angular.z) < 0.05) cmd.angular.z = 0.05 * dir;
    cmd_vel_pub_->publish(cmd);
    last_cmd_ = cmd;
  }

  // ======================== 导航日志 ========================
  void open_log() {
    std::string cmd = "mkdir -p \"" + log_dir_ + "\"";
    int ret = std::system(cmd.c_str());
    (void)ret;
    log_path_ = log_dir_ + "/nav_follow_" + wall_ts_filename() + ".log";
    log_file_.open(log_path_);
    if (!log_file_.is_open()) {
      RCLCPP_WARN(get_logger(), "⚠️ 无法打开日志文件: %s", log_path_.c_str());
      return;
    }
    log_file_ << "# path_follower 导航日志\n";
    log_file_ << "# 列: ts,state,ctrl,x,y,yaw_deg,theta_e_deg,cte,Ld,look_x,look_y,vx,wz,dist_end,idx,total,obs_pts,gyro_wz,roll_deg,pitch_deg,odom_yaw_deg,map_odom_yaw_deg\n";
    log_file_ << "#   roll_deg/pitch_deg 来自 TF map->base_link 的四元数（只用于诊断：把 yaw 漂移大的\n";
    log_file_ << "#   段和姿态变化大的段对上，判断漂移是不是姿态耦合引起的），不参与控制。\n";
    log_file_ << "#   x/y/yaw_deg 来自 TF map->base_link，即 map->odom × odom->base_link；\n";
    log_file_ << "#     其中 odom->base_link 由当轮配置决定：FAST-LIO 模式是 /Odometry 经\n";
    log_file_ << "#     fastlio_odom_to_base_node 转轴后发布，EKF 模式才是轮速 odom 积分。\n";
    log_file_ << "#     （2026-11-07 更正：旧注释写死成「轮速 odom 积分」，16:22 那轮其实是\n";
    log_file_ << "#       FAST-LIO，按旧注释判读会得出完全错误的结论。）\n";
    log_file_ << "#     2026-11-24 起 yaw_deg 已扣掉雷达安装偏置 pose_yaw_offset_deg（默认 1.9°）：\n";
    log_file_ << "#     现在与「位置差分得到的运动方向」一致；TF/RViz 里的 pose 仍是传感器帧原始 yaw。\n";
    log_file_ << "#   vx/wz 是指令值；gyro_wz 是未经运动门控的原始陀螺(ROS 帧 rad/s)。\n";
    log_file_ << "#   判读：yaw_deg 相邻两行差分/时间 = 位姿角速度，与 gyro_wz 对拍——\n";
    log_file_ << "#     同向同量级=真转向；位姿有转向而 gyro≈0=odom 在虚报；\n";
    log_file_ << "#     两者都≈0 而 cte 在涨=车没转、是 map->odom 被改(查导航 log 里的\n";
    log_file_ << "#     running_correction/docking_correction 行与 verifier 的 drift 行)。\n";
    log_file_ << "#   2026-11-30 追加 odom_yaw_deg（TF odom->base 的 yaw）与 map_odom_yaw_deg\n";
    log_file_ << "#     （= map->base 原始 yaw − odom_yaw）：yaw 跳变时看哪一列跟着跳，\n";
    log_file_ << "#     odom 列跳=FAST-LIO odom 跳；map_odom 列跳=map->odom 被纠偏改了。\n";
    log_file_.flush();
    check_log_stream("open");
    RCLCPP_INFO(get_logger(), "📄 导航日志: %s", log_path_.c_str());
  }

  // 磁盘满 (ENOSPC) 时 ofstream 只置 failbit，不会抛异常；不检查会一直静默写失败。
  // 关掉日志、控制继续跑；2026-12-05 磁盘满就是这样把 nav 日志截断的。
  void check_log_stream(const char* where) {
    if (!log_file_) {
      RCLCPP_ERROR(get_logger(),
                   "导航日志写入失败(%s)，关闭日志记录；控制继续运行", where);
      log_file_.close();
      log_enabled_ = false;
    }
  }

  // 事件日志 (状态切换/关键事件, 带墙钟时间戳)
  void log_event(const std::string& evt) {
    if (!log_enabled_ || !log_file_.is_open()) return;
    log_file_ << wall_time_str() << " [EVT] " << evt << "\n";
    log_file_.flush();
    check_log_stream("event");
  }

  // 诊断：当前 odom->base 的 yaw（TF 查不到返回 nan）
  double odom_yaw_deg_or_nan() {
    try {
      const auto t = tf_buffer_->lookupTransform(
          odom_frame_, robot_frame_, tf2::TimePointZero, tf2::durationFromSec(0.05));
      return quat_yaw(t.transform.rotation.x, t.transform.rotation.y,
                      t.transform.rotation.z, t.transform.rotation.w) * 180.0 / M_PI;
    } catch (const tf2::TransformException&) {
      return std::nan("");
    }
  }

  // 周期导航状态日志 (CSV 一行, 限速 log_rate_ Hz)
  void log_nav(const Pose& r, double vx, double wz, double dist_end) {
    if (!log_enabled_ || !log_file_.is_open()) return;
    auto now = get_clock()->now();
    if (last_log_t_.nanoseconds() > 0 &&
        (now - last_log_t_).seconds() < (1.0 / std::max(log_rate_, 0.1)))
      return;
    last_log_t_ = now;
    // 诊断列只查一次 TF：odom->base yaw，以及 map->odom yaw（= map->base 原始 yaw − odom yaw）
    const double odom_yaw_deg = odom_yaw_deg_or_nan();
    const double map_odom_yaw_deg = std::isfinite(odom_yaw_deg)
      ? normalize_angle((r.yaw + pose_yaw_offset_rad_) - odom_yaw_deg * M_PI / 180.0) * 180.0 / M_PI
      : std::nan("");
    log_file_ << wall_time_str()
              << "," << state_code()
              // 原地转向模式下 ctrl 列写 in_place, 便于离线按模式筛日志
              << "," << ((turn_mode_ == "in_place") ? "in_place" : controller_type_)
              << "," << std::fixed << std::setprecision(3)
              << r.x << "," << r.y << "," << (r.yaw * 180.0 / M_PI)
              << "," << std::setprecision(2)
              << (dbg_theta_e_ * 180.0 / M_PI) << "," << dbg_cte_
              << "," << dbg_ld_
              << "," << dbg_lookahead_.x << "," << dbg_lookahead_.y
              << "," << vx << "," << wz
              << "," << dist_end
              << "," << path_idx_ << "," << (path_ ? path_->poses.size() : 0)
              << "," << dbg_obs_pts_
              // 陀螺列：超时未收到原始 IMU 就写 nan，避免误读成「陀螺没在转」。
              // 必须 4 位小数：实际 yaw 角速度常在 0.002~0.01 rad/s 量级，
              // 沿用上面的 setprecision(2) 会被截成 0.00/0.01（0.01 rad/s = 0.57°/s），
              // 11 s 的直行段积分误差能到 ±3°，等于测不出东西。
              << "," << std::setprecision(4) << (gyro_stale() ? std::nan("") : gyro_wz_)
              // 追加在最后，保证已有分析脚本的列号（1~18）不变
              << "," << std::setprecision(2) << (r.roll * 180.0 / M_PI)
              << "," << (r.pitch * 180.0 / M_PI)
              // 2026-11-30 诊断列（追加在最后，已有脚本列号不变）：
              //   odom_yaw_deg     = TF odom->base 的 yaw（FAST-LIO /Odometry 侧）
              //   map_odom_yaw_deg = map->base_raw_yaw − odom_yaw（= map->odom 的 yaw）
              // 判读：x/y/yaw 突然跳、odom_yaw 同幅度跳 → 是 odom(FAST-LIO) 跳；
              //       odom_yaw 不跳、map_odom_yaw 跳 → 是 map->odom 被纠偏改了。
              << "," << std::setprecision(3) << odom_yaw_deg
              << "," << map_odom_yaw_deg
              << "\n";
    log_file_.flush();
    check_log_stream("nav");
  }

  // ======================== 成员 ========================
  State state_ = State::IDLE;
  nav_msgs::msg::Path::SharedPtr path_;
  size_t path_idx_ = 0;
  geometry_msgs::msg::Twist last_cmd_;
  rclcpp::Time obs_clear_{0};

  double la_base_, la_kv_, la_min_, la_max_;
  double stop_hold_sec_{1.5};
  bool hold_active_{false};
  std::chrono::steady_clock::time_point hold_deadline_;

  // 恢复软启动 (见 resume_cb / control_loop): 从 PAUSED 回来后先发一段零速再起步
  double resume_settle_sec_{0.4};
  bool resume_resync_enable_{true};
  double resume_resync_max_dist_m_{5.0};
  bool resume_settle_active_{false};
  std::chrono::steady_clock::time_point resume_settle_deadline_;

  // 拐角停转滞回/停稳/前视下限 (见构造里的参数说明)
  double corner_rotate_hysteresis_deg_{8.0};
  double corner_settle_sec_{0.3};
  double corner_lookahead_min_{0.35};
  double corner_rotate_timeout_sec_{15.0};
  // 正在做原地转: 进入时冻结目标朝向，一直转到角误差收敛为止，中途不重新判定"要不要进"，
  // 避免和纯跟踪来回拉锯（老行为是每周期都用同一个 5° 门限重判）。
  bool corner_lock_{false};
  size_t corner_lock_idx_{0};       // 触发本次原地转的拐角(仅日志/排查用)
  double corner_lock_yaw_{0.0};     // 本次原地转的目标朝向（进入时冻结）
  std::chrono::steady_clock::time_point corner_lock_deadline_;
  bool settle_active_{false};
  std::chrono::steady_clock::time_point settle_deadline_;

  // 出弯阶段: 转完停稳后的一小段「长前视 + 低速」，把拐角后的残余朝向误差磨平再提速
  // (见构造里的参数说明)。为真时纯跟踪不再把前视夹到拐角前，线速度也被压到 corner_exit_vx_。
  double corner_exit_vx_{0.12};
  double corner_exit_align_deg_{5.0};
  double corner_exit_sec_{2.0};
  bool corner_exit_{false};
  std::chrono::steady_clock::time_point corner_exit_deadline_;
  double corner_exit_baseline_{1.0};   // 拐角出口朝向的测量基线 (m), 见构造里说明
  double corner_relock_cooldown_{3.0}; // 同一拐角转完后的冷却 (s), 见 corner_in_cooldown
  bool corner_done_valid_{false};
  size_t corner_done_idx_{0};
  std::chrono::steady_clock::time_point corner_done_deadline_;
  bool theta_e_valid_{false};       // 本轮是否真的算过 θe (原地转/停稳期间不算)

  // ---- 原地转向模式 (turn_mode=in_place, 见构造里 turn_mode_ 的说明) ----
  std::string turn_mode_;
  enum class IpPhase { ROTATE, SETTLE, DRIVE };
  IpPhase ip_phase_{IpPhase::ROTATE};
  bool ip_init_{false};             // 进入原地转向模式后是否已初始化(懒初始化目标索引)
  int ip_line_from_idx_{-1};        // 直行基线的起点 waypoint 索引（-1 = 用车的当前位置）
  size_t ip_target_idx_{1};         // 正在追的 waypoint 索引
  double waypoint_tolerance_{0.15};
  double arrive_lateral_sanity_m_{6.0};   // 越过端点判据的横向合理性兜底 (m)
  double in_place_align_tol_deg_{0.7};
  double in_place_skip_deg_{8.0};
  double cte_reaim_cooldown_sec_{3.0};
  bool cte_reaim_recovering_{false};      // 重瞄恢复中：基线临时改回「车 → waypoint」
  std::chrono::steady_clock::time_point last_cte_reaim_tp_{};
  double in_place_brake_rad_{0.5};
  double in_place_settle_sec_{0.6};
  double in_place_settle_wz_{0.04};
  double in_place_max_cte_{0.20};
  double in_place_coast_tau_{0.6};
  double rotate_bearing_min_dist_{0.6};   // 目标点近于此距离时改用存储朝向（见声明处注释）
  // 直行段边走边转纠偏 (false = 老行为: 直行 ω≡0 + 停车重瞄)
  bool straight_steer_enabled_{true};
  double straight_steer_k_theta_{1.0};
  double straight_steer_k_cte_{0.6};
  bool straight_baseline_from_path_{true};
  bool avoid_comp_enable_{true};
  double avoid_comp_max_residual_m_{0.10};   // 补偿限幅带 (m)，0 = 关闭
  std::string avoid_comp_topic_;
  std::atomic<float> avoid_angle_comp_{0.0f};
  std::atomic<float> avoid_lat_comp_{0.0f};
  std::atomic<bool> avoid_active_{false};
  // 方案一（2026-11-30）：避让期间按「实测 cte 变化」对账，修正 lat_acc 的估算误差。
  // 每个 active 段：实测位移 = cte_end − cte_start；黄线自己的估计 = lat_acc_end − lat_acc_start；
  // 差额累加进 avoid_meas_correction_，之后一直叠加到 comp_c 上（跨 leg 保留，换路径清零）。
  bool avoid_active_prev_{false};
  double avoid_cte0_{0.0};
  double avoid_comp_raw0_{0.0};
  double avoid_meas_correction_{0.0};
  // 动态黄线偏移：每次避让 episode 用实测 Δcte 记账，控制用的 cte 减去它。
  bool avoid_measured_offset_enable_{true};
  bool avoid_comp_lateral_enable_{true};
  double avoid_measured_offset_hold_sec_{15.0};
  double avoid_measured_offset_max_m_{4.0};
  double avoid_measured_offset_{0.0};
  double avoid_measured_offset_base_{0.0};
  double avoid_measured_offset_cte0_{0.0};
  bool avoid_measured_offset_seeded_{false};
  bool avoid_measured_offset_measuring_{false};
  bool avoid_measured_offset_active_prev_{false};
  std::chrono::steady_clock::time_point avoid_measured_offset_last_active_{};
  rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr avoid_comp_sub_;
  rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr avoid_offset_pub_;
  double straight_steer_max_wz_{0.25};
  double straight_steer_vx_{0.12};
  double straight_steer_dead_deg_{0.5};
  double straight_steer_dead_m_{0.02};
  double straight_steer_max_cte_{4.0};
  double ip_line_x_{0.0}, ip_line_y_{0.0};   // 直行段起点 (横向偏差判定基线)
  std::chrono::steady_clock::time_point ip_rotate_deadline_, ip_settle_deadline_;
  bool ip_have_prev_{false};        // 上一轮位姿是否有效 (差分算实测角速度)
  double ip_prev_yaw_{0.0};
  std::chrono::steady_clock::time_point ip_prev_tp_;
  double yaw_rate_{0.0};            // 实测 yaw 角速度 (rad/s, 低通后), 用于预判转向过冲
  size_t last_raw_path_n_{0};       // 上一帧收到的原始 waypoint 数 (判断是否换了路径)
  std::string last_msg_sig_;        // 最近收到路径的指纹 (见 path_sig)
  std::string finished_sig_;        // 跑完的那条路径的指纹 (用于忽略 1Hz 重发)

  double max_vx_, max_wz_, accel_vx_, accel_wz_;
  double goal_tol_xy_, goal_tol_a_;
  double goal_fine_align_tol_deg_{3.0};    // 终点细调目标容差 (度)
  double goal_fine_align_speed_ratio_{0.5}; // 终点细调最大角速度 = ratio * max_wz_
  bool goal_fine_since_valid_{false};       // 是否已进入终点 fine_tol 等待停稳
  std::chrono::steady_clock::time_point goal_fine_since_;
  bool goal_capture_active_{false};         // 进过终点圈后锁存, 原地转期间不再掉回直行
  bool goal_turn_logged_{false};            // 终点原地转开始只记一次 EVT
  bool obs_enabled_;
  double obs_min_fwd_, obs_max_fwd_, obs_half_y_, obs_h_min_, obs_h_max_;
  double obs_lidar_z_{0.29};  // 雷达离地高度：点云 z 是相对雷达的，加它得到离地高度
  double obs_clear_s_;
  int obs_min_pts_;
  double ctrl_hz_;
  bool auto_start_;
  std::string robot_frame_, global_frame_, pointcloud_topic_;

  std::string controller_type_;
  double k_cte_, k_steer_, interp_step_;
  double regulated_min_radius_, regulated_min_speed_;
  bool path_merge_inplace_enabled_;
  double inplace_merge_dist_, inplace_merge_deg_;  // 原地转向合并
  double min_wp_span_;                             // 原地转模式下"下一个目标点"的最小前视距离
  bool corner_rotate_enabled_;
  double corner_rotate_deg_, corner_rotate_lookahead_m_, corner_rotate_align_tol_deg_;
  std::vector<std::array<double, 3>> dense_path_;  // {x, y, yaw} 插值后的密集路径
  std::vector<size_t> dense_wp_;  // dense_path_[i] 正在逼近的稀疏 waypoint 索引 (拐角停转取录制 yaw 用)
  size_t dense_idx_ = 0;
  double dbg_theta_e_ = 0.0, dbg_cte_ = 0.0;  // 诊断用

  // 导航日志
  bool log_enabled_ = true;
  double log_rate_ = 10.0;
  std::string odom_frame_ = "odom";   // 诊断列用（见 log_nav）
  std::string log_dir_, log_path_;
  std::ofstream log_file_;
  rclcpp::Time last_log_t_{0};
  Vec2d dbg_lookahead_{0, 0};
  double dbg_ld_ = 0.0;
  int dbg_obs_pts_ = 0;
  double dbg_obs_min_z_ = 0.0;

  // 陀螺对拍列（只写日志，不参与控制）
  std::string gyro_topic_, gyro_axis_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr gyro_sub_;
  double gyro_scale_ = 1.046, gyro_bias_ = -0.004804;
  double pose_yaw_offset_rad_ = 0.0;   // 位姿 yaw 的固定安装偏置（见 pose_yaw_offset_deg）
  double gyro_wz_ = 0.0;               // ROS 帧 rad/s，未过运动门控
  rclcpp::Time gyro_t_;
  bool gyro_seen_ = false;
  bool gyro_stale() {
    if (!gyro_seen_) return true;
    return (get_clock()->now() - gyro_t_).seconds() > 0.2;
  }

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr obs_cloud_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr tracking_active_pub_;
  // 初始为 true 让构造函数里首次调用 publish_tracking_active() 也发布一次 false 基线，
  // 使 turn_on_robot 在 path_follower 重启后能恢复默认 yaw 死区。
  bool last_tracking_active_ = true;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_start_, srv_stop_, srv_pause_, srv_resume_;
  rclcpp::TimerBase::SharedPtr ctrl_timer_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PathFollowerNode>());
  rclcpp::shutdown();
}
