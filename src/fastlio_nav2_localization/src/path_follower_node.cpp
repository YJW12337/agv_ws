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
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <std_msgs/msg/bool.hpp>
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
    la_base_     = declare_parameter("lookahead_base", 0.5);
    la_kv_       = declare_parameter("lookahead_kv", 0.3);
    la_min_      = declare_parameter("lookahead_min", 0.3);
    la_max_      = declare_parameter("lookahead_max", 0.7);

    max_vx_      = declare_parameter("max_speed", 0.25);
    max_wz_      = declare_parameter("max_angular_speed", 0.4);
    accel_vx_    = declare_parameter("accel_linear", 0.5);
    accel_wz_    = declare_parameter("accel_angular", 1.0);

    goal_tol_xy_ = declare_parameter("goal_tolerance_linear", 0.2);
    goal_tol_a_  = declare_parameter("goal_tolerance_angular", 0.15);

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

    obs_enabled_  = declare_parameter("obstacle_enabled", true);
    obs_stop_z_   = declare_parameter("obstacle_stop_dist", 0.2);   // 前方 z 上限 (m)
    obs_min_range_ = declare_parameter("obstacle_min_range", 0.10); // 前方 z 下限 (m) = 屏蔽车头贴脸的错误点云/自反射
    obs_half_y_   = declare_parameter("obstacle_half_width", 0.30);   // 横向 ±y (m)
    obs_h_min_    = declare_parameter("obstacle_height_min", 0.0);   // 前方 x 下限 (m)
    obs_h_max_    = declare_parameter("obstacle_height_max", 1.0);   // 前方 x 上限 (m) = 识别距离
    obs_min_pts_  = declare_parameter("obstacle_min_points", 5);
    obs_clear_s_  = declare_parameter("obstacle_clear_time", 1.0);

    ctrl_hz_      = declare_parameter("control_rate", 20.0);
    robot_frame_  = declare_parameter<std::string>("robot_frame", "base_footprint");
    global_frame_ = declare_parameter<std::string>("global_frame", "map");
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
    // 自动跟踪激活标志：turn_on_robot 据此临时关闭轮速 yaw 死区。
    tracking_active_pub_ = create_publisher<std_msgs::msg::Bool>(
        "/path_tracking/active", rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable());
    publish_tracking_active();
    path_sub_    = create_subscription<nav_msgs::msg::Path>(
        "teach_path", rclcpp::QoS(rclcpp::KeepLast(1)).transient_local(),
        std::bind(&PathFollowerNode::path_cb, this, std::placeholders::_1));

    if (obs_enabled_) {
      auto sensor_qos = rclcpp::QoS(rclcpp::KeepLast(5))
          .reliability(RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT);
      cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
          "/cloud_registered_imu", sensor_qos,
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
      log_event("resume 恢复跟踪");
      res->success = true; res->message = "已恢复";
    } else { res->success = false; res->message = "未暂停"; }
  }

  // ======================== 回调 ========================
  void path_cb(const nav_msgs::msg::Path::SharedPtr msg) {
    if (msg->poses.size() < 2) return;
    bool first = (path_ == nullptr);
    path_ = msg;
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
      obs_clear_ = rclcpp::Time(0);
      state_ = State::FOLLOWING;
      RCLCPP_INFO(get_logger(), "▶ 自动开始跟踪: %zu waypoints", msg->poses.size());
      log_event("auto_start 自动开始跟踪, waypoints=" + std::to_string(msg->poses.size()));
    }
  }

  // 路径插值加密: 相邻 waypoint 间按 interp_step_ 线性插值 (位置+yaw 最短角)
  void build_dense_path() {
    dense_path_.clear();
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
      }
    }
    const auto& last = poses.back().pose;
    dense_path_.push_back({
      last.position.x, last.position.y,
      quat_yaw(last.orientation.x, last.orientation.y, last.orientation.z, last.orientation.w)});
  }

  void cloud_cb(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
    if (!obs_enabled_) return;
    if (state_ != State::FOLLOWING && state_ != State::OBSTACLE) return;

    // 检测前方: z∈[0,stop_z] y∈[-half,+half] x∈[h_min,h_max]
    int count = 0;
    double min_z = 99.0;
    // 收集障碍点用于可视化
    std::vector<float> obs_x, obs_y, obs_z;
    sensor_msgs::PointCloud2ConstIterator<float> ix(*msg, "x"), iy(*msg, "y"), iz(*msg, "z");
    for (; ix != ix.end(); ++ix, ++iy, ++iz) {
      float x = *ix, y = *iy, z = *iz;
      if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) continue;
      if (x < obs_h_min_ || x > obs_h_max_) continue;
      if (y < -obs_half_y_ || y > obs_half_y_) continue;
      if (z <= obs_min_range_ || z > obs_stop_z_) continue;
      obs_x.push_back(x); obs_y.push_back(y); obs_z.push_back(z);
      ++count;
      if (z < min_z) min_z = z;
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
    dbg_obs_min_z_ = (count > 0) ? min_z : 0.0;
    if (count >= obs_min_pts_) {
      if (state_ == State::FOLLOWING) {
        state_ = State::OBSTACLE;
        obs_clear_ = rclcpp::Time(0);
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
          "🛑 障碍减速: %d 点 最近=%.2fm", count, min_z);
        log_event("障碍减速, 点=" + std::to_string(count) +
                  " 最近=" + std::to_string(min_z) + "m");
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
    if (state_ == State::IDLE || state_ == State::PAUSED || state_ == State::FINISHED)
      return;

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

    // 到达终点圈: 平滑减速到 0, 停稳即完成 (只看位置, 不原地转向, 避免里程计朝向漂移)
    if (dist_end < goal_tol_xy_) {
      double dt = 1.0 / ctrl_hz_;
      double vx = smooth(last_cmd_.linear.x, 0.0, accel_vx_, dt);
      double wz = smooth(last_cmd_.angular.z, 0.0, accel_wz_, dt);
      geometry_msgs::msg::Twist cmd;
      cmd.linear.x = vx > 0.002 ? vx : 0.0;
      cmd.angular.z = std::abs(wz) > 0.01 ? wz : 0.0;
      cmd_vel_pub_->publish(cmd);
      last_cmd_ = cmd;
      if (std::abs(vx) < 0.002) {
        state_ = State::FINISHED;
        RCLCPP_INFO(get_logger(), "✅ 到达终点 (最终yaw误差=%.1f°)", yaw_err * 180.0 / M_PI);
        log_event("到达终点, 最终yaw误差=" +
                  std::to_string(yaw_err * 180.0 / M_PI) + "°");
      }
      return;
    }

    // 4. 目标速度 (终点平滑减速)
    double target_vx = compute_target_vx(dist_end);

    // RPP: 曲率限速 (急弯处降速, 防切角)
    if (controller_type_ == "rpp") {
      target_vx *= regulated_velocity_scale(path_idx_);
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

  // ======================== TF ========================
  struct Pose { double x, y, yaw; };
  std::optional<Pose> get_pose() {
    try {
      auto t = tf_buffer_->lookupTransform(
          global_frame_, robot_frame_, tf2::TimePointZero, tf2::durationFromSec(0.3));
      Pose p;
      p.x = t.transform.translation.x;
      p.y = t.transform.translation.y;
      p.yaw = quat_yaw(t.transform.rotation.x, t.transform.rotation.y,
                       t.transform.rotation.z, t.transform.rotation.w);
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
      tgt = find_lookahead_dense(robot.x, robot.y, Ld, dense_idx_);
    } else {
      tgt = find_lookahead(robot.x, robot.y, Ld, path_idx_);
    }
    if (!tgt) { dbg_theta_e_ = 0.0; dbg_cte_ = 0.0; dbg_ld_ = 0.0; return 0.0; }
    double dx = tgt->x - robot.x, dy = tgt->y - robot.y;
    double alpha = normalize_angle(std::atan2(dy, dx) - robot.yaw);
    dbg_theta_e_ = alpha;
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

  // 三点 Menger 曲率 → 局部转弯半径 (米), 直线/退化返回大值
  double estimate_radius(size_t idx) {
    if (!path_ || path_->poses.size() < 3) return 1e9;
    const auto& poses = path_->poses;
    size_t i0 = idx > 0 ? idx - 1 : 0;
    size_t i1 = idx;
    size_t i2 = std::min(idx + 1, poses.size() - 1);
    if (i1 == i2) i1 = i0 > 0 ? i0 : 0;
    double x0 = poses[i0].pose.position.x, y0 = poses[i0].pose.position.y;
    double x1 = poses[i1].pose.position.x, y1 = poses[i1].pose.position.y;
    double x2 = poses[i2].pose.position.x, y2 = poses[i2].pose.position.y;
    double a = std::hypot(x1 - x0, y1 - y0);
    double b = std::hypot(x2 - x1, y2 - y1);
    double c = std::hypot(x2 - x0, y2 - y0);
    double cross2 = std::abs((x1 - x0) * (y2 - y0) - (y1 - y0) * (x2 - x0));  // 2×面积
    if (cross2 < 1e-9 || a < 1e-6 || b < 1e-6 || c < 1e-6) return 1e9;
    double kappa = 2.0 * cross2 / (a * b * c);  // Menger 曲率 = 1/半径
    return 1.0 / std::max(kappa, 1e-6);
  }

  // RPP 曲率限速: 半径 < regulated_min_radius 时线性降到 regulated_min_speed
  double regulated_velocity_scale(size_t idx) {
    double r = estimate_radius(idx);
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
    log_file_ << "# 列: ts,state,ctrl,x,y,yaw_deg,theta_e_deg,cte,Ld,look_x,look_y,vx,wz,dist_end,idx,total,obs_pts\n";
    log_file_.flush();
    RCLCPP_INFO(get_logger(), "📄 导航日志: %s", log_path_.c_str());
  }

  // 事件日志 (状态切换/关键事件, 带墙钟时间戳)
  void log_event(const std::string& evt) {
    if (!log_enabled_ || !log_file_.is_open()) return;
    log_file_ << wall_time_str() << " [EVT] " << evt << "\n";
    log_file_.flush();
  }

  // 周期导航状态日志 (CSV 一行, 限速 log_rate_ Hz)
  void log_nav(const Pose& r, double vx, double wz, double dist_end) {
    if (!log_enabled_ || !log_file_.is_open()) return;
    auto now = get_clock()->now();
    if (last_log_t_.nanoseconds() > 0 &&
        (now - last_log_t_).seconds() < (1.0 / std::max(log_rate_, 0.1)))
      return;
    last_log_t_ = now;
    log_file_ << wall_time_str()
              << "," << state_code()
              << "," << controller_type_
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
              << "\n";
    log_file_.flush();
  }

  // ======================== 成员 ========================
  State state_ = State::IDLE;
  nav_msgs::msg::Path::SharedPtr path_;
  size_t path_idx_ = 0;
  geometry_msgs::msg::Twist last_cmd_;
  rclcpp::Time obs_clear_{0};

  double la_base_, la_kv_, la_min_, la_max_;
  double max_vx_, max_wz_, accel_vx_, accel_wz_;
  double goal_tol_xy_, goal_tol_a_;
  bool obs_enabled_;
  double obs_stop_z_, obs_min_range_, obs_half_y_, obs_h_min_, obs_h_max_, obs_clear_s_;
  int obs_min_pts_;
  double ctrl_hz_;
  bool auto_start_;
  std::string robot_frame_, global_frame_;

  std::string controller_type_;
  double k_cte_, k_steer_, interp_step_;
  double regulated_min_radius_, regulated_min_speed_;
  std::vector<std::array<double, 3>> dense_path_;  // {x, y, yaw} 插值后的密集路径
  size_t dense_idx_ = 0;
  double dbg_theta_e_ = 0.0, dbg_cte_ = 0.0;  // 诊断用

  // 导航日志
  bool log_enabled_ = true;
  double log_rate_ = 10.0;
  std::string log_dir_, log_path_;
  std::ofstream log_file_;
  rclcpp::Time last_log_t_{0};
  Vec2d dbg_lookahead_{0, 0};
  double dbg_ld_ = 0.0;
  int dbg_obs_pts_ = 0;
  double dbg_obs_min_z_ = 0.0;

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
