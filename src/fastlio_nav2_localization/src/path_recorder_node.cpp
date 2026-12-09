//=============================================================================
// path_recorder_node.cpp — 人工驾驶路径录制器 ("示教"阶段)
//
// 自动检测 /cmd_vel 上的人工控制指令 (keyboard / joystick),
// 采样机器人位姿, 保存为 YAML 路径文件.
//
// 录制坐标系 = **odom 原坐标**, 不做任何对齐:
//   直接查 odom->robot_frame 连续采点, 存盘 global_frame 就写 odom.
//   定位的 map->odom 修正一概不进轨迹 —— 录制途中定位怎么修, 轨迹形状都不变
//   (代价: odom 相对 map 的长距离漂移原样保留).
//   把路径放到 map 下是**回放端**的事: path_loader 读盘后按当前定位做一次刚体对齐,
//   见 path_loader.py 的 align_mode.
//
// 采点门控 (只影响"采不采", 不动已采到的点):
//   - 距离门: 距上一个点 < min_point_distance 不采
//   - 静止门: 滑动窗口速度 < min_record_speed 且持续 > still_time 不采
//
// 存盘前抽稀 (2026-11-02 改, 见 path_geometry.hpp):
//   - 每 path_point_spacing (默认 5m) 留一个路径点, 只丢点不改点
//   - **原地转向点必须保留**: 位置几乎不动、朝向转 >inplace_keep_yaw 的那一段,
//     保留入弯点和出弯点, 否则回放时不知道要在那里原地转
//   - 拐点保护: 偏离首尾弦 >path_corner_tol 的极值点也保留, 弯道不被弦切掉
//
// 刻意**没有**的东西 (2026-11-02 去掉): odom→map 单次对齐锚点 / 定位跳变门 /
// 原地转向折叠. 原地转向的密集点原样存盘, 由回放端 path_follower 合并成角点.
//
// 自动检测逻辑:
//   - 收到非零 /cmd_vel → 自动开始录制
//   - 结束录制用手动服务 /path_recorder/finish (不用时间阈值)
//
// 服务 (兼容手动控制):
//   /path_recorder/start      开始录制
//   /path_recorder/pause      暂停 / 继续
//   /path_recorder/finish     结束 → 抽稀 → 保存 YAML → 发布 Path
//   /path_recorder/clear      清除
//   /path_recorder/get_path   返回已保存的路径 (JSON)
//
// 发布:
//   ~/track      (nav_msgs::Path)                录制轨迹实时显示
//   ~/saved_path (nav_msgs::Path)                最终保存的路径
//=============================================================================

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <ctime>
#include <deque>
#include <fstream>
#include <iomanip>
#include <optional>
#include <sstream>
#include <string>
#include <vector>
#include <sys/stat.h>
#include <dirent.h>

#include "path_geometry.hpp"

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

// ==================================================================
// 工具函数
// ==================================================================
using path_geom::Pose;    // 录制点: x/y/yaw + 时间戳
using path_geom::dist;

inline double quat_to_yaw(double x, double y, double z, double w) {
  return std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
}

static std::string timestamp_str() {
  auto t = std::time(nullptr);
  std::tm tm;
  localtime_r(&t, &tm);
  std::ostringstream ss;
  ss << std::put_time(&tm, "%Y-%m-%d_%H-%M-%S");
  return ss.str();
}

// 本地墙钟时间 "HH:MM:SS.mmm" (日志事件用)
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

static std::string latest_session_dir(const std::string& root) {
  std::string latest;
  time_t latest_mtime = 0;
  DIR* dir = opendir(root.c_str());
  if (!dir) return "";
  struct dirent* entry;
  while ((entry = readdir(dir)) != nullptr) {
    std::string name(entry->d_name);
    if (name == "." || name == "..") continue;
    if (name == "导航log") continue;  // 跳过日志目录, 避免误判为最新 session
    std::string full = root + "/" + name;
    struct stat st;
    if (stat(full.c_str(), &st) != 0) continue;
    if (!S_ISDIR(st.st_mode)) continue;
    if (st.st_mtime > latest_mtime) {
      latest_mtime = st.st_mtime;
      latest = name;
    }
  }
  closedir(dir);
  return latest;
}

// ==================================================================
// 抽稀: 见 path_geometry.hpp 的 decimate_path (每 <=spacing 一点,
// 原地转向段保留入弯/出弯, 拐点不被弦切掉)
// ==================================================================

// ==================================================================
// PathRecorderNode
// ==================================================================
class PathRecorderNode : public rclcpp::Node {
public:
  PathRecorderNode() : Node("path_recorder") {
    // ---- 参数 ----
    // base_link 而不是 base_footprint：URDF 里两帧 origin 都是 0 0 0 完全重合，但
    // FAST-LIO 当 odom 时 odom->base_link 是动态发布，base_footprint 会从 tf 树里消失，
    // 用它录不出轨迹。轮速 odom 模式下换 base_link 等价。
    robot_frame_  = declare_parameter<std::string>("robot_frame", "base_link");
    odom_frame_   = declare_parameter<std::string>("odom_frame", "odom");
    min_dist_     = declare_parameter<double>("min_point_distance", 0.05);
    record_rate_  = declare_parameter<double>("record_rate", 10.0);
    output_root_  = declare_parameter<std::string>(
        "output_dir", std::string(getenv("HOME") ? getenv("HOME") : ".") + "/cleaner/mapping_sessions");
    // 展开路径开头的 ~ 和 $HOME
    if (!output_root_.empty() && output_root_[0] == '~') {
      const char* home = getenv("HOME");
      if (home) output_root_ = std::string(home) + output_root_.substr(1);
    }
    session_name_ = declare_parameter<std::string>("session_name", "");
    auto_record_  = declare_parameter<bool>("auto_record", true);

    // ---- 抽稀 (存盘时): 每 path_point_spacing 米一个路径点, 但原地转向段和拐点保留 ----
    path_point_spacing_ = declare_parameter<double>("path_point_spacing", 5.0);   // m
    path_corner_tol_    = declare_parameter<double>("path_corner_tol", 0.15);     // m
    inplace_keep_dist_  = declare_parameter<double>("inplace_keep_dist", 0.30);   // m
    inplace_keep_yaw_   = declare_parameter<double>("inplace_keep_yaw_deg", 30.0);  // deg

    // ---- 静止门 (停着不采点): 定位在静止时的漂移不会再画出毛球 ----
    record_only_when_moving_ = declare_parameter<bool>("record_only_when_moving", true);
    min_record_speed_ = declare_parameter<double>("min_record_speed", 0.05);  // m/s
    still_time_       = declare_parameter<double>("still_time", 0.5);         // s
    speed_window_     = declare_parameter<double>("speed_window", 0.5);       // s, 测速滑窗

    // ---- 日志 (输出到 地图文件夹/导航log) ----
    log_enabled_ = declare_parameter<bool>("log_enabled", true);
    {
      std::string sub = declare_parameter<std::string>("log_subdir", "导航log");
      log_dir_ = output_root_ + "/" + sub;
    }
    if (log_enabled_) open_log();

    // ---- TF ----
    tf_buffer_   = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    // ---- pub ----
    track_pub_      = create_publisher<nav_msgs::msg::Path>("~/track", 10);
    saved_path_pub_ = create_publisher<nav_msgs::msg::Path>("~/saved_path", 10);

    // ---- sub (cmd_vel 自动检测) ----
    if (auto_record_) {
      cmd_vel_sub_ = create_subscription<geometry_msgs::msg::Twist>(
          "cmd_vel", 10,
          std::bind(&PathRecorderNode::cmd_vel_cb, this, std::placeholders::_1));
      RCLCPP_INFO(get_logger(), "自动录制模式: 监控 /cmd_vel");
    }

    // ---- srv ----
    using std::placeholders::_1; using std::placeholders::_2;
    srv_start_       = create_service<std_srvs::srv::Trigger>("~/start",
                         std::bind(&PathRecorderNode::start_cb, this, _1, _2));
    srv_pause_toggle_= create_service<std_srvs::srv::Trigger>("~/pause",
                         std::bind(&PathRecorderNode::pause_toggle_cb, this, _1, _2));
    srv_finish_      = create_service<std_srvs::srv::Trigger>("~/finish",
                         std::bind(&PathRecorderNode::finish_cb, this, _1, _2));
    srv_clear_       = create_service<std_srvs::srv::Trigger>("~/clear",
                         std::bind(&PathRecorderNode::clear_cb, this, _1, _2));
    srv_get_path_    = create_service<std_srvs::srv::Trigger>("~/get_path",
                         std::bind(&PathRecorderNode::get_path_cb, this, _1, _2));

    // ---- timer ----
    int ms = static_cast<int>(1000.0 / record_rate_);
    timer_ = create_wall_timer(std::chrono::milliseconds(ms),
                               std::bind(&PathRecorderNode::record_loop, this));

    RCLCPP_INFO(get_logger(),
      "PathRecorder 就绪 — %s, /path_recorder/start 手动开始",
      auto_record_ ? "自动检测 cmd_vel" : "纯手动模式");
    RCLCPP_INFO(get_logger(),
      "采点: %s->%s 原生坐标 (不对齐) | 静止门=%s(%.2fm/s,%.1fs) | "
      "抽稀=每%.1fm一点 (拐点容差%.2fm, 原地转向段保留: %.2fm/%.0f°)",
      odom_frame_.c_str(), robot_frame_.c_str(),
      record_only_when_moving_ ? "开" : "关", min_record_speed_, still_time_,
      path_point_spacing_, path_corner_tol_, inplace_keep_dist_, inplace_keep_yaw_);
  }

private:
  // ======================== 开始录制 ========================
  void begin_recording(const char* reason) {
    points_.clear();
    simplified_.clear();
    speed_win_.clear();
    still_acc_    = 0.0;
    last_query_t_ = 0.0;
    recording_ = true;
    paused_    = false;
    finished_  = false;
    RCLCPP_INFO(get_logger(), "🔴 %s — 开始录制", reason);
    log_event(std::string(reason) + ", 开始录制");
  }
  // ======================== cmd_vel 回调 (自动检测) ========================
  void cmd_vel_cb(const geometry_msgs::msg::Twist::SharedPtr msg) {
    if (!auto_record_) return;

    bool moving = std::abs(msg->linear.x) > 0.01 ||
                  std::abs(msg->angular.z) > 0.01;

    if (moving) {
      if (!recording_ && !finished_) {
        // 检测到运动, 自动开始
        begin_recording("自动检测到人工控制");
      }
    }
  }

  // ======================== 服务回调 ========================
  void start_cb(const std_srvs::srv::Trigger::Request::SharedPtr,
                std_srvs::srv::Trigger::Response::SharedPtr res) {
    begin_recording("手动开始录制");
    RCLCPP_INFO(get_logger(), "请驾驶机器人");
    res->success = true; res->message = "开始录制";
  }

  void pause_toggle_cb(const std_srvs::srv::Trigger::Request::SharedPtr,
                       std_srvs::srv::Trigger::Response::SharedPtr res) {
    if (!recording_) {
      res->success = false; res->message = "未在录制中"; return;
    }
    paused_ = !paused_;
    RCLCPP_INFO(get_logger(), "%s (%zu 点)", paused_ ? "⏸ 暂停" : "▶ 继续", points_.size());
    log_event(std::string(paused_ ? "暂停" : "继续") +
              "录制, 点=" + std::to_string(points_.size()));
    res->success = true;
    res->message = paused_ ? "已暂停" : "已继续";
  }

  void finish_cb(const std_srvs::srv::Trigger::Request::SharedPtr,
                 std_srvs::srv::Trigger::Response::SharedPtr res) {
    if (points_.size() < 2) {
      recording_ = false;
      finished_  = true;
      res->success = false;
      res->message = "点数不足 (" + std::to_string(points_.size()) + " < 2)";
      return;
    }
    recording_ = false;
    finished_  = true;
    res->success = do_finish(res->message);
  }

  void clear_cb(const std_srvs::srv::Trigger::Request::SharedPtr,
                std_srvs::srv::Trigger::Response::SharedPtr res) {
    recording_ = false; paused_ = false; finished_ = false;
    points_.clear(); simplified_.clear();
    RCLCPP_INFO(get_logger(), "🗑 已清除");
    log_event("清除录制数据");
    res->success = true; res->message = "已清除";
  }

  void get_path_cb(const std_srvs::srv::Trigger::Request::SharedPtr,
                   std_srvs::srv::Trigger::Response::SharedPtr res) {
    const auto& pts = simplified_.empty() ? points_ : simplified_;
    if (pts.size() < 2) {
      res->success = false; res->message = "点数 " + std::to_string(pts.size()) + " < 2";
      return;
    }
    std::ostringstream ss;
    ss << std::fixed << std::setprecision(3);
    ss << "{\"poses\":[";
    for (size_t i = 0; i < pts.size(); ++i) {
      if (i) ss << ", ";
      ss << "[" << pts[i].x << ", " << pts[i].y << ", " << pts[i].yaw << "]";
    }
    ss << "], \"count\":" << pts.size() << "}";
    res->success = true; res->message = ss.str();
  }

  // ======================== 定时录制 ========================
  void record_loop() {
    if (!recording_ || paused_) return;

    auto pose = get_robot_pose();
    if (!pose) return;

    // ---- 滑动窗口测速 (单点跳变不会立刻被当成"在动") ----
    speed_win_.push_back({pose->t, pose->x, pose->y});
    while (speed_win_.size() > 2 && pose->t - speed_win_.front().t > speed_window_)
      speed_win_.pop_front();

    const double dt_nom = (last_query_t_ > 0.0 && pose->t > last_query_t_)
                            ? (pose->t - last_query_t_)
                            : 1.0 / std::max(1.0, record_rate_);
    last_query_t_ = pose->t;

    double speed = 0.0;
    if (speed_win_.size() >= 2) {
      const auto& a = speed_win_.front();
      const auto& b = speed_win_.back();
      const double span = b.t - a.t;
      if (span > 1e-3) speed = std::hypot(b.x - a.x, b.y - a.y) / span;
    }

    // ---- 静止门: 停着不采点 ----
    if (record_only_when_moving_) {
      still_acc_ = (speed < min_record_speed_) ? still_acc_ + dt_nom : 0.0;
      if (still_acc_ >= still_time_ && !points_.empty()) {
        if (!still_logged_) {
          still_logged_ = true;
          log_event("静止 " + std::to_string(int(still_acc_ * 1000) / 1000.0) +
                    "s 以上, 暂停采点 (点=" + std::to_string(points_.size()) + ")");
        }
        return;  // 恢复运动后从最后一个点继续接, 不会在停着的地方堆点
      }
    }

    // ---- 距离门: 静止时不堆积点 ----
    if (!points_.empty() &&
        dist({points_.back().x, points_.back().y}, {pose->x, pose->y}) < min_dist_)
      return;

    points_.push_back(*pose);
    still_logged_ = false;
    publish_track();
  }

  // ======================== TF 查询 ========================
  std::optional<Pose> get_robot_pose() {
    // 只查 odom->robot_frame: 连续、不掺 map->odom 修正
    try {
      auto t = tf_buffer_->lookupTransform(
          odom_frame_, robot_frame_, tf2::TimePointZero, tf2::durationFromSec(0.3));
      double yaw = quat_to_yaw(t.transform.rotation.x, t.transform.rotation.y,
                               t.transform.rotation.z, t.transform.rotation.w);
      double sec = static_cast<double>(t.header.stamp.sec) +
                   static_cast<double>(t.header.stamp.nanosec) * 1e-9;
      return Pose{t.transform.translation.x, t.transform.translation.y, yaw, sec};
    } catch (const tf2::TransformException&) { return std::nullopt; }
  }

  // ======================== 完成并保存 ========================
  bool do_finish(std::string& out_msg) {
    size_t raw_count = points_.size();

    // ---- 抽稀: 每 <=path_point_spacing_ 米一个点, 原地转向段/拐点保留 ----
    // 只丢点不改点: 保留下来的点坐标和朝向与录制时完全一致
    const std::string coord_note = odom_frame_ + " 原生坐标 (未对齐)";
    simplified_ = path_geom::decimate_path(
        points_, path_point_spacing_, path_corner_tol_,
        inplace_keep_dist_, inplace_keep_yaw_);
    if (simplified_.size() < 2) simplified_ = points_;

    // 计算统计
    double total_len = 0.0;
    for (size_t i = 1; i < simplified_.size(); ++i)
      total_len += dist({simplified_[i].x, simplified_[i].y},
                        {simplified_[i-1].x, simplified_[i-1].y});

    double duration = 0.0;
    if (simplified_.size() >= 2)
      duration = simplified_.back().t - simplified_.front().t;

    RCLCPP_INFO(get_logger(),
                "📐 路径抽稀: %zu → %zu 点 (每≤%.1fm 一点, 原地转向段保留), "
                "%.2f m, %.1f s, %s",
                raw_count, simplified_.size(), path_point_spacing_,
                total_len, duration, coord_note.c_str());

    // 保存 YAML
    std::string yaml_path = save_yaml(simplified_, total_len, duration, coord_note);
    publish_saved_path();

    out_msg = "已保存: " + yaml_path +
              "\n坐标: " + coord_note +
              "\n原始点数: " + std::to_string(raw_count) +
              "\n抽稀后: " + std::to_string(simplified_.size()) +
              "\n总长: " + std::to_string(static_cast<int>(total_len)) + "m" +
              "\n时长: " + std::to_string(static_cast<int>(duration)) + "s";

    RCLCPP_INFO(get_logger(), "✅ 路径录制完成: %s", out_msg.c_str());
    log_event("录制完成, 原始点=" + std::to_string(raw_count) +
              " 抽稀点=" + std::to_string(simplified_.size()) +
              " 总长=" + std::to_string(total_len) + "m" +
              " 时长=" + std::to_string(duration) + "s" +
              " 坐标=" + coord_note +
              " 文件=" + saved_path_);
    return true;
  }

  // ======================== 保存 YAML ========================
  std::string save_yaml(const std::vector<Pose>& pts,
                        double total_len, double duration,
                        const std::string& coord_note) {
    std::string session = session_name_;
    if (session.empty()) {
      session = latest_session_dir(output_root_);
      if (session.empty()) {
        session = timestamp_str();
      }
    }
    std::string dir = output_root_ + "/" + session;
    std::string cmd = "mkdir -p \"" + dir + "\"";
    int ret = std::system(cmd.c_str());
    if (ret != 0) {
      RCLCPP_ERROR(get_logger(), "❌ 创建目录失败: %s (exit=%d)", dir.c_str(), ret);
    }

    std::string filename = "recorded_path_" + timestamp_str() + ".yaml";
    std::string path = dir + "/" + filename;

    RCLCPP_INFO(get_logger(), "写入文件: %s (output_root=%s session=%s)",
                path.c_str(), output_root_.c_str(), session.c_str());

    std::ofstream f(path);
    if (!f.is_open()) {
      RCLCPP_ERROR(get_logger(), "❌ 无法创建文件: %s", path.c_str());
      return path;
    }
    f << "# 录制路径 — teach-and-repeat 示教路径\n";
    f << "# session: " << session << "\n";
    f << "# 保存时间: " << timestamp_str() << "\n";
    f << "# 顶点数: " << pts.size() << "\n";
    f << "# 总长度: " << std::fixed << std::setprecision(2) << total_len << " m\n";
    f << "# 持续时间: " << std::fixed << std::setprecision(1) << duration << " s\n";
    f << "# 坐标来源: " << coord_note << "\n";
    f << "# 回放对齐: 由 path_loader 按当前定位做一次刚体变换后再跟踪 (见 align_mode)\n";
    f << "# 格式: [x, y, yaw, timestamp_sec]\n\n";
    f << "/* path_recorder */:\n";
    f << "  ros__parameters:\n";
    f << "    global_frame: \"" << odom_frame_ << "\"\n";
    f << "    robot_frame: \"" << robot_frame_ << "\"\n";
    f << "    recorded_path:\n";
    for (const auto& p : pts)
      f << "      - [" << std::fixed << std::setprecision(3)
        << p.x << ", " << p.y << ", " << p.yaw << ", "
        << std::setprecision(6) << p.t << "]\n";
    f.close();

    if (f.fail()) {
      RCLCPP_ERROR(get_logger(), "❌ 写入文件失败: %s", path.c_str());
    } else {
      saved_path_ = path;
      RCLCPP_INFO(get_logger(), "📁 路径保存至: %s (%zu 点)", path.c_str(), pts.size());
    }
    return path;
  }

  // ======================== 发布可视化 ========================
  void publish_track() {
    auto msg = nav_msgs::msg::Path();
    msg.header.stamp = now();
    msg.header.frame_id = odom_frame_;  // 实时轨迹就是 odom 原坐标
    for (const auto& p : points_) {
      geometry_msgs::msg::PoseStamped ps;
      ps.header = msg.header;
      ps.pose.position.x = p.x;
      ps.pose.position.y = p.y;
      ps.pose.position.z = 0.0;
      ps.pose.orientation.z = std::sin(p.yaw * 0.5);
      ps.pose.orientation.w = std::cos(p.yaw * 0.5);
      msg.poses.push_back(ps);
    }
    track_pub_->publish(msg);
  }

  void publish_saved_path() {
    const auto& pts = simplified_.empty() ? points_ : simplified_;
    if (pts.empty()) return;

    auto msg = nav_msgs::msg::Path();
    msg.header.stamp = now();
    msg.header.frame_id = odom_frame_;
    for (const auto& p : pts) {
      geometry_msgs::msg::PoseStamped ps;
      ps.header = msg.header;
      ps.pose.position.x = p.x;
      ps.pose.position.y = p.y;
      ps.pose.position.z = 0.0;
      ps.pose.orientation.z = std::sin(p.yaw * 0.5);
      ps.pose.orientation.w = std::cos(p.yaw * 0.5);
      msg.poses.push_back(ps);
    }
    saved_path_pub_->publish(msg);
  }

  // ======================== 日志 ========================
  void open_log() {
    std::string cmd = "mkdir -p \"" + log_dir_ + "\"";
    int ret = std::system(cmd.c_str());
    (void)ret;
    log_path_ = log_dir_ + "/nav_record_" + timestamp_str() + ".log";
    log_file_.open(log_path_);
    if (!log_file_.is_open()) {
      RCLCPP_WARN(get_logger(), "⚠️ 无法打开日志文件: %s", log_path_.c_str());
      return;
    }
    log_file_ << "# path_recorder 录制日志\n";
    log_file_ << "# 列: ts [EVT] 事件描述\n";
    log_file_.flush();
    RCLCPP_INFO(get_logger(), "📄 录制日志: %s", log_path_.c_str());
  }

  void log_event(const std::string& evt) {
    if (!log_enabled_ || !log_file_.is_open()) return;
    log_file_ << wall_time_str() << " [EVT] " << evt << "\n";
    log_file_.flush();
  }

  // ======================== 成员 ========================
  struct TimedPose { double t, x, y; };

  std::string robot_frame_, odom_frame_, output_root_, session_name_;
  double min_dist_, record_rate_;
  bool auto_record_;

  // 抽稀 (存盘时)
  double path_point_spacing_ = 5.0;    // 每 <= 这么多米一个路径点
  double path_corner_tol_ = 0.15;      // 偏离首尾弦超过它就先采拐点
  double inplace_keep_dist_ = 0.30;    // 原地转向: 段内点到段首最大位移
  double inplace_keep_yaw_ = 30.0;     // 原地转向: 段内累计转角下限 (deg)

  // 采点门控
  bool   record_only_when_moving_ = true;
  double min_record_speed_ = 0.05, still_time_ = 0.5, speed_window_ = 0.5;
  std::deque<TimedPose> speed_win_;
  double  still_acc_ = 0.0, last_query_t_ = 0.0;
  bool    still_logged_ = false;
  // 日志
  bool log_enabled_ = true;
  std::string log_dir_, log_path_;
  std::ofstream log_file_;
  bool recording_ = false, paused_ = false, finished_ = false;
  std::vector<Pose> points_;
  std::vector<Pose> simplified_;
  std::string saved_path_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr track_pub_, saved_path_pub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;

  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr
      srv_start_, srv_pause_toggle_, srv_finish_, srv_clear_, srv_get_path_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PathRecorderNode>());
  rclcpp::shutdown();
}
