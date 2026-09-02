//=============================================================================
// waypoint_docking_node.cpp — 多点临时停靠点编排器
//
// 维护一个停靠点列表, 依次导航到每个点并停靠指定时长.
// 复用 path_follower 作为底层执行器 (通过 /teach_path 话题 + 服务协作),
// 本节点只负责: 停靠点管理 + 分段编排 + 停靠计时.
//
// 停靠点来源 (两者都要):
//   - 遥控录点: 服务 ~/add_current 记录当前 TF 位姿
//   - YAML 编辑: ~/load 从文件加载, ~/save 保存到文件
//
// 服务:
//   ~/add_current   记录当前位姿为停靠点
//   ~/load          从 points_file 加载
//   ~/save          保存到 YAML
//   ~/list          返回停靠点 JSON
//   ~/clear         清空
//   ~/remove_last   删除最后一个
//   ~/start         开始依次停靠 (全部点)
//   ~/start_selected 选择指定序号停靠 (1-based, 如 [2,5,7])
//   ~/stop          停止整个流程
//   ~/skip          跳过当前停靠 (提前离开)
//   ~/pause         / ~/resume 暂停/恢复
//
// 发布:
//   ~/dock_markers  (visualization_msgs::MarkerArray) 停靠点可视化
//   ~/status        (std_msgs::String) 状态文字
//
// 状态机: IDLE → MOVING → DOCKING → MOVING → ... → FINISHED
//=============================================================================

#include <algorithm>
#include <cmath>
#include <ctime>
#include <fstream>
#include <iomanip>
#include <optional>
#include <sstream>
#include <string>
#include <vector>
#include <sys/stat.h>
#include <dirent.h>

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <fastlio_nav2_localization/srv/start_selected.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

// ==================================================================
// 工具函数
// ==================================================================
static inline double quat_to_yaw(double x, double y, double z, double w) {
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
// WaypointDockingNode
// ==================================================================
using StartSelected = fastlio_nav2_localization::srv::StartSelected;

class WaypointDockingNode : public rclcpp::Node {
public:
  struct DockPoint { double x, y, yaw, stay_sec; };
  struct Pose { double x, y, yaw; };
  enum class State { IDLE, MOVING, DOCKING, PAUSED, FINISHED };

  WaypointDockingNode() : Node("waypoint_docking") {
    // ---- 参数 ----
    robot_frame_  = declare_parameter<std::string>("robot_frame", "base_footprint");
    global_frame_ = declare_parameter<std::string>("global_frame", "map");
    points_file_  = declare_parameter<std::string>("points_file", "");
    route_file_   = declare_parameter<std::string>("route_file", "");
    arrive_tol_   = declare_parameter<double>("arrive_tolerance", 0.2);
    default_stay_ = declare_parameter<double>("default_stay_sec", 5.0);
    dock_rate_    = declare_parameter<double>("dock_rate", 10.0);
    output_root_  = declare_parameter<std::string>(
        "output_dir", std::string(getenv("HOME")) + "/cleaner/mapping_sessions");
    session_name_ = declare_parameter<std::string>("session_name", "");

    // ---- TF ----
    tf_buffer_   = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    // ---- 发布 ----
    markers_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("~/dock_markers", 10);
    status_pub_  = create_publisher<std_msgs::msg::String>("~/status", 10);
    // 底层 path_follower 订阅的路径话题 (transient_local 保证晚订阅也能收到)
    teach_path_pub_ = create_publisher<nav_msgs::msg::Path>(
        "teach_path", rclcpp::QoS(rclcpp::KeepLast(1)).transient_local());

    // ---- path_follower 服务客户端 (fire-and-forget, 不阻塞等待响应) ----
    follower_stop_cli_  = create_client<std_srvs::srv::Trigger>("/path_follower/stop");
    follower_pause_cli_ = create_client<std_srvs::srv::Trigger>("/path_follower/pause");
    follower_resume_cli_ = create_client<std_srvs::srv::Trigger>("/path_follower/resume");

    // ---- 服务 ----
    using std::placeholders::_1; using std::placeholders::_2;
    srv_add_current_ = create_service<std_srvs::srv::Trigger>("~/add_current",
        std::bind(&WaypointDockingNode::add_current_cb, this, _1, _2));
    srv_load_  = create_service<std_srvs::srv::Trigger>("~/load",
        std::bind(&WaypointDockingNode::load_cb, this, _1, _2));
    srv_save_  = create_service<std_srvs::srv::Trigger>("~/save",
        std::bind(&WaypointDockingNode::save_cb, this, _1, _2));
    srv_list_  = create_service<std_srvs::srv::Trigger>("~/list",
        std::bind(&WaypointDockingNode::list_cb, this, _1, _2));
    srv_clear_ = create_service<std_srvs::srv::Trigger>("~/clear",
        std::bind(&WaypointDockingNode::clear_cb, this, _1, _2));
    srv_remove_last_ = create_service<std_srvs::srv::Trigger>("~/remove_last",
        std::bind(&WaypointDockingNode::remove_last_cb, this, _1, _2));
    srv_start_ = create_service<std_srvs::srv::Trigger>("~/start",
        std::bind(&WaypointDockingNode::start_cb, this, _1, _2));
    srv_start_selected_ = create_service<StartSelected>("~/start_selected",
        std::bind(&WaypointDockingNode::start_selected_cb, this, _1, _2));
    srv_stop_  = create_service<std_srvs::srv::Trigger>("~/stop",
        std::bind(&WaypointDockingNode::stop_cb, this, _1, _2));
    srv_skip_  = create_service<std_srvs::srv::Trigger>("~/skip",
        std::bind(&WaypointDockingNode::skip_cb, this, _1, _2));
    srv_pause_ = create_service<std_srvs::srv::Trigger>("~/pause",
        std::bind(&WaypointDockingNode::pause_cb, this, _1, _2));
    srv_resume_ = create_service<std_srvs::srv::Trigger>("~/resume",
        std::bind(&WaypointDockingNode::resume_cb, this, _1, _2));

    // ---- 状态机循环 ----
    int ms = static_cast<int>(1000.0 / dock_rate_);
    timer_ = create_wall_timer(std::chrono::milliseconds(ms),
                               std::bind(&WaypointDockingNode::dock_loop, this));

    // ---- 启动时若指定了文件则自动加载 ----
    if (!route_file_.empty()) {
      load_route(route_file_);
    }
    if (!points_file_.empty()) {
      load_from_file(points_file_);
    }
    if (!route_.empty() && !points_.empty()) {
      snap_dock_points_to_route();
    }

    std::string route_note = route_.empty()
        ? "" : (std::to_string(route_.size()) + " 点路线 + ");
    RCLCPP_INFO(get_logger(),
      "WaypointDocking 就绪 — %zu 个停靠点, %s到达判定 %.2fm, 默认停靠 %.1fs",
      points_.size(), route_note.c_str(), arrive_tol_, default_stay_);
  }

private:
  // ======================== 服务回调 ========================
  void add_current_cb(const std_srvs::srv::Trigger::Request::SharedPtr,
                      std_srvs::srv::Trigger::Response::SharedPtr res) {
    auto pose = get_pose();
    if (!pose) {
      res->success = false; res->message = "TF 查询失败 (map→base_footprint 不存在?)"; return;
    }
    DockPoint p{pose->x, pose->y, pose->yaw, default_stay_};
    points_.push_back(p);
    publish_markers();
    res->success = true;
    std::ostringstream ss;
    ss << std::fixed << std::setprecision(2);
    ss << "已添加停靠点 #" << points_.size() << " (" << pose->x << ", "
       << pose->y << ", yaw=" << pose->yaw << ") 停靠 "
       << std::to_string((int)default_stay_) << "s";
    res->message = ss.str();
    RCLCPP_INFO(get_logger(), "➕ %s", res->message.c_str());
  }

  void load_cb(const std_srvs::srv::Trigger::Request::SharedPtr,
               std_srvs::srv::Trigger::Response::SharedPtr res) {
    if (points_file_.empty()) {
      res->success = false; res->message = "未指定 points_file 参数"; return;
    }
    if (load_from_file(points_file_)) {
      res->success = true;
      res->message = "已加载 " + std::to_string(points_.size()) + " 个停靠点";
    } else {
      res->success = false; res->message = "加载失败: " + points_file_;
    }
  }

  void save_cb(const std_srvs::srv::Trigger::Request::SharedPtr,
               std_srvs::srv::Trigger::Response::SharedPtr res) {
    std::string path = save_to_yaml();
    if (path.empty()) {
      res->success = false; res->message = "保存失败 (停靠点为空?)"; return;
    }
    res->success = true; res->message = "已保存: " + path;
  }

  void list_cb(const std_srvs::srv::Trigger::Request::SharedPtr,
               std_srvs::srv::Trigger::Response::SharedPtr res) {
    res->success = true;
    res->message = to_json();
  }

  void clear_cb(const std_srvs::srv::Trigger::Request::SharedPtr,
                std_srvs::srv::Trigger::Response::SharedPtr res) {
    if (state_ != State::IDLE && state_ != State::FINISHED) {
      res->success = false; res->message = "请先 ~/stop 再清空"; return;
    }
    points_.clear();
    publish_markers();
    res->success = true; res->message = "已清空";
  }

  void remove_last_cb(const std_srvs::srv::Trigger::Request::SharedPtr,
                      std_srvs::srv::Trigger::Response::SharedPtr res) {
    if (points_.empty()) {
      res->success = false; res->message = "列表已空"; return;
    }
    points_.pop_back();
    publish_markers();
    res->success = true; res->message = "已删除最后一个, 剩余 " + std::to_string(points_.size());
  }

  void start_cb(const std_srvs::srv::Trigger::Request::SharedPtr,
                std_srvs::srv::Trigger::Response::SharedPtr res) {
    std::vector<int> all;
    for (size_t i = 0; i < points_.size(); ++i) all.push_back(static_cast<int>(i));
    std::string err = do_start(all);
    if (!err.empty()) { res->success = false; res->message = err; return; }
    res->success = true;
    res->message = "开始停靠流程, 共 " + std::to_string(points_.size()) + " 个点";
    RCLCPP_INFO(get_logger(), "▶ %s", res->message.c_str());
  }

  void start_selected_cb(const StartSelected::Request::SharedPtr req,
                         StartSelected::Response::SharedPtr res) {
    if (points_.empty()) {
      res->success = false; res->message = "没有停靠点, 请先 ~/add_current 或 ~/load"; return;
    }
    if (req->indices.empty()) {
      res->success = false; res->message = "indices 为空, 请指定至少一个停靠点序号 (1-based)"; return;
    }
    // 校验 + 转 0-based + 去重 (保序)
    std::vector<int> sel;
    std::vector<bool> seen(points_.size(), false);
    for (int idx : req->indices) {
      if (idx < 1 || idx > static_cast<int>(points_.size())) {
        std::ostringstream ss;
        ss << "序号 " << idx << " 越界 (共 " << points_.size()
           << " 个点, 范围 1~" << points_.size() << ")";
        res->success = false; res->message = ss.str(); return;
      }
      if (seen[idx - 1]) continue;
      seen[idx - 1] = true;
      sel.push_back(idx - 1);
    }
    std::string err = do_start(sel);
    if (!err.empty()) { res->success = false; res->message = err; return; }
    res->success = true;
    std::ostringstream ss;
    ss << "开始停靠流程, 选中 " << sel.size() << " 个点: [";
    for (size_t i = 0; i < sel.size(); ++i) { if (i) ss << ", "; ss << sel[i] + 1; }
    ss << "]";
    res->message = ss.str();
    RCLCPP_INFO(get_logger(), "▶ %s", res->message.c_str());
  }

  // 公共启动逻辑: indices 为要执行的停靠点索引 (0-based, 指向 points_).
  // 返回空字符串 = 成功; 非空 = 错误原因.
  std::string do_start(const std::vector<int>& indices) {
    if (points_.empty()) return "没有停靠点, 请先 ~/add_current 或 ~/load";
    if (state_ != State::IDLE && state_ != State::FINISHED) return "已在运行中, 请先 ~/stop";
    if (indices.empty()) return "执行列表为空";
    active_indices_ = indices;
    active_pos_ = 0;
    current_idx_ = active_indices_[0];
    enter_moving(points_[current_idx_]);
    return "";
  }

  void stop_cb(const std_srvs::srv::Trigger::Request::SharedPtr,
               std_srvs::srv::Trigger::Response::SharedPtr res) {
    state_ = State::IDLE;
    std::string m;
    call_follower(follower_stop_cli_, m);
    publish_status("已停止");
    res->success = true; res->message = "已停止";
  }

  void skip_cb(const std_srvs::srv::Trigger::Request::SharedPtr,
               std_srvs::srv::Trigger::Response::SharedPtr res) {
    if (state_ != State::DOCKING) {
      res->success = false; res->message = "不在停靠中 (当前状态: " + state_name() + ")"; return;
    }
    next_point();
    res->success = true; res->message = "已跳过停靠, 前往下一个点";
    RCLCPP_INFO(get_logger(), "⏭ 跳过停靠");
  }

  void pause_cb(const std_srvs::srv::Trigger::Request::SharedPtr,
                std_srvs::srv::Trigger::Response::SharedPtr res) {
    if (state_ != State::MOVING && state_ != State::DOCKING) {
      res->success = false; res->message = "无法暂停 (状态: " + state_name() + ")"; return;
    }
    state_before_pause_ = state_;
    state_ = State::PAUSED;
    std::string m;
    call_follower(follower_pause_cli_, m);
    publish_status("已暂停");
    res->success = true; res->message = "已暂停";
  }

  void resume_cb(const std_srvs::srv::Trigger::Request::SharedPtr,
                 std_srvs::srv::Trigger::Response::SharedPtr res) {
    if (state_ != State::PAUSED) {
      res->success = false; res->message = "未暂停"; return;
    }
    state_ = state_before_pause_;
    std::string m;
    call_follower(follower_resume_cli_, m);
    if (state_ == State::DOCKING) dock_start_ = now();  // 重计停靠时长
    publish_status("已恢复");
    res->success = true; res->message = "已恢复";
  }

  // ======================== 状态机循环 ========================
  void dock_loop() {
    if (state_ == State::IDLE || state_ == State::PAUSED || state_ == State::FINISHED)
      return;

    switch (state_) {
      case State::MOVING: {
        // path_follower 靠 auto_start 收到 /teach_path 自动开始跟踪,
        // 这里只做到达判定 (path_follower 到终点会自动 FINISHED 停住).
        auto pose = get_pose();
        if (!pose) return;
        double d = dist(pose->x, pose->y, target_.x, target_.y);
        // 只判位置 (与底层 path_follower 一致), 不判车头朝向, 避免 yaw 误差导致卡住不去下一个点.
        if (d < arrive_tol_) {
          // 到达 → 停靠
          state_ = State::DOCKING;
          dock_start_ = now();
          publish_status("停靠中 #" + std::to_string(current_idx_ + 1));
          RCLCPP_INFO(get_logger(), "🅿 到达停靠点 #%d, 停靠 %.1fs",
                      current_idx_ + 1, current_stay_sec());
        }
        break;
      }
      case State::DOCKING: {
        double elapsed = (now() - dock_start_).seconds();
        if (elapsed >= current_stay_sec()) {
          next_point();
        }
        break;
      }
      default:
        break;
    }
  }

  // ======================== 状态转换 ========================
  void enter_moving(const DockPoint& target) {
    target_ = target;
    state_ = State::MOVING;
    publish_path_to(target);
    publish_status("前往停靠点 #" + std::to_string(current_idx_ + 1));
    publish_markers();
  }

  void next_point() {
    active_pos_++;
    if (active_pos_ >= static_cast<int>(active_indices_.size())) {
      state_ = State::FINISHED;
      publish_status("全部停靠完成");
      RCLCPP_INFO(get_logger(), "✅ 全部停靠点完成");
      return;
    }
    current_idx_ = active_indices_[active_pos_];
    enter_moving(points_[current_idx_]);
    RCLCPP_INFO(get_logger(), "➡ 前往停靠点 #%d", current_idx_ + 1);
  }

  double current_stay_sec() const {
    double s = points_[current_idx_].stay_sec;
    return (s > 0.0) ? s : default_stay_;
  }

  // ======================== path_follower 交互 ========================
  void publish_path_to(const DockPoint& target) {
    auto pose = get_pose();
    if (!pose) return;

    nav_msgs::msg::Path path;
    path.header.stamp = now();
    path.header.frame_id = global_frame_;

    // 有完整路线 → 沿路线走子段 (复现真实弯道/绕障); 无路线 → 2 点直线.
    if (!route_.empty()) {
      if (dock_route_idx_.size() != points_.size()) snap_dock_points_to_route();
      size_t to = dock_route_idx_[current_idx_];

      // 起点 = 当前位姿, 路线子段从机器人当前位置沿路线向前走.
      // 不能用"上一个停靠点吸附到的路线顶点"作为起点: 上一个停靠点可能落在路线线段中间,
      // 吸附到线段起点顶点后, 该顶点在机器人身后, 会导致路径先回头 180° 再折返 (绕圈).
      size_t from = route_index_after_pose(*pose, to);

      append_pose(path, pose->x, pose->y, pose->yaw);
      for (size_t i = from; i <= to && i < route_.size(); ++i) {
        append_pose(path, route_[i].x, route_[i].y, route_[i].yaw);
      }
      // 终点 = 停靠点精确坐标 (对齐朝向).
      append_pose(path, target.x, target.y, target.yaw);
      teach_path_pub_->publish(path);
      return;
    }

    // 直线模式 (无路线)
    append_pose(path, pose->x, pose->y, pose->yaw);
    append_pose(path, target.x, target.y, target.yaw);
    teach_path_pub_->publish(path);
  }

  static void append_pose(nav_msgs::msg::Path& path, double x, double y, double yaw) {
    geometry_msgs::msg::PoseStamped ps;
    ps.header = path.header;
    ps.pose.position.x = x;
    ps.pose.position.y = y;
    ps.pose.orientation = yaw_to_quat(yaw);
    path.poses.push_back(ps);
  }

  // fire-and-forget: 只发请求不阻塞等响应.
  // (单线程 executor 里同步 wait_for 会收不到响应导致反复重发, 见 dock_loop)
  bool call_follower(rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr cli,
                     std::string& msg) {
    if (!cli->service_is_ready()) {
      msg = "服务不可用";
      return false;
    }
    auto req = std::make_shared<std_srvs::srv::Trigger::Request>();
    cli->async_send_request(req);
    msg = "已发送";
    return true;
  }

  // ======================== TF 查询 ========================
  std::optional<Pose> get_pose() {
    try {
      auto t = tf_buffer_->lookupTransform(
          global_frame_, robot_frame_, tf2::TimePointZero, tf2::durationFromSec(0.3));
      Pose p;
      p.x = t.transform.translation.x;
      p.y = t.transform.translation.y;
      p.yaw = quat_to_yaw(t.transform.rotation.x, t.transform.rotation.y,
                          t.transform.rotation.z, t.transform.rotation.w);
      return p;
    } catch (const tf2::TransformException&) { return std::nullopt; }
  }

  // ======================== YAML 加载/保存 ========================
  // 加载完整路线 (path_recorder 生成的 recorded_path YAML).
  bool load_route(const std::string& path) {
    std::ifstream f(path);
    if (!f.is_open()) return false;
    route_.clear();
    std::string line;
    while (std::getline(f, line)) {
      // recorded_path 条目: "- [x, y, yaw, timestamp_sec]"
      size_t lb = line.find('[');
      size_t rb = line.find(']');
      if (lb == std::string::npos || rb == std::string::npos || rb <= lb) continue;
      std::string inner = line.substr(lb + 1, rb - lb - 1);
      std::vector<double> vals;
      std::stringstream ss(inner);
      std::string tok;
      while (std::getline(ss, tok, ',')) {
        try { vals.push_back(std::stod(tok)); }
        catch (...) { continue; }
      }
      if (vals.size() < 3) continue;
      route_.push_back({vals[0], vals[1], vals[2]});
    }
    RCLCPP_INFO(get_logger(), "🛣 加载路线 %zu 点: %s", route_.size(), path.c_str());
    return !route_.empty();
  }

  // 把每个停靠点映射到路线上最近点的索引.
  void snap_dock_points_to_route() {
    dock_route_idx_.assign(points_.size(), 0);
    for (size_t i = 0; i < points_.size(); ++i) {
      size_t best = 0;
      double bd = 1e18;
      for (size_t j = 0; j < route_.size(); ++j) {
        double d = dist(points_[i].x, points_[i].y, route_[j].x, route_[j].y);
        if (d < bd) { bd = d; best = j; }
      }
      dock_route_idx_[i] = best;
    }
    RCLCPP_INFO(get_logger(), "🔗 已把 %zu 个停靠点映射到路线", points_.size());
  }

  // 找路线中应从机器人当前位置之后开始跟随的第一个顶点索引.
  // 取离机器人最近的路线线段 (i,i+1) 的前向端点 i+1, 避免路径回头去机器人身后的顶点
  // (纯跟踪追车后的点会 180° 折返/绕圈).
  size_t route_index_after_pose(const Pose& pose, size_t to) const {
    if (to == 0 || route_.size() < 2) return 0;
    size_t best_i = 0;
    double best_d2 = 1e18;
    for (size_t i = 0; i < to && i + 1 < route_.size(); ++i) {
      double d2 = point_seg_dist2(pose.x, pose.y,
                                  route_[i].x, route_[i].y,
                                  route_[i + 1].x, route_[i + 1].y);
      if (d2 < best_d2) { best_d2 = d2; best_i = i; }
    }
    return std::min(best_i + 1, to);
  }

  // 点到线段的最短距离平方.
  static double point_seg_dist2(double px, double py,
                                double ax, double ay, double bx, double by) {
    double abx = bx - ax, aby = by - ay;
    double apx = px - ax, apy = py - ay;
    double len2 = abx * abx + aby * aby;
    double t = (len2 > 1e-12) ? (apx * abx + apy * aby) / len2 : 0.0;
    t = std::max(0.0, std::min(1.0, t));
    double dx = px - (ax + t * abx), dy = py - (ay + t * aby);
    return dx * dx + dy * dy;
  }

  bool load_from_file(const std::string& path) {
    std::ifstream f(path);
    if (!f.is_open()) return false;

    points_.clear();
    std::string line;
    while (std::getline(f, line)) {
      // route_file 字段: 顺带加载完整路线
      if (line.find("route_file:") != std::string::npos) {
        size_t a = line.find('"');
        size_t b = line.rfind('"');
        if (a != std::string::npos && b != std::string::npos && b > a) {
          std::string rf = line.substr(a + 1, b - a - 1);
          if (!rf.empty()) { route_file_ = rf; load_route(rf); }
        }
        continue;
      }
      // 找 "- [x, y, yaw, stay]" 或 "- [x, y, yaw]"
      size_t lb = line.find('[');
      size_t rb = line.find(']');
      if (lb == std::string::npos || rb == std::string::npos || rb <= lb) continue;

      std::string inner = line.substr(lb + 1, rb - lb - 1);
      // 用逗号分割
      std::vector<double> vals;
      std::stringstream ss(inner);
      std::string tok;
      while (std::getline(ss, tok, ',')) {
        try { vals.push_back(std::stod(tok)); }
        catch (...) { continue; }
      }
      if (vals.size() < 3) continue;

      DockPoint p{vals[0], vals[1], vals[2],
                  (vals.size() >= 4) ? vals[3] : default_stay_};
      points_.push_back(p);
    }
    if (!route_.empty() && !points_.empty()) snap_dock_points_to_route();
    publish_markers();
    RCLCPP_INFO(get_logger(), "📂 加载 %zu 个停靠点: %s", points_.size(), path.c_str());
    return true;
  }

  std::string save_to_yaml() {
    if (points_.empty()) return "";

    std::string session = session_name_;
    if (session.empty()) {
      session = latest_session_dir(output_root_);
      if (session.empty()) session = timestamp_str();
    }
    std::string dir = output_root_ + "/" + session;
    std::string cmd = "mkdir -p " + dir;
    int mk_ret = std::system(cmd.c_str());
    (void)mk_ret;

    std::string path = dir + "/dock_points_" + timestamp_str() + ".yaml";
    std::ofstream f(path);
    f << "# 停靠点列表 — 由 waypoint_docking 保存\n";
    f << "# session: " << session << "\n";
    f << "# 格式: [x, y, yaw, stay_sec]\n\n";
    f << "waypoint_docking:\n";
    f << "  ros__parameters:\n";
    f << "    global_frame: \"" << global_frame_ << "\"\n";
    f << "    default_stay_sec: " << default_stay_ << "\n";
    if (!route_file_.empty())
      f << "    route_file: \"" << route_file_ << "\"\n";
    f << "    dock_points:\n";
    for (const auto& p : points_)
      f << "      - [" << std::fixed << std::setprecision(3)
        << p.x << ", " << p.y << ", " << p.yaw << ", "
        << p.stay_sec << "]\n";
    f.close();
    RCLCPP_INFO(get_logger(), "📁 停靠点已保存: %s", path.c_str());
    return path;
  }

  std::string to_json() const {
    std::ostringstream ss;
    ss << std::fixed << std::setprecision(3);
    ss << "{\"count\":" << points_.size() << ", \"points\":[";
    for (size_t i = 0; i < points_.size(); ++i) {
      if (i) ss << ", ";
      ss << "[" << points_[i].x << ", " << points_[i].y << ", "
         << points_[i].yaw << ", " << points_[i].stay_sec << "]";
    }
    ss << "]}";
    return ss.str();
  }

  // ======================== 可视化 ========================
  void publish_markers() {
    visualization_msgs::msg::MarkerArray arr;

    // 停靠点球体列表
    visualization_msgs::msg::Marker spheres;
    spheres.header.stamp = now();
    spheres.header.frame_id = global_frame_;
    spheres.ns = "dock_points";
    spheres.id = 0;
    spheres.type = visualization_msgs::msg::Marker::SPHERE_LIST;
    spheres.action = visualization_msgs::msg::Marker::ADD;
    spheres.scale.x = spheres.scale.y = spheres.scale.z = 0.15;
    spheres.color.r = 1.0; spheres.color.g = 0.6; spheres.color.b = 0.0; spheres.color.a = 0.9;

    // 序号文字
    visualization_msgs::msg::Marker texts;
    texts.header = spheres.header;
    texts.ns = "dock_labels";
    texts.id = 0;
    texts.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    texts.action = visualization_msgs::msg::Marker::ADD;
    texts.scale.z = 0.4;
    texts.color.r = 1.0; texts.color.g = 1.0; texts.color.b = 1.0; texts.color.a = 1.0;

    for (size_t i = 0; i < points_.size(); ++i) {
      geometry_msgs::msg::Point pt;
      pt.x = points_[i].x; pt.y = points_[i].y; pt.z = 0.1;
      spheres.points.push_back(pt);

      visualization_msgs::msg::Marker t = texts;
      t.id = static_cast<int>(i);
      t.pose.position.x = points_[i].x;
      t.pose.position.y = points_[i].y;
      t.pose.position.z = 0.3;
      t.text = std::to_string(i + 1) +
               ((i == static_cast<size_t>(current_idx_) &&
                 (state_ == State::MOVING || state_ == State::DOCKING))
                    ? " ◀" : "");
      arr.markers.push_back(t);
    }

    arr.markers.push_back(spheres);
    markers_pub_->publish(arr);
  }

  void publish_status(const std::string& s) {
    auto msg = std_msgs::msg::String();
    msg.data = s;
    status_pub_->publish(msg);
  }

  // ======================== 工具 ========================
  static double dist(double x1, double y1, double x2, double y2) {
    return std::hypot(x2 - x1, y2 - y1);
  }

  static geometry_msgs::msg::Quaternion yaw_to_quat(double yaw) {
    geometry_msgs::msg::Quaternion q;
    q.z = std::sin(yaw * 0.5);
    q.w = std::cos(yaw * 0.5);
    return q;
  }

  std::string state_name() const {
    switch (state_) {
      case State::IDLE: return "IDLE";
      case State::MOVING: return "MOVING";
      case State::DOCKING: return "DOCKING";
      case State::PAUSED: return "PAUSED";
      case State::FINISHED: return "FINISHED";
    }
    return "?";
  }

  // ======================== 成员 ========================
  std::string robot_frame_, global_frame_, points_file_, route_file_, output_root_, session_name_;
  double arrive_tol_, default_stay_, dock_rate_;

  std::vector<DockPoint> points_;
  std::vector<Pose> route_;               // 完整路线 (route_file 加载)
  std::vector<size_t> dock_route_idx_;    // 每个停靠点在 route_ 中的最近索引
  std::vector<int> active_indices_;   // 本次执行要去的点 (0-based, 指向 points_)
  int active_pos_ = 0;                // 在 active_indices_ 里的当前位置
  int current_idx_ = 0;               // points_ 里的当前点索引 (显示/访问用)
  DockPoint target_{0, 0, 0, 0};

  State state_ = State::IDLE;
  State state_before_pause_ = State::IDLE;
  rclcpp::Time dock_start_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr markers_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr teach_path_pub_;

  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr
      follower_stop_cli_, follower_pause_cli_, follower_resume_cli_;

  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr
      srv_add_current_, srv_load_, srv_save_, srv_list_, srv_clear_,
      srv_remove_last_, srv_start_, srv_stop_, srv_skip_, srv_pause_, srv_resume_;
  rclcpp::Service<StartSelected>::SharedPtr srv_start_selected_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<WaypointDockingNode>());
  rclcpp::shutdown();
}
