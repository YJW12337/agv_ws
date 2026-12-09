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

static inline double normalize_angle(double a) {
  while (a > M_PI) a -= 2.0 * M_PI;
  while (a < -M_PI) a += 2.0 * M_PI;
  return a;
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
    // base_link 而不是 base_footprint：URDF 里两帧 origin 都是 0 0 0 完全重合，但
    // FAST-LIO 当 odom 时 odom->base_link 是动态发布，base_footprint 会从 tf 树里消失，
    // 用它所有 TF 查询都会失败（报错文案里还写着 map→base_footprint 不存在）。
    robot_frame_  = declare_parameter<std::string>("robot_frame", "base_link");
    global_frame_ = declare_parameter<std::string>("global_frame", "map");
    points_file_  = declare_parameter<std::string>("points_file", "");
    route_file_   = declare_parameter<std::string>("route_file", "");
    // 2026-12-04 用户要求：停靠点到站只看「2.0 m 内 + 朝向 ±10°」，不再强制先停稳
    // 2 s。停稳与否交给 BEVPlace 的 docking_correction_require_stationary 在纠偏侧
    // 把关（没停稳会 waiting_stop，停稳后又动才 abort_moving）。
    // 1.0→1.5→2.0：path_follower 按进度判到达，实测会停在距目标 1.04 m 处；1.5 m
    // 留的余量仍偏小，用户要求放到 2.0 m。
    arrive_tol_   = declare_parameter<double>("arrive_tolerance", 2.0);
    arrive_yaw_tol_ = declare_parameter<double>("arrive_yaw_tolerance", 10.0 * M_PI / 180.0);  // 到达朝向容差 (rad) ±10°
    // 可选「宽松到达」：follower 停在圈外、但已停稳 arrive_settle_sec 秒时也认。
    // 默认 0 = 关闭；用户现在要的 2.0 m/10° 由上面的 arrive_tolerance 直接覆盖。
    arrive_loose_tol_  = declare_parameter<double>("arrive_loose_tolerance", 0.0);
    arrive_settle_sec_ = declare_parameter<double>("arrive_settle_sec", 2.0);
    default_stay_ = declare_parameter<double>("default_stay_sec", 5.0);
    dock_rate_    = declare_parameter<double>("dock_rate", 10.0);
    // 最后一个停靠点停靠完成后, 是否继续沿录制路线走到路线终点 (收尾段).
    // 关掉 = 老行为: 末点停完直接 FINISHED, 路线剩余部分不走.
    continue_to_route_end_ = declare_parameter<bool>("continue_to_route_end", true);
    output_root_  = declare_parameter<std::string>(
        "output_dir", std::string(getenv("HOME")) + "/cleaner/mapping_sessions");
    session_name_ = declare_parameter<std::string>("session_name", "");

    // ---- 到站后等 BEVPlace 纠偏做完再开始停靠计时 ----
    // 不等的话车会在纠偏还没收敛时就开走, BEVPlace 侧一看到移动就 abort_moving,
    // 这次纠偏等于白做 (而且 map->odom 可能刚被改到一半).
    wait_for_correction_ = declare_parameter<bool>("wait_for_correction", true);
    correction_wait_timeout_ =
        declare_parameter<double>("correction_wait_timeout_sec", 60.0);
    bevplace_status_topic_ = declare_parameter<std::string>(
        "bevplace_status_topic", "/fastlio_nav2/bevplace/status");
    // 分段录制时每段的终点和下一段的起点是同一个物理位置: 距离 <= 这个值的
    // 相邻停靠点合并成一个 (否则会在同一个地方连停两次、连纠偏两次). <=0 关闭.
    merge_dock_dist_ = declare_parameter<double>("merge_dock_dist", 0.30);

    // ---- TF ----
    tf_buffer_   = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    // ---- 发布 ----
    markers_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("~/dock_markers", 10);
    status_pub_  = create_publisher<std_msgs::msg::String>("~/status", 10);
    // 底层 path_follower 订阅的路径话题 (transient_local 保证晚订阅也能收到)
    teach_path_pub_ = create_publisher<nav_msgs::msg::Path>(
        "teach_path", rclcpp::QoS(rclcpp::KeepLast(1)).transient_local());

    // BEVPlace 状态: 只用来判断"这一轮停靠纠偏结束没有".
    // 关键字符串见 bevplace_relocalization_node.py:
    //   "docking_correction start ..."  → 新一轮开始
    //   "docking_correction accept ..." → 成功收工 (中位数窗口已定稿)
    //   "docking_correction end reason=..." / "docking_correction skip ..." → 收工
    //   注: "accept" 以前不在这个集合里, 导致每次成功都打「没收到停靠纠偏结果」的假警告.
    bevplace_status_sub_ = create_subscription<std_msgs::msg::String>(
        bevplace_status_topic_, rclcpp::QoS(50),
        [this](std_msgs::msg::String::SharedPtr msg) {
          const std::string& t = msg->data;
          if (t.find("docking_correction start") != std::string::npos) {
            correction_seen_ = false;   // 新一轮开始: 清掉上一轮的完成标记
            correction_note_.clear();
          } else if (t.find("docking_correction accept") != std::string::npos ||
                     t.find("docking_correction end") != std::string::npos ||
                     t.find("docking_correction skip") != std::string::npos) {
            correction_seen_ = true;
            correction_note_ = t;
          } else if (t.find("docking_correction sampling") != std::string::npos) {
            // 中位数窗口还在采样 (verifier 已采纳但未定稿): 只记备注, 不算收工.
            correction_note_ = t;
          }
          // "already_running" 不处理: 说明还有一轮在跑, 等它自己的 end.
        });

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
    // 路线还在 odom 原坐标时先别映射停靠点 (坐标系不同), 等 ensure_route_aligned 之后
    if (!route_.empty() && !points_.empty() && route_aligned_) {
      snap_dock_points_to_route();
    }

    std::string route_note = route_.empty()
        ? "" : (std::to_string(route_.size()) + " 点路线 + ");
    std::string end_note = (continue_to_route_end_ && !route_.empty())
        ? ", 末点后继续沿路线到终点" : "";
    RCLCPP_INFO(get_logger(),
      "WaypointDocking 就绪 — %zu 个停靠点, %s到达判定 %.2fm / ±%.0f°, 默认停靠 %.1fs%s",
      points_.size(), route_note.c_str(), arrive_tol_,
      arrive_yaw_tol_ * 180.0 / M_PI, default_stay_, end_note.c_str());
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
    // 路线还是 odom 原坐标时不能起步, 否则发的路径是错的坐标系
    if (!ensure_route_aligned())
      return "还没拿到 TF, 路线无法对齐到 " + global_frame_ + ", 请确认定位已起来后重试";
    active_indices_ = indices;
    active_pos_ = 0;
    current_idx_ = active_indices_[0];
    enter_moving(points_[current_idx_]);
    return "";
  }

  void stop_cb(const std_srvs::srv::Trigger::Request::SharedPtr,
               std_srvs::srv::Trigger::Response::SharedPtr res) {
    state_ = State::IDLE;
    final_leg_ = false;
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
    if (state_ == State::DOCKING) {  // 重计停靠时长 (以及纠偏等待的时限)
      dock_start_ = now();
      stay_start_ = now();
    }
    publish_status("已恢复");
    res->success = true; res->message = "已恢复";
  }

  // ======================== 状态机循环 ========================
  void dock_loop() {
    // 一拿到 TF 就把路线从 odom 搬到 map (只做一次)
    if (!route_.empty() && !ensure_route_aligned()) {
      if (state_ != State::IDLE) return;  // 正在跑就更不能拿错坐标系的路线动
    }
    if (state_ == State::IDLE || state_ == State::PAUSED || state_ == State::FINISHED)
      return;

    switch (state_) {
      case State::MOVING: {
        // path_follower 靠 auto_start 收到 /teach_path 自动开始跟踪,
        // 这里只做到达判定 (path_follower 到终点会自动 FINISHED 停住).
        auto pose = get_pose();
        if (!pose) {
          // 以前这里静默 return: TF 一断就再也不做到达判定，日志上完全看不出来
          // （2026-11-27 两轮都在第 6 个停靠点"前往"之后再无任何输出，车停在
          // 0.51 m 圈外也不触发纠偏）。至少留一条限流告警。
          RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 2000,
            "查不到 TF %s→%s，到达判定暂停 (follower 已停也不会有停靠/纠偏)",
            global_frame_.c_str(), robot_frame_.c_str());
          return;
        }
        double d = dist(pose->x, pose->y, target_.x, target_.y);
        double yaw_err = std::abs(normalize_angle(target_.yaw - pose->yaw));
        // 停稳检测（只给下面的宽松到达判定用）：位置/朝向离开 2 s 窗口的锚点超过阈值就重置，
        // 车停住后锚点不再变，累计够 arrive_settle_sec 才算「停稳」。
        if (!settle_valid_ ||
            dist(pose->x, pose->y, settle_pose_.x, settle_pose_.y) > 0.05 ||
            std::abs(normalize_angle(pose->yaw - settle_pose_.yaw)) > 3.0 * M_PI / 180.0)
        {
          settle_pose_ = *pose;
          settle_valid_ = true;
          settle_since_ = now();
        }
        const bool settled =
          (now() - settle_since_).seconds() >= arrive_settle_sec_;
        // 诊断：每 2 s 打一行当前到达判定的三个量（曾是盲区：整段 9 分钟一行没有）。
        RCLCPP_INFO_THROTTLE(
          get_logger(), *get_clock(), 2000,
          "[MOVING #%d] 位姿=(%.2f,%.2f,%.1f°) 距目标=%.2fm 航向差=%.1f° settled=%d",
          current_idx_ + 1, pose->x, pose->y, pose->yaw * 180.0 / M_PI,
          d, yaw_err * 180.0 / M_PI, settled ? 1 : 0);
        // 2026-12-03 用户要求：普通到达只看「1 m 内 + 朝向 ±10°」，不再要求先停稳
        // 2 s。车若还在溜，BEVPlace 侧会 waiting_stop，等停稳后才发纠偏 attempt；
        // 停稳后又动才 abort_moving，所以不会像 12-02 #6 那样把纠偏掐掉。
        // 可选宽松到达（默认 0=关闭）：仍然要求停稳，见 arrive_loose_tolerance 说明。
        const bool normal_arrive = (d < arrive_tol_);
        const bool loose_arrive = arrive_loose_tol_ > 0.0 && settled && d < arrive_loose_tol_;
        // 位置 + 朝向 (±arrive_yaw_tol_, 默认 ±10°) 都达标才判定到达, 保证停靠时车头方向正确.
        if ((normal_arrive || loose_arrive) && yaw_err < arrive_yaw_tol_) {
          if (loose_arrive && d >= arrive_tol_) {
            RCLCPP_WARN(get_logger(),
                        "🅿 宽松到达停靠点 #%d：距目标 %.2fm（>%.2fm）、航向差 %.1f°，"
                        "已停稳 %.1fs —— follower 按进度判到达停在了圈外，"
                        "开始停靠并等纠偏把位姿拉正",
                        current_idx_ + 1, d, arrive_tol_, yaw_err * 180.0 / M_PI,
                        (now() - settle_since_).seconds());
          }
          // 收尾段 (末停靠点 → 路线终点): 到终点直接结束, 不再停靠.
          if (final_leg_) {
            final_leg_ = false;
            finish_all("已到路线终点");
            return;
          }
          // 到达 → 停靠
          state_ = State::DOCKING;
          dock_start_ = now();
          stay_start_ = now();
          correction_seen_ = false;   // 只认"本次停靠之后"开始的纠偏
          correction_done_ = !wait_for_correction_;
          correction_note_.clear();
          publish_status("停靠中 #" + std::to_string(current_idx_ + 1));
          RCLCPP_INFO(get_logger(), "🅿 到达停靠点 #%d, 停靠 %.1fs",
                      current_idx_ + 1, current_stay_sec());
        }
        break;
      }
      case State::DOCKING: {
        // 第一段: 等这次停靠触发的 BEVPlace 纠偏结束 (accept/timeout/skip) 再开始停靠计时.
        // 时间基准 dock_start_ 在到站那一刻已经记下, 这里超时也用它, 保证总等待有上限.
        const double since_arrive = (now() - dock_start_).seconds();
        if (wait_for_correction_ && !correction_done_) {
          if (correction_seen_) {
            correction_done_ = true;
            stay_start_ = now();
            RCLCPP_INFO(get_logger(),
                        "🧭 到站纠偏结束 (%.1fs): %s",
                        since_arrive, correction_note_.c_str());
          } else if (since_arrive >= correction_wait_timeout_) {
            correction_done_ = true;
            stay_start_ = now();
            RCLCPP_WARN(get_logger(),
                        "⚠️ 等了 %.1fs 没收到停靠纠偏结果 (BEVPlace 没在跑?), "
                        "不再等待, 直接开始停靠; 最后状态=[%s]",
                        since_arrive, correction_note_.empty() ? "-" : correction_note_.c_str());
          }
          break;
        }
        if ((now() - stay_start_).seconds() >= current_stay_sec()) {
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
    final_leg_ = false;
    settle_valid_ = false;   // 新的一段路，停稳窗口重新计
    publish_path_to(target);
    publish_status("前往停靠点 #" + std::to_string(current_idx_ + 1));
    publish_markers();
  }

  // 收尾段: 所有停靠点都停靠完, 继续沿录制路线从当前位置走到路线最后一个顶点.
  // 复用 MOVING 状态 + final_leg_ 标记, 到终点直接 FINISHED (不再计入停靠).
  void enter_final_leg() {
    const Pose& end = route_.back();
    target_ = DockPoint{end.x, end.y, end.yaw, 0.0};
    final_leg_ = true;
    state_ = State::MOVING;
    settle_valid_ = false;
    publish_path_along_route(target_, route_.size() - 1);
    publish_status("前往路线终点");
    publish_markers();
    RCLCPP_INFO(get_logger(), "🏁 停靠点全部完成, 继续沿路线前往终点 (剩余约 %.2f m)",
                remaining_route_length());
  }

  void finish_all(const std::string& note) {
    final_leg_ = false;
    state_ = State::FINISHED;
    publish_status(note);
    RCLCPP_INFO(get_logger(), "✅ %s", note.c_str());
  }

  void next_point() {
    active_pos_++;
    if (active_pos_ >= static_cast<int>(active_indices_.size())) {
      // 末点停靠完成: 路线还有剩余就继续走到路线终点 (continue_to_route_end), 否则结束.
      if (continue_to_route_end_ && !route_.empty()) {
        enter_final_leg();
        return;
      }
      finish_all("全部停靠完成");
      return;
    }
    current_idx_ = active_indices_[active_pos_];
    enter_moving(points_[current_idx_]);
    RCLCPP_INFO(get_logger(), "➡ 前往停靠点 #%d", current_idx_ + 1);
  }

  // 当前位置沿路线到路线终点的剩余长度 (仅供日志展示).
  double remaining_route_length() {
    auto pose = get_pose();
    if (!pose || route_.size() < 2) return 0.0;
    size_t from = route_index_after_pose(*pose, route_.size() - 1);
    double len = dist(pose->x, pose->y, route_[from].x, route_[from].y);
    for (size_t i = from; i + 1 < route_.size(); ++i) {
      len += dist(route_[i].x, route_[i].y, route_[i + 1].x, route_[i + 1].y);
    }
    return len;
  }

  double current_stay_sec() const {
    double s = points_[current_idx_].stay_sec;
    return (s > 0.0) ? s : default_stay_;
  }

  // ======================== path_follower 交互 ========================
  void publish_path_to(const DockPoint& target) {
    // 有完整路线 → 沿路线走子段 (复现真实弯道/绕障); 无路线 → 2 点直线.
    if (!route_.empty()) {
      if (dock_route_idx_.size() != points_.size()) snap_dock_points_to_route();
      publish_path_along_route(target, dock_route_idx_[current_idx_]);
      return;
    }

    // 直线模式 (无路线)
    auto pose = get_pose();
    if (!pose) return;
    nav_msgs::msg::Path path;
    path.header.stamp = now();
    path.header.frame_id = global_frame_;
    append_pose(path, pose->x, pose->y, pose->yaw);
    append_pose(path, target.x, target.y, target.yaw);
    teach_path_pub_->publish(path);
  }

  // 沿路线子段 [机器人当前位置 → 顶点 to] 下发路径, 末尾再对齐到 target 精确位姿.
  // to 由调用方指定: 停靠点用 dock_route_idx_[current_idx_], 收尾段用 route_.size()-1.
  void publish_path_along_route(const DockPoint& target, size_t to) {
    auto pose = get_pose();
    if (!pose) return;

    nav_msgs::msg::Path path;
    path.header.stamp = now();
    path.header.frame_id = global_frame_;

    // 起点 = 当前位姿, 路线子段从机器人当前位置沿路线向前走.
    // 不能用"上一个停靠点吸附到的路线顶点"作为起点: 上一个停靠点可能落在路线线段中间,
    // 吸附到线段起点顶点后, 该顶点在机器人身后, 会导致路径先回头 180° 再折返 (绕圈).
    size_t from = route_index_after_pose(*pose, to);

    append_pose(path, pose->x, pose->y, pose->yaw);
    for (size_t i = from; i <= to && i < route_.size(); ++i) {
      append_pose(path, route_[i].x, route_[i].y, route_[i].yaw);
    }
    // 终点 = 目标精确坐标 (对齐朝向).
    append_pose(path, target.x, target.y, target.yaw);
    teach_path_pub_->publish(path);
  }

  // 相邻两个点距离 < kMinWaypointSpacing 就并入前一个点 (位置保留、朝向用新的).
  // 2026-11-24 15:29 第 6 条直道后"原地打转"的根因: route 末顶点与目标 dock 点重合,
  // 路径最后两点只差 0.27 m; 跟踪器走到第一个就判定到达, 再要"转过去面对"第二个几乎
  // 在脚下的点 → 目标方位角被位置噪声主导 (±30°/10cm) → 满幅来回转直到 15s 超时。
  static void append_pose(nav_msgs::msg::Path& path, double x, double y, double yaw) {
    if (!path.poses.empty()) {
      const auto & last = path.poses.back().pose.position;
      if (std::hypot(x - last.x, y - last.y) < kMinWaypointSpacing) {
        path.poses.back().pose.orientation = yaw_to_quat(yaw);
        return;
      }
    }
    geometry_msgs::msg::PoseStamped ps;
    ps.header = path.header;
    ps.pose.position.x = x;
    ps.pose.position.y = y;
    ps.pose.orientation = yaw_to_quat(yaw);
    path.poses.push_back(ps);
  }

  static constexpr double kMinWaypointSpacing = 0.20;  // m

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
  // 路线现在是 odom 原坐标: 先原样读进来, 等 TF 可用时再整体搬到 global_frame_
  // (见 ensure_route_aligned), 这样跨次开机也能用.
  bool load_route(const std::string& path) {
    std::ifstream f(path);
    if (!f.is_open()) return false;
    route_.clear();
    route_frame_.clear();
    route_aligned_ = false;
    std::string line;
    while (std::getline(f, line)) {
      // 头部: global_frame: "odom"
      if (line.find("global_frame:") != std::string::npos && route_frame_.empty()) {
        std::string v = line.substr(line.find("global_frame:") + 13);
        // 去掉引号(有就剥)/空白; 手写或 yaml 工具导出的文件可能没有引号
        const size_t q1 = v.find('"');
        if (q1 != std::string::npos) {
          const size_t q2 = v.find('"', q1 + 1);
          if (q2 != std::string::npos) v = v.substr(q1 + 1, q2 - q1 - 1);
        }
        const size_t b = v.find_first_not_of(" \t\r\n");
        const size_t e = v.find_last_not_of(" \t\r\n");
        if (b != std::string::npos)
          route_frame_ = v.substr(b, (e == std::string::npos) ? std::string::npos : e - b + 1);
        continue;
      }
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
    if (route_frame_.empty()) route_frame_ = global_frame_;  // 老文件没有这一行
    if (route_frame_ == global_frame_) route_aligned_ = true;
    RCLCPP_INFO(get_logger(), "🛣 加载路线 %zu 点 (%s): %s", route_.size(),
                route_aligned_ ? "已在 map 下" : route_frame_.c_str(), path.c_str());
    return !route_.empty();
  }

  // 把 odom 原坐标的路线整体搬到 global_frame_ (只做一次).
  // T = pose(map←robot) ∘ inverse(pose(odom←robot)): 路线起点对到车当前位姿.
  // 不用 TF 的 map->odom 直接套: odom 是每次开机 FAST-LIO 新建的世界帧, 跨次开机
  // 原点完全不同, 直接套会整体错位 (这正是录制端不再存 map 坐标的原因).
  bool ensure_route_aligned() {
    if (route_.empty() || route_aligned_) return true;
    auto p_route = lookup_pose(route_frame_, robot_frame_);
    auto p_global = lookup_pose(global_frame_, robot_frame_);
    if (!p_route || !p_global) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 3000,
          "⏳ 等 TF 把路线从 %s 对齐到 %s", route_frame_.c_str(), global_frame_.c_str());
      return false;
    }
    // T = p_global ∘ inv(p_route)
    const double c = std::cos(p_route->yaw), s = std::sin(p_route->yaw);
    const double ix = -(c * p_route->x + s * p_route->y);
    const double iy = -(-s * p_route->x + c * p_route->y);
    const double iyaw = -p_route->yaw;
    const double cc = std::cos(p_global->yaw), ss = std::sin(p_global->yaw);
    const double Tx = p_global->x + cc * ix - ss * iy;
    const double Ty = p_global->y + ss * ix + cc * iy;
    const double Tyaw = normalize_angle(p_global->yaw + iyaw);

    const double ct = std::cos(Tyaw), st = std::sin(Tyaw);
    for (auto& r : route_) {
      const double x = r.x, y = r.y;
      r.x = ct * x - st * y + Tx;
      r.y = st * x + ct * y + Ty;
      r.yaw = normalize_angle(r.yaw + Tyaw);
    }
    route_aligned_ = true;
    RCLCPP_INFO(get_logger(),
        "🎯 路线对齐 %s→%s: 平移 %.2fm, 航向 %.1f° (路线起点对到车当前位姿)",
        route_frame_.c_str(), global_frame_.c_str(), std::hypot(Tx, Ty),
        Tyaw * 180.0 / M_PI);
    if (!points_.empty()) snap_dock_points_to_route();
    return true;
  }

  std::optional<Pose> lookup_pose(const std::string& parent, const std::string& child) {
    try {
      auto t = tf_buffer_->lookupTransform(
          parent, child, tf2::TimePointZero, tf2::durationFromSec(0.1));
      Pose p;
      p.x = t.transform.translation.x;
      p.y = t.transform.translation.y;
      p.yaw = quat_to_yaw(t.transform.rotation.x, t.transform.rotation.y,
                          t.transform.rotation.z, t.transform.rotation.w);
      return p;
    } catch (const tf2::TransformException&) { return std::nullopt; }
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

    // 分段录制拼起来的停靠点表: 第 i 段的终点和第 i+1 段的起点是同一个物理位置,
    // 会相邻出现两次 (两次纠偏、两次停靠). 合并相邻且距离 <= merge_dock_dist_ 的点,
    // 保留先出现的那个 (它的朝向是"到达时"的车头朝向, 正是到站判定要的).
    // 只合并相邻: 环形路线首尾重合时不该被误删.
    if (merge_dock_dist_ > 0.0 && points_.size() > 1) {
      std::vector<DockPoint> kept;
      kept.reserve(points_.size());
      for (const auto& p : points_) {
        if (!kept.empty() &&
            dist(p.x, p.y, kept.back().x, kept.back().y) <= merge_dock_dist_) {
          RCLCPP_WARN(get_logger(),
                      "🔀 停靠点 #%zu 与上一个点相距 %.2fm (<= %.2fm), 合并 (保留前一个)",
                      kept.size() + 1,
                      dist(p.x, p.y, kept.back().x, kept.back().y), merge_dock_dist_);
          continue;
        }
        kept.push_back(p);
      }
      if (kept.size() != points_.size()) {
        RCLCPP_INFO(get_logger(), "🔀 停靠点去重: %zu → %zu",
                    points_.size(), kept.size());
        points_.swap(kept);
      }
    }

    if (!route_.empty() && !points_.empty()) snap_dock_points_to_route();
    publish_markers();
    // 把每个点的实际停留时长打出来: 点的第 4 个数 >0 时以它为准, 只有当它是 0
    // 才回退到 default_stay_sec。改 default_stay_sec 不会影响写了具体值的点,
    // 这里打出来避免"改了默认值却没生效"的困惑。
    std::ostringstream stays;
    for (size_t i = 0; i < points_.size(); ++i) {
      if (i) stays << ", ";
      stays << (points_[i].stay_sec > 0.0 ? points_[i].stay_sec : default_stay_);
    }
    RCLCPP_INFO(get_logger(), "📂 加载 %zu 个停靠点 (实际停留 %ss): %s",
                points_.size(), stays.str().c_str(), path.c_str());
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
                 ((state_ == State::MOVING && !final_leg_) || state_ == State::DOCKING))
                    ? " ◀" : "");
      arr.markers.push_back(t);
    }

    // 收尾段: 标出路线终点 (最后一个停靠点之后继续走的目标).
    if (final_leg_ && !route_.empty()) {
      visualization_msgs::msg::Marker end_sphere;
      end_sphere.header = spheres.header;
      end_sphere.ns = "route_end";
      end_sphere.id = 0;
      end_sphere.type = visualization_msgs::msg::Marker::SPHERE;
      end_sphere.action = visualization_msgs::msg::Marker::ADD;
      end_sphere.pose.position.x = route_.back().x;
      end_sphere.pose.position.y = route_.back().y;
      end_sphere.pose.position.z = 0.1;
      end_sphere.scale.x = end_sphere.scale.y = end_sphere.scale.z = 0.2;
      end_sphere.color.r = 0.1; end_sphere.color.g = 1.0;
      end_sphere.color.b = 0.2; end_sphere.color.a = 0.9;
      arr.markers.push_back(end_sphere);

      visualization_msgs::msg::Marker end_label = texts;
      end_label.ns = "route_end_label";
      end_label.id = 0;
      end_label.color.r = 0.1; end_label.color.g = 1.0;
      end_label.color.b = 0.2; end_label.color.a = 1.0;
      end_label.pose.position.x = route_.back().x;
      end_label.pose.position.y = route_.back().y;
      end_label.pose.position.z = 0.3;
      end_label.text = "终点";
      arr.markers.push_back(end_label);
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
  std::string robot_frame_, global_frame_, points_file_, route_file_, output_root_, session_name_,
              bevplace_status_topic_;
  double arrive_tol_, arrive_yaw_tol_, default_stay_, dock_rate_;
  double arrive_loose_tol_ = 0.0, arrive_settle_sec_ = 2.0;   // 宽松到达（默认关闭，见构造参数说明）
  Pose settle_pose_{0, 0, 0};
  rclcpp::Time settle_since_;
  bool settle_valid_ = false;
  bool wait_for_correction_ = true;
  double correction_wait_timeout_ = 60.0;
  double merge_dock_dist_ = 0.30;

  std::vector<DockPoint> points_;
  std::vector<Pose> route_;               // 完整路线 (route_file 加载)
  std::string route_frame_;               // 路线文件自带的坐标系 (odom 原坐标)
  bool        route_aligned_ = true;      // 是否已搬到 global_frame_
  std::vector<size_t> dock_route_idx_;    // 每个停靠点在 route_ 中的最近索引
  std::vector<int> active_indices_;   // 本次执行要去的点 (0-based, 指向 points_)
  int active_pos_ = 0;                // 在 active_indices_ 里的当前位置
  int current_idx_ = 0;               // points_ 里的当前点索引 (显示/访问用)
  DockPoint target_{0, 0, 0, 0};
  bool continue_to_route_end_ = true;  // 末停靠点后是否继续沿路线走到终点
  bool final_leg_ = false;             // 当前是否在走"末停靠点 → 路线终点"的收尾段

  State state_ = State::IDLE;
  State state_before_pause_ = State::IDLE;
  rclcpp::Time dock_start_;    // 到站时刻 (纠偏等待超时从这里算)
  rclcpp::Time stay_start_;    // 停靠计时起点 (纠偏结束后)
  bool correction_done_ = true;
  bool correction_seen_ = false;
  std::string correction_note_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr bevplace_status_sub_;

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
