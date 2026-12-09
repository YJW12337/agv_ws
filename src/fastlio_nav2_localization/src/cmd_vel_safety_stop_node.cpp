#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>

#include <builtin_interfaces/msg/time.hpp>

#include <Eigen/Dense>

#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <tf2/time.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

namespace
{

Eigen::Affine3d transform_to_affine(const geometry_msgs::msg::TransformStamped & msg)
{
  Eigen::Affine3d transform = Eigen::Affine3d::Identity();
  transform.translation() = Eigen::Vector3d(
    msg.transform.translation.x,
    msg.transform.translation.y,
    msg.transform.translation.z);
  Eigen::Quaterniond quaternion(
    msg.transform.rotation.w,
    msg.transform.rotation.x,
    msg.transform.rotation.y,
    msg.transform.rotation.z);
  if (!std::isfinite(quaternion.norm()) || quaternion.norm() < 1e-9) {
    quaternion = Eigen::Quaterniond::Identity();
  } else {
    quaternion.normalize();
  }
  transform.linear() = quaternion.toRotationMatrix();
  return transform;
}

}  // namespace

// 控制层安全停节点：接在 velocity_smoother 输出和底盘 cmd_vel 之间。
// 只看前向障碍点云的最近距离，对线速度做「距离→速度」线性衰减，硬停线内清零；
// 角速度原样放行，保证 DWB 的原地转弯（vx=0 纯旋转）不被拦下。
class CmdVelSafetyStopNode final : public rclcpp::Node
{
public:
  CmdVelSafetyStopNode()
  : Node("cmd_vel_safety_stop_node")
  {
    input_cmd_vel_topic_ = declare_parameter<std::string>("input_cmd_vel_topic", "/cmd_vel");
    output_cmd_vel_topic_ =
      declare_parameter<std::string>("output_cmd_vel_topic", "/cmd_vel_safe");
    obstacle_topic_ =
      declare_parameter<std::string>("obstacle_topic", "/fastlio_nav2/local_obstacles");
    robot_frame_ = declare_parameter<std::string>("robot_frame", "base_footprint");

    hard_stop_dist_ = declare_parameter<double>("hard_stop_dist", 0.20);
    slow_start_dist_ = declare_parameter<double>("slow_start_dist", 0.50);
    obstacle_timeout_sec_ = declare_parameter<double>("obstacle_timeout_sec", 0.5);
    transform_timeout_sec_ = declare_parameter<double>("transform_timeout_sec", 0.10);
    stop_on_stale_obstacle_ = declare_parameter<bool>("stop_on_stale_obstacle", false);
    // 原地转向门：角速度 >= rotate_min_angular_vel 且线速度 <= rotate_max_linear_vel 时，
    // 把残余线速度清零，硬掰成纯原地转；角速度用 max_angular_vel 硬上限防开环过冲。
    rotate_min_angular_vel_ = declare_parameter<double>("rotate_min_angular_vel", 0.05);
    rotate_max_linear_vel_ = declare_parameter<double>("rotate_max_linear_vel", 0.03);
    max_angular_vel_ = declare_parameter<double>("max_angular_vel", 0.4);
    // 输入看门狗：控制器「到点后停止发布」时，底盘不会自己停 —— 见下方 stale_timer_callback。
    stale_stop_enabled_ = declare_parameter<bool>("stale_stop_enabled", true);
    input_timeout_sec_ = declare_parameter<double>("input_timeout_sec", 0.3);
    stale_zero_rate_hz_ = declare_parameter<double>("stale_zero_rate_hz", 20.0);

    validate_parameters();

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    obstacle_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      obstacle_topic_, rclcpp::SensorDataQoS(),
      std::bind(&CmdVelSafetyStopNode::obstacle_callback, this, std::placeholders::_1));
    cmd_vel_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      input_cmd_vel_topic_, rclcpp::QoS(rclcpp::KeepLast(10)),
      std::bind(&CmdVelSafetyStopNode::cmd_vel_callback, this, std::placeholders::_1));
    cmd_vel_pub_ = create_publisher<geometry_msgs::msg::Twist>(output_cmd_vel_topic_, 10);

    if (stale_stop_enabled_ && stale_zero_rate_hz_ > 0.0) {
      const auto period = std::chrono::duration<double>(1.0 / stale_zero_rate_hz_);
      stale_timer_ = create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(period),
        std::bind(&CmdVelSafetyStopNode::stale_timer_callback, this));
    }

    RCLCPP_INFO(
      get_logger(),
      "cmd_vel 安全停已启动：%s -> [障碍门控+原地转向] -> %s，障碍=%s，机器人帧=%s，"
      "硬停=%.2f m，减速起点=%.2f m，障碍超时=%.2f s，超时行为=%s，"
      "原地转向门=%s(角速>=%.2f 且线速<=%.2f)，角速上限=%.2f rad/s，"
      "输入看门狗=%s(%.2f s 无输入后按 %.0f Hz 持续发零速)",
      input_cmd_vel_topic_.c_str(), output_cmd_vel_topic_.c_str(), obstacle_topic_.c_str(),
      robot_frame_.c_str(), hard_stop_dist_, slow_start_dist_, obstacle_timeout_sec_,
      stop_on_stale_obstacle_ ? "停" : "放行", "开",
      rotate_min_angular_vel_, rotate_max_linear_vel_, max_angular_vel_,
      stale_stop_enabled_ ? "开" : "关", input_timeout_sec_, stale_zero_rate_hz_);
  }

private:
  void validate_parameters() const
  {
    if (input_cmd_vel_topic_.empty() || output_cmd_vel_topic_.empty()) {
      throw std::runtime_error("input/output cmd_vel topic 不能为空");
    }
    if (obstacle_topic_.empty() || robot_frame_.empty()) {
      throw std::runtime_error("obstacle_topic 和 robot_frame 不能为空");
    }
    if (hard_stop_dist_ < 0.0 || slow_start_dist_ <= hard_stop_dist_) {
      throw std::runtime_error("必须满足 0 <= hard_stop_dist < slow_start_dist");
    }
    if (obstacle_timeout_sec_ < 0.0 || transform_timeout_sec_ < 0.0) {
      throw std::runtime_error("超时参数不能为负");
    }
    if (rotate_min_angular_vel_ < 0.0 || rotate_max_linear_vel_ < 0.0) {
      throw std::runtime_error("原地转向门阈值不能为负");
    }
    if (max_angular_vel_ <= 0.0) {
      throw std::runtime_error("max_angular_vel 必须为正");
    }
    if (input_timeout_sec_ < 0.0 || stale_zero_rate_hz_ < 0.0) {
      throw std::runtime_error("输入看门狗参数不能为负");
    }
  }

  void obstacle_callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    if (msg->header.frame_id.empty()) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "障碍点云 frame_id 为空，已丢弃");
      return;
    }

    Eigen::Affine3d robot_t_cloud = Eigen::Affine3d::Identity();
    if (!lookup_transform(robot_frame_, msg->header.frame_id, msg->header.stamp, robot_t_cloud)) {
      // TF 不可用时不更新最近距离，交由 cmd_vel 侧的 obstacle_timeout 决定放行或停止。
      return;
    }

    double min_xy_dist = std::numeric_limits<double>::infinity();
    try {
      sensor_msgs::PointCloud2ConstIterator<float> iter_x(*msg, "x");
      sensor_msgs::PointCloud2ConstIterator<float> iter_y(*msg, "y");
      sensor_msgs::PointCloud2ConstIterator<float> iter_z(*msg, "z");
      for (; iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z) {
        if (!std::isfinite(*iter_x) || !std::isfinite(*iter_y) || !std::isfinite(*iter_z)) {
          continue;
        }
        const Eigen::Vector3d p_robot = robot_t_cloud * Eigen::Vector3d(
          static_cast<double>(*iter_x),
          static_cast<double>(*iter_y),
          static_cast<double>(*iter_z));
        const double d = std::hypot(p_robot.x(), p_robot.y());
        if (d < min_xy_dist) {
          min_xy_dist = d;
        }
      }
    } catch (const std::runtime_error & error) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "障碍点云缺少 float32 x/y/z 字段：%s", error.what());
      return;
    }

    latest_min_dist_ = min_xy_dist;
    latest_obstacle_stamp_ = msg->header.stamp;
  }

  // 输入看门狗：上游（path_follower 到点后 FINISHED / Nav2 控制器退出 / 编排器停止）
  // 一旦**停止发布** cmd_vel，本节点原来也跟着静默，/cmd_vel_safe 上就再也没有消息。
  // 而底盘 turn_on_robot 是「每收到一帧才用当前占空比发一次 CAN」，且内部有 STEP_COUNT=10
  // 的每帧 1/10 步平滑 —— 收到 1 帧零速只走 1/10 步，最后一帧 CAN 里留着的仍是残留前进
  // 占空比，被电机一直保持 → 车到点不停、继续往前爬。所以零速必须**持续**发够几十帧
  // （10 帧平滑 + 电机静摩擦死区，实测需要约 1s 的量级）才能真的停住。
  // 这里在输入静默超过 input_timeout_sec 后，持续按 stale_zero_rate_hz 发空 Twist。
  void stale_timer_callback()
  {
    if (!has_cmd_vel_) {
      // 启动后还没收到过任何 cmd_vel：底盘本就没有指令，不必刷零（也免得掩盖上游没起来的故障）。
      return;
    }

    const double silent = (now() - last_cmd_vel_time_).seconds();
    if (silent <= input_timeout_sec_) {
      if (stale_active_) {
        stale_active_ = false;
        RCLCPP_INFO(get_logger(), "收到新的 cmd_vel，输入看门狗恢复放行");
      }
      return;
    }

    if (!stale_active_) {
      stale_active_ = true;
      RCLCPP_WARN(
        get_logger(),
        "cmd_vel 已 %.2f s 无输入（上游已停止发布），按 %.0f Hz 持续发零速把底盘刹停；"
        "下次收到 cmd_vel 自动恢复放行",
        silent, stale_zero_rate_hz_);
    }

    // 只发零速，不再套障碍/原地转向门控：这是「没人指挥」时的刹车，必须无条件为零。
    cmd_vel_pub_->publish(geometry_msgs::msg::Twist());
  }

  void cmd_vel_callback(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    last_cmd_vel_time_ = now();
    has_cmd_vel_ = true;

    geometry_msgs::msg::Twist output = *msg;

    // 原地转向门：控制器「角速度明显 + 线速度很小」时，把残余线速度清零，
    // 把慢弧线硬掰成纯原地转（差速底盘原地转 = vx/vy 都为 0）。放在最前面，
    // 无论障碍点云是否可用都生效。
    const double abs_angular = std::abs(output.angular.z);
    const double abs_linear = std::abs(output.linear.x);
    if (abs_angular >= rotate_min_angular_vel_ && abs_linear <= rotate_max_linear_vel_ &&
      abs_linear > 1e-6)
    {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 1000,
        "原地转向：角速度 %.3f rad/s，清零线速度 %.3f -> 0",
        output.angular.z, output.linear.x);
      output.linear.x = 0.0;
      output.linear.y = 0.0;
    }

    // 角速度硬上限：开环占空比底盘转向别给太猛，避免过冲后左右反复修正。
    output.angular.z = std::clamp(output.angular.z, -max_angular_vel_, max_angular_vel_);

    if (!std::isfinite(latest_min_dist_)) {
      // 还没收到过任何障碍点云。
      if (stop_on_stale_obstacle_) {
        output.linear.x = 0.0;
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 1000, "从未收到障碍点云，安全停已清零线速度");
      }
      cmd_vel_pub_->publish(output);
      return;
    }

    const double age = (now() - rclcpp::Time(latest_obstacle_stamp_)).seconds();
    if (age > obstacle_timeout_sec_) {
      if (stop_on_stale_obstacle_) {
        output.linear.x = 0.0;
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 1000, "障碍点云超时 %.2f s，安全停已清零线速度", age);
      }
      cmd_vel_pub_->publish(output);
      return;
    }

    const double d = latest_min_dist_;
    double scale = 1.0;
    if (d <= hard_stop_dist_) {
      scale = 0.0;
    } else if (d < slow_start_dist_) {
      scale = (d - hard_stop_dist_) / (slow_start_dist_ - hard_stop_dist_);
    }

    output.linear.x *= scale;

    if (scale <= 0.0 && std::abs(msg->linear.x) > 1e-3) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 1000,
        "最近障碍 %.2f m <= 硬停 %.2f m，线速度 %.3f -> 0",
        d, hard_stop_dist_, msg->linear.x);
    }

    cmd_vel_pub_->publish(output);
  }

  bool lookup_transform(
    const std::string & target_frame,
    const std::string & source_frame,
    const builtin_interfaces::msg::Time & stamp,
    Eigen::Affine3d & target_t_source)
  {
    if (source_frame == target_frame) {
      target_t_source = Eigen::Affine3d::Identity();
      return true;
    }
    try {
      const auto transform = tf_buffer_->lookupTransform(
        target_frame, source_frame, rclcpp::Time(stamp),
        tf2::durationFromSec(transform_timeout_sec_));
      target_t_source = transform_to_affine(transform);
      return true;
    } catch (const tf2::TransformException & error) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "等待 TF %s <- %s：%s", target_frame.c_str(), source_frame.c_str(), error.what());
      return false;
    }
  }

  std::string input_cmd_vel_topic_;
  std::string output_cmd_vel_topic_;
  std::string obstacle_topic_;
  std::string robot_frame_;

  double hard_stop_dist_{0.20};
  double slow_start_dist_{0.50};
  double obstacle_timeout_sec_{0.5};
  double transform_timeout_sec_{0.10};
  bool stop_on_stale_obstacle_{false};
  double rotate_min_angular_vel_{0.05};
  double rotate_max_linear_vel_{0.03};
  double max_angular_vel_{0.4};

  // 输入看门狗（见 stale_timer_callback）。
  bool stale_stop_enabled_{true};
  double input_timeout_sec_{0.3};
  double stale_zero_rate_hz_{20.0};
  bool has_cmd_vel_{false};
  bool stale_active_{false};
  rclcpp::Time last_cmd_vel_time_;
  rclcpp::TimerBase::SharedPtr stale_timer_;

  double latest_min_dist_{std::numeric_limits<double>::infinity()};
  builtin_interfaces::msg::Time latest_obstacle_stamp_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr obstacle_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CmdVelSafetyStopNode>());
  rclcpp::shutdown();
  return 0;
}
