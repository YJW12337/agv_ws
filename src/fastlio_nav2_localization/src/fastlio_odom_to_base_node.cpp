#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Dense>

#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <tf2/time.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

namespace
{

Eigen::Quaterniond normalize_or_identity(Eigen::Quaterniond q)
{
  if (!std::isfinite(q.x()) || !std::isfinite(q.y()) || !std::isfinite(q.z()) ||
    !std::isfinite(q.w()) || q.norm() < 1e-9)
  {
    return Eigen::Quaterniond::Identity();
  }
  q.normalize();
  return q;
}

Eigen::Affine3d pose_to_affine(const geometry_msgs::msg::Pose & pose)
{
  Eigen::Affine3d transform = Eigen::Affine3d::Identity();
  transform.translation() =
    Eigen::Vector3d(pose.position.x, pose.position.y, pose.position.z);
  const Eigen::Quaterniond q = normalize_or_identity(
    Eigen::Quaterniond(
      pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z));
  transform.linear() = q.toRotationMatrix();
  return transform;
}

Eigen::Affine3d transform_to_affine(const geometry_msgs::msg::TransformStamped & msg)
{
  Eigen::Affine3d transform = Eigen::Affine3d::Identity();
  transform.translation() = Eigen::Vector3d(
    msg.transform.translation.x,
    msg.transform.translation.y,
    msg.transform.translation.z);
  const Eigen::Quaterniond q = normalize_or_identity(
    Eigen::Quaterniond(
      msg.transform.rotation.w,
      msg.transform.rotation.x,
      msg.transform.rotation.y,
      msg.transform.rotation.z));
  transform.linear() = q.toRotationMatrix();
  return transform;
}

geometry_msgs::msg::Pose affine_to_pose(const Eigen::Affine3d & transform)
{
  geometry_msgs::msg::Pose pose;
  pose.position.x = transform.translation().x();
  pose.position.y = transform.translation().y();
  pose.position.z = transform.translation().z();
  Eigen::Quaterniond q(transform.rotation());
  q = normalize_or_identity(q);
  pose.orientation.x = q.x();
  pose.orientation.y = q.y();
  pose.orientation.z = q.z();
  pose.orientation.w = q.w();
  return pose;
}

geometry_msgs::msg::TransformStamped affine_to_transform_stamped(
  const Eigen::Affine3d & transform,
  const std::string & parent_frame,
  const std::string & child_frame,
  const builtin_interfaces::msg::Time & stamp)
{
  geometry_msgs::msg::TransformStamped msg;
  msg.header.stamp = stamp;
  msg.header.frame_id = parent_frame;
  msg.child_frame_id = child_frame;
  msg.transform.translation.x = transform.translation().x();
  msg.transform.translation.y = transform.translation().y();
  msg.transform.translation.z = transform.translation().z();
  Eigen::Quaterniond q(transform.rotation());
  q = normalize_or_identity(q);
  msg.transform.rotation.x = q.x();
  msg.transform.rotation.y = q.y();
  msg.transform.rotation.z = q.z();
  msg.transform.rotation.w = q.w();
  return msg;
}

Eigen::Affine3d xyz_rpy_to_affine(
  const double x,
  const double y,
  const double z,
  const double roll,
  const double pitch,
  const double yaw)
{
  Eigen::Affine3d transform = Eigen::Affine3d::Identity();
  transform.translation() = Eigen::Vector3d(x, y, z);
  transform.linear() =
    (Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
    Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
    Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX())).toRotationMatrix();
  return transform;
}

int axis_index(const std::string & axis)
{
  if (axis == "x") {
    return 0;
  }
  if (axis == "y") {
    return 1;
  }
  if (axis == "z") {
    return 2;
  }
  throw std::runtime_error("axis name must be x, y or z");
}

double axis_sign(const double sign)
{
  return sign >= 0.0 ? 1.0 : -1.0;
}

Eigen::Matrix3d axis_remap_matrix(
  const std::string & source_forward_axis,
  const double source_forward_sign,
  const std::string & source_left_axis,
  const double source_left_sign,
  const std::string & source_up_axis,
  const double source_up_sign)
{
  Eigen::Matrix3d remap = Eigen::Matrix3d::Zero();
  remap(0, axis_index(source_forward_axis)) = axis_sign(source_forward_sign);
  remap(1, axis_index(source_left_axis)) = axis_sign(source_left_sign);
  remap(2, axis_index(source_up_axis)) = axis_sign(source_up_sign);
  if (std::abs(remap.determinant()) < 0.5) {
    throw std::runtime_error("source axes must use x/y/z exactly once");
  }
  return remap;
}

Eigen::Affine3d remap_transform(
  const Eigen::Affine3d & raw_transform,
  const Eigen::Matrix3d & remap)
{
  Eigen::Matrix4d h = Eigen::Matrix4d::Identity();
  h.block<3, 3>(0, 0) = remap;
  Eigen::Affine3d converted = Eigen::Affine3d::Identity();
  converted.matrix() = h * raw_transform.matrix() * h.inverse();
  return converted;
}

bool is_zero_stamp(const builtin_interfaces::msg::Time & stamp)
{
  return stamp.sec == 0 && stamp.nanosec == 0;
}

double stamp_delta_sec(
  const builtin_interfaces::msg::Time & newer,
  const builtin_interfaces::msg::Time & older)
{
  return static_cast<double>(newer.sec) - static_cast<double>(older.sec) +
         (static_cast<double>(newer.nanosec) - static_cast<double>(older.nanosec)) * 1e-9;
}

void remap_cloud_xyz(sensor_msgs::msg::PointCloud2 & cloud, const Eigen::Matrix3d & remap)
{
  sensor_msgs::PointCloud2Iterator<float> iter_x(cloud, "x");
  sensor_msgs::PointCloud2Iterator<float> iter_y(cloud, "y");
  sensor_msgs::PointCloud2Iterator<float> iter_z(cloud, "z");
  for (; iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z) {
    const Eigen::Vector3d raw{
      static_cast<double>(*iter_x),
      static_cast<double>(*iter_y),
      static_cast<double>(*iter_z)};
    const Eigen::Vector3d converted = remap * raw;
    *iter_x = static_cast<float>(converted.x());
    *iter_y = static_cast<float>(converted.y());
    *iter_z = static_cast<float>(converted.z());
  }
}

}  // namespace

class FastlioOdomToBaseNode final : public rclcpp::Node
{
public:
  FastlioOdomToBaseNode()
  : Node("fastlio_odom_to_base_node")
  {
    declare_and_load_parameters();
    validate_parameters();

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    const bool needs_odom_output = enable_odom_input_ && (publish_tf_ || publish_odom_);
    if (base_to_pose_source_ == "parameters" && needs_odom_output) {
      base_t_pose_ = configured_base_to_pose();
      has_base_t_pose_ = true;
    }

    if (publish_odom_) {
      odom_pub_ = create_publisher<nav_msgs::msg::Odometry>(output_odom_topic_, rclcpp::QoS(50));
    }
    if (enable_odom_input_) {
      odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        fastlio_odom_topic_, rclcpp::QoS(100),
        std::bind(&FastlioOdomToBaseNode::odom_callback, this, std::placeholders::_1));
    }

    if (republish_body_cloud_) {
      // 点云是 2MB 级大消息，走 UDP 会分片；BEST_EFFORT 一旦丢片整帧丢弃，转发链会掉到 ~0.5Hz。
      // 改用 RELIABLE 让分片丢失重传，保证 FAST-LIO -> 本节点 -> 定位节点端到端不丢帧。
      const auto cloud_qos = rclcpp::QoS(rclcpp::KeepLast(10)).reliable();
      cloud_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
        output_cloud_topic_, cloud_qos);
      cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        input_cloud_topic_, cloud_qos,
        std::bind(&FastlioOdomToBaseNode::cloud_callback, this, std::placeholders::_1));
    }

    RCLCPP_INFO(
      get_logger(),
      "FAST-LIO Nav2 adapter ready: odom_input=%s input=%s %s->%s output=%s->%s base_to_pose=%s(%s) twist=%s cloud_relay=%s",
      enable_odom_input_ ? "enabled" : "disabled",
      fastlio_odom_topic_.c_str(), fastlio_odom_frame_.c_str(), fastlio_body_frame_.c_str(),
      odom_frame_.c_str(), base_frame_.c_str(), base_to_pose_source_.c_str(),
      fastlio_pose_frame_.c_str(), twist_source_.c_str(),
      republish_body_cloud_ ? output_cloud_topic_.c_str() : "disabled");
  }

private:
  void declare_and_load_parameters()
  {
    fastlio_odom_topic_ = declare_parameter<std::string>("fastlio_odom_topic", "/Odometry");
    output_odom_topic_ = declare_parameter<std::string>("output_odom_topic", "/fastlio_nav2/odom");
    input_cloud_topic_ = declare_parameter<std::string>("input_cloud_topic", "/cloud_registered_body");
    output_cloud_topic_ = declare_parameter<std::string>("output_cloud_topic", "/cloud_registered_imu");

    fastlio_odom_frame_ = declare_parameter<std::string>("fastlio_odom_frame", "camera_init");
    fastlio_body_frame_ = declare_parameter<std::string>("fastlio_body_frame", "body");
    odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
    imu_frame_ = declare_parameter<std::string>("imu_frame", "imu_link");
    republished_cloud_frame_ = declare_parameter<std::string>("republished_cloud_frame", "");

    publish_tf_ = declare_parameter<bool>("publish_tf", true);
    publish_odom_ = declare_parameter<bool>("publish_odom", true);
    // 轮速 odom 模式下仍复用本节点做 FAST-LIO body 点云转 ROS 轴，但不再订阅 FAST-LIO odom。
    enable_odom_input_ = declare_parameter<bool>("enable_odom_input", publish_tf_ || publish_odom_);
    republish_body_cloud_ = declare_parameter<bool>("republish_body_cloud", true);
    restamp_outputs_with_ros_time_ = declare_parameter<bool>("restamp_outputs_with_ros_time", true);
    strict_input_frames_ = declare_parameter<bool>("strict_input_frames", false);
    fastlio_body_frame_aliases_ =
      declare_parameter<std::vector<std::string>>(
      "fastlio_body_frame_aliases", std::vector<std::string>{});
    copy_twist_ = declare_parameter<bool>("copy_twist", false);
    // pose_difference 以已完成杆臂补偿的 odom->base_link 连续位姿计算速度，适合 Nav2。
    // input 仅用于已确认 FAST-LIO twist 语义正确的历史配置；zero 用于纯 TF 调试。
    twist_source_ = declare_parameter<std::string>("twist_source", "pose_difference");
    twist_min_dt_sec_ = declare_parameter<double>("twist_min_dt_sec", 0.02);
    twist_max_dt_sec_ = declare_parameter<double>("twist_max_dt_sec", 0.50);
    twist_max_linear_mps_ = declare_parameter<double>("twist_max_linear_mps", 3.0);
    twist_max_angular_radps_ = declare_parameter<double>("twist_max_angular_radps", 4.0);
    twist_linear_stddev_mps_ = declare_parameter<double>("twist_linear_stddev_mps", 0.08);
    twist_angular_stddev_radps_ = declare_parameter<double>("twist_angular_stddev_radps", 0.15);
    input_stamp_is_ros_time_ = declare_parameter<bool>("input_stamp_is_ros_time", false);
    max_input_stamp_age_sec_ = declare_parameter<double>("max_input_stamp_age_sec", 0.50);
    reject_stale_input_odom_ = declare_parameter<bool>("reject_stale_input_odom", false);
    max_odom_receive_gap_sec_ = declare_parameter<double>("max_odom_receive_gap_sec", 0.50);
    fastlio_input_already_ros_frame_ = declare_parameter<bool>("fastlio_input_already_ros_frame", false);
    fastlio_source_forward_axis_ = declare_parameter<std::string>("fastlio_source_forward_axis", "z");
    fastlio_source_left_axis_ = declare_parameter<std::string>("fastlio_source_left_axis", "x");
    fastlio_source_up_axis_ = declare_parameter<std::string>("fastlio_source_up_axis", "y");
    fastlio_source_forward_sign_ = declare_parameter<double>("fastlio_source_forward_sign", 1.0);
    fastlio_source_left_sign_ = declare_parameter<double>("fastlio_source_left_sign", 1.0);
    fastlio_source_up_sign_ = declare_parameter<double>("fastlio_source_up_sign", 1.0);
    // 兼容旧参数名；新版配置使用显式 forward/left/up 三轴，避免把前方轴误设成 x。
    fastlio_vertical_axis_ = declare_parameter<std::string>("fastlio_vertical_axis", "y");
    fastlio_lateral_axis_sign_ = declare_parameter<double>("fastlio_lateral_axis_sign", -1.0);

    base_to_imu_source_ = declare_parameter<std::string>("base_to_imu_source", "tf");
    tf_lookup_timeout_sec_ = declare_parameter<double>("tf_lookup_timeout_sec", 0.05);

    base_to_imu_x_ = declare_parameter<double>("base_to_imu_x", 0.37);
    base_to_imu_y_ = declare_parameter<double>("base_to_imu_y", 0.0);
    base_to_imu_z_ = declare_parameter<double>("base_to_imu_z", 0.29);
    base_to_imu_roll_ = declare_parameter<double>("base_to_imu_roll", -0.0058817596);
    base_to_imu_pitch_ = declare_parameter<double>("base_to_imu_pitch", -0.0053232542);
    base_to_imu_yaw_ = declare_parameter<double>("base_to_imu_yaw", -0.0055501470);

    // FAST-LIO Odometry pose 对应的实际传感器坐标系。默认 body 与 imu_link 共点；
    // 若 child_frame_id 是 aft_mapped 等其他实体帧，必须配置其相对 base_link 的真实外参。
    fastlio_pose_frame_ = declare_parameter<std::string>("fastlio_pose_frame", imu_frame_);
    base_to_pose_source_ =
      declare_parameter<std::string>("base_to_pose_source", base_to_imu_source_);
    base_to_pose_x_ = declare_parameter<double>("base_to_pose_x", base_to_imu_x_);
    base_to_pose_y_ = declare_parameter<double>("base_to_pose_y", base_to_imu_y_);
    base_to_pose_z_ = declare_parameter<double>("base_to_pose_z", base_to_imu_z_);
    base_to_pose_roll_ = declare_parameter<double>("base_to_pose_roll", base_to_imu_roll_);
    base_to_pose_pitch_ = declare_parameter<double>("base_to_pose_pitch", base_to_imu_pitch_);
    base_to_pose_yaw_ = declare_parameter<double>("base_to_pose_yaw", base_to_imu_yaw_);
  }

  void validate_parameters() const
  {
    if (fastlio_odom_topic_.empty() || output_odom_topic_.empty() || odom_frame_.empty() ||
      base_frame_.empty() || imu_frame_.empty())
    {
      throw std::runtime_error("topics and output frames must not be empty");
    }
    if (fastlio_odom_frame_.empty() || fastlio_body_frame_.empty()) {
      throw std::runtime_error("expected FAST-LIO input frames must not be empty");
    }
    if (base_frame_ == imu_frame_) {
      throw std::runtime_error("base_frame and imu_frame must be different");
    }
    if (fastlio_pose_frame_.empty() ||
      (base_to_pose_source_ != "tf" && base_to_pose_source_ != "parameters"))
    {
      throw std::runtime_error("fastlio_pose_frame must be set and base_to_pose_source must be tf or parameters");
    }
    if (tf_lookup_timeout_sec_ <= 0.0) {
      throw std::runtime_error("tf_lookup_timeout_sec must be positive");
    }
    if (twist_source_ != "pose_difference" && twist_source_ != "input" &&
      twist_source_ != "zero")
    {
      throw std::runtime_error("twist_source must be pose_difference, input or zero");
    }
    if (twist_min_dt_sec_ <= 0.0 || twist_max_dt_sec_ <= twist_min_dt_sec_ ||
      twist_max_linear_mps_ <= 0.0 || twist_max_angular_radps_ <= 0.0 ||
      twist_linear_stddev_mps_ <= 0.0 || twist_angular_stddev_radps_ <= 0.0 ||
      max_input_stamp_age_sec_ <= 0.0 || max_odom_receive_gap_sec_ <= 0.0)
    {
      throw std::runtime_error("invalid odom twist/timestamp parameters");
    }
    if (!enable_odom_input_ && (publish_tf_ || publish_odom_)) {
      throw std::runtime_error("enable_odom_input must be true when publish_tf or publish_odom is true");
    }
    if (std::abs(fastlio_source_forward_sign_) < std::numeric_limits<double>::epsilon() ||
      std::abs(fastlio_source_left_sign_) < std::numeric_limits<double>::epsilon() ||
      std::abs(fastlio_source_up_sign_) < std::numeric_limits<double>::epsilon())
    {
      throw std::runtime_error("fastlio source axis signs must be non-zero");
    }
    (void)axis_remap_matrix(
      fastlio_source_forward_axis_, fastlio_source_forward_sign_,
      fastlio_source_left_axis_, fastlio_source_left_sign_,
      fastlio_source_up_axis_, fastlio_source_up_sign_);
    if (republish_body_cloud_ && input_cloud_topic_ == output_cloud_topic_) {
      throw std::runtime_error("input_cloud_topic and output_cloud_topic must be different");
    }
  }

  Eigen::Affine3d configured_base_to_pose() const
  {
    return xyz_rpy_to_affine(
      base_to_pose_x_, base_to_pose_y_, base_to_pose_z_,
      base_to_pose_roll_, base_to_pose_pitch_, base_to_pose_yaw_);
  }

  Eigen::Matrix3d fastlio_to_ros_remap() const
  {
    if (fastlio_input_already_ros_frame_) {
      return Eigen::Matrix3d::Identity();
    }
    return axis_remap_matrix(
      fastlio_source_forward_axis_, fastlio_source_forward_sign_,
      fastlio_source_left_axis_, fastlio_source_left_sign_,
      fastlio_source_up_axis_, fastlio_source_up_sign_);
  }

  Eigen::Affine3d fastlio_pose_to_ros(const Eigen::Affine3d & raw_pose) const
  {
    if (fastlio_input_already_ros_frame_) {
      return raw_pose;
    }
    return remap_transform(raw_pose, fastlio_to_ros_remap());
  }

  bool ensure_base_to_pose()
  {
    if (has_base_t_pose_) {
      return true;
    }

    try {
      const auto tf_msg = tf_buffer_->lookupTransform(
        base_frame_, fastlio_pose_frame_, tf2::TimePointZero, tf2::durationFromSec(tf_lookup_timeout_sec_));
      base_t_pose_ = transform_to_affine(tf_msg);
      has_base_t_pose_ = true;
      RCLCPP_INFO(
        get_logger(), "Loaded static transform %s -> %s from TF", base_frame_.c_str(),
        fastlio_pose_frame_.c_str());
      return true;
    } catch (const std::exception & e) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Waiting for static TF %s -> %s before publishing odom -> base_link: %s",
        base_frame_.c_str(), fastlio_pose_frame_.c_str(), e.what());
      return false;
    }
  }

  bool input_frames_are_acceptable(const nav_msgs::msg::Odometry & msg)
  {
    const bool parent_ok = msg.header.frame_id.empty() || msg.header.frame_id == fastlio_odom_frame_;
    const bool child_ok = msg.child_frame_id.empty() ||
      msg.child_frame_id == fastlio_body_frame_ ||
      std::find(
      fastlio_body_frame_aliases_.begin(), fastlio_body_frame_aliases_.end(),
      msg.child_frame_id) != fastlio_body_frame_aliases_.end();
    if (parent_ok && child_ok) {
      return true;
    }

    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 3000,
      "FAST-LIO odom frame mismatch: got %s -> %s, expected %s -> %s",
      msg.header.frame_id.c_str(), msg.child_frame_id.c_str(),
      fastlio_odom_frame_.c_str(), fastlio_body_frame_.c_str());
    return !strict_input_frames_;
  }

  void zero_twist(nav_msgs::msg::Odometry & odom) const
  {
    odom.twist.twist.linear.x = 0.0;
    odom.twist.twist.linear.y = 0.0;
    odom.twist.twist.linear.z = 0.0;
    odom.twist.twist.angular.x = 0.0;
    odom.twist.twist.angular.y = 0.0;
    odom.twist.twist.angular.z = 0.0;
  }

  void set_twist_covariance(nav_msgs::msg::Odometry & odom, const bool valid) const
  {
    std::fill(odom.twist.covariance.begin(), odom.twist.covariance.end(), 0.0);
    const double linear_variance = twist_linear_stddev_mps_ * twist_linear_stddev_mps_;
    const double angular_variance = twist_angular_stddev_radps_ * twist_angular_stddev_radps_;
    // 无效速度不是精确的零速度，使用较大的协方差让下游不要把它当成可靠测量。
    const double invalid_multiplier = valid ? 1.0 : 100.0;
    odom.twist.covariance[0] = linear_variance * invalid_multiplier;
    odom.twist.covariance[7] = linear_variance * invalid_multiplier;
    odom.twist.covariance[14] = linear_variance * invalid_multiplier;
    odom.twist.covariance[21] = angular_variance * invalid_multiplier;
    odom.twist.covariance[28] = angular_variance * invalid_multiplier;
    odom.twist.covariance[35] = angular_variance * invalid_multiplier;
  }

  bool derive_pose_difference_twist(
    const Eigen::Affine3d & odom_t_base,
    const builtin_interfaces::msg::Time & input_stamp,
    const std::chrono::steady_clock::time_point & receive_time,
    nav_msgs::msg::Odometry & output)
  {
    bool valid = false;
    double dt_sec = 0.0;
    if (has_previous_pose_) {
      if (!is_zero_stamp(input_stamp) && !is_zero_stamp(previous_input_stamp_)) {
        // 原始时间戳即使不是系统时间，相邻帧间隔仍可安全用于速度差分。
        dt_sec = stamp_delta_sec(input_stamp, previous_input_stamp_);
      }
      if (dt_sec <= 0.0) {
        dt_sec = std::chrono::duration<double>(receive_time - previous_receive_time_).count();
      }

      if (dt_sec >= twist_min_dt_sec_ && dt_sec <= twist_max_dt_sec_) {
        const Eigen::Vector3d delta_world =
          odom_t_base.translation() - previous_odom_t_base_.translation();
        // Nav2 的 Odometry twist 约定在 child_frame_id（这里是 base_link）坐标系表达。
        const Eigen::Vector3d linear_body = odom_t_base.rotation().transpose() * delta_world / dt_sec;
        const Eigen::Matrix3d delta_rotation =
          previous_odom_t_base_.rotation().transpose() * odom_t_base.rotation();
        const Eigen::AngleAxisd angle_axis(delta_rotation);
        const Eigen::Vector3d angular_body =
          angle_axis.axis() * angle_axis.angle() / dt_sec;
        if (linear_body.allFinite() && angular_body.allFinite() &&
          linear_body.norm() <= twist_max_linear_mps_ &&
          angular_body.norm() <= twist_max_angular_radps_)
        {
          output.twist.twist.linear.x = linear_body.x();
          output.twist.twist.linear.y = linear_body.y();
          output.twist.twist.linear.z = linear_body.z();
          output.twist.twist.angular.x = angular_body.x();
          output.twist.twist.angular.y = angular_body.y();
          output.twist.twist.angular.z = angular_body.z();
          valid = true;
        } else {
          RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 2000,
            "Rejecting pose-difference twist: dt=%.3f linear=%.3f angular=%.3f",
            dt_sec, linear_body.norm(), angular_body.norm());
        }
      } else {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 2000,
          "Rejecting pose-difference twist: invalid dt=%.3f sec (allowed %.3f..%.3f)",
          dt_sec, twist_min_dt_sec_, twist_max_dt_sec_);
      }
    }

    previous_odom_t_base_ = odom_t_base;
    previous_input_stamp_ = input_stamp;
    previous_receive_time_ = receive_time;
    has_previous_pose_ = true;
    if (!valid) {
      zero_twist(output);
    }
    set_twist_covariance(output, valid);
    return valid;
  }

  void copy_input_twist(const nav_msgs::msg::Odometry & input, nav_msgs::msg::Odometry & output) const
  {
    Eigen::Vector3d linear{
      input.twist.twist.linear.x, input.twist.twist.linear.y, input.twist.twist.linear.z};
    Eigen::Vector3d angular{
      input.twist.twist.angular.x, input.twist.twist.angular.y, input.twist.twist.angular.z};
    if (!fastlio_input_already_ros_frame_) {
      linear = fastlio_to_ros_remap() * linear;
      angular = fastlio_to_ros_remap() * angular;
    }
    output.twist.twist.linear.x = linear.x();
    output.twist.twist.linear.y = linear.y();
    output.twist.twist.linear.z = linear.z();
    output.twist.twist.angular.x = angular.x();
    output.twist.twist.angular.y = angular.y();
    output.twist.twist.angular.z = angular.z();
    output.twist.covariance = input.twist.covariance;
  }

  void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    const auto receive_time = std::chrono::steady_clock::now();
    if (has_last_odom_receive_time_) {
      const double gap_sec =
        std::chrono::duration<double>(receive_time - last_odom_receive_time_).count();
      if (gap_sec > max_odom_receive_gap_sec_) {
        RCLCPP_WARN(
          get_logger(), "FAST-LIO odom receive gap %.3f sec exceeds %.3f sec", gap_sec,
          max_odom_receive_gap_sec_);
      }
    }
    last_odom_receive_time_ = receive_time;
    has_last_odom_receive_time_ = true;

    if (!input_frames_are_acceptable(*msg)) {
      return;
    }
    if (!ensure_base_to_pose()) {
      return;
    }

    if (input_stamp_is_ros_time_ && !is_zero_stamp(msg->header.stamp)) {
      const double age_sec = (get_clock()->now() - rclcpp::Time(msg->header.stamp)).seconds();
      if (age_sec > max_input_stamp_age_sec_) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 2000,
          "FAST-LIO odom stamp age %.3f sec exceeds %.3f sec", age_sec,
          max_input_stamp_age_sec_);
        if (reject_stale_input_odom_) {
          return;
        }
      }
    }

    // 先统一到 ROS 轴，再扣掉 base_link->FAST-LIO pose frame 外参。
    const Eigen::Affine3d fastlio_odom_t_pose_raw = pose_to_affine(msg->pose.pose);
    const Eigen::Affine3d odom_t_pose = fastlio_pose_to_ros(fastlio_odom_t_pose_raw);
    const Eigen::Affine3d odom_t_base = odom_t_pose * base_t_pose_.inverse();

    builtin_interfaces::msg::Time output_stamp = msg->header.stamp;
    if (restamp_outputs_with_ros_time_) {
      output_stamp = get_clock()->now();
    }

    if (publish_tf_) {
      tf_broadcaster_->sendTransform(
        affine_to_transform_stamped(odom_t_base, odom_frame_, base_frame_, output_stamp));
    }

    if (publish_odom_) {
      nav_msgs::msg::Odometry out = *msg;
      out.header.stamp = output_stamp;
      out.header.frame_id = odom_frame_;
      out.child_frame_id = base_frame_;
      out.pose.pose = affine_to_pose(odom_t_base);
      // copy_twist 是旧配置兼容项；未显式指定新模式时，旧 true 等价于 input。
      const std::string effective_twist_source =
        copy_twist_ && twist_source_ == "pose_difference" ? "input" : twist_source_;
      if (effective_twist_source == "pose_difference") {
        derive_pose_difference_twist(odom_t_base, msg->header.stamp, receive_time, out);
      } else if (effective_twist_source == "input") {
        copy_input_twist(*msg, out);
      } else {
        zero_twist(out);
        set_twist_covariance(out, false);
      }
      odom_pub_->publish(out);
    }
  }

  void cloud_callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    if (!msg->header.frame_id.empty() && msg->header.frame_id != fastlio_body_frame_) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 3000,
        "Republishing body cloud but input frame is %s, expected %s",
        msg->header.frame_id.c_str(), fastlio_body_frame_.c_str());
      if (strict_input_frames_) {
        return;
      }
    }

    sensor_msgs::msg::PointCloud2 out = *msg;
    if (!fastlio_input_already_ros_frame_) {
      remap_cloud_xyz(out, fastlio_to_ros_remap());
    }
    out.header.frame_id = republished_cloud_frame_.empty() ? imu_frame_ : republished_cloud_frame_;
    if (restamp_outputs_with_ros_time_) {
      out.header.stamp = get_clock()->now();
    }
    cloud_pub_->publish(out);
  }

  std::string fastlio_odom_topic_;
  std::string output_odom_topic_;
  std::string input_cloud_topic_;
  std::string output_cloud_topic_;
  std::string fastlio_odom_frame_;
  std::string fastlio_body_frame_;
  std::string odom_frame_;
  std::string base_frame_;
  std::string imu_frame_;
  std::string fastlio_pose_frame_;
  std::string republished_cloud_frame_;
  std::string base_to_imu_source_;
  std::string base_to_pose_source_;

  bool publish_tf_{true};
  bool publish_odom_{true};
  bool enable_odom_input_{true};
  bool republish_body_cloud_{true};
  bool restamp_outputs_with_ros_time_{true};
  bool strict_input_frames_{false};
  std::vector<std::string> fastlio_body_frame_aliases_;
  bool copy_twist_{false};
  std::string twist_source_{"pose_difference"};
  double twist_min_dt_sec_{0.02};
  double twist_max_dt_sec_{0.50};
  double twist_max_linear_mps_{3.0};
  double twist_max_angular_radps_{4.0};
  double twist_linear_stddev_mps_{0.08};
  double twist_angular_stddev_radps_{0.15};
  bool input_stamp_is_ros_time_{false};
  double max_input_stamp_age_sec_{0.50};
  bool reject_stale_input_odom_{false};
  double max_odom_receive_gap_sec_{0.50};
  bool fastlio_input_already_ros_frame_{false};
  double tf_lookup_timeout_sec_{0.05};
  std::string fastlio_source_forward_axis_{"z"};
  std::string fastlio_source_left_axis_{"x"};
  std::string fastlio_source_up_axis_{"y"};
  double fastlio_source_forward_sign_{1.0};
  double fastlio_source_left_sign_{1.0};
  double fastlio_source_up_sign_{1.0};
  std::string fastlio_vertical_axis_{"y"};
  double fastlio_lateral_axis_sign_{-1.0};

  double base_to_imu_x_{0.37};
  double base_to_imu_y_{0.0};
  double base_to_imu_z_{0.29};
  double base_to_imu_roll_{-0.0058817596};
  double base_to_imu_pitch_{-0.0053232542};
  double base_to_imu_yaw_{-0.0055501470};
  double base_to_pose_x_{0.37};
  double base_to_pose_y_{0.0};
  double base_to_pose_z_{0.29};
  double base_to_pose_roll_{-0.0058817596};
  double base_to_pose_pitch_{-0.0053232542};
  double base_to_pose_yaw_{-0.0055501470};

  bool has_base_t_pose_{false};
  Eigen::Affine3d base_t_pose_{Eigen::Affine3d::Identity()};
  bool has_previous_pose_{false};
  Eigen::Affine3d previous_odom_t_base_{Eigen::Affine3d::Identity()};
  builtin_interfaces::msg::Time previous_input_stamp_;
  std::chrono::steady_clock::time_point previous_receive_time_{};
  bool has_last_odom_receive_time_{false};
  std::chrono::steady_clock::time_point last_odom_receive_time_{};

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<FastlioOdomToBaseNode>());
  rclcpp::shutdown();
  return 0;
}
