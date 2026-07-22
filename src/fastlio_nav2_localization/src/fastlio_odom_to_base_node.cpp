#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>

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
    if (base_to_imu_source_ == "parameters" && needs_odom_output) {
      base_t_imu_ = configured_base_to_imu();
      has_base_t_imu_ = true;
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
      cloud_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
        output_cloud_topic_, rclcpp::SensorDataQoS());
      cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        input_cloud_topic_, rclcpp::SensorDataQoS(),
        std::bind(&FastlioOdomToBaseNode::cloud_callback, this, std::placeholders::_1));
    }

    RCLCPP_INFO(
      get_logger(),
      "FAST-LIO odom bridge ready: odom_input=%s input=%s %s->%s output=%s->%s base_to_imu=%s cloud_relay=%s",
      enable_odom_input_ ? "enabled" : "disabled",
      fastlio_odom_topic_.c_str(), fastlio_odom_frame_.c_str(), fastlio_body_frame_.c_str(),
      odom_frame_.c_str(), base_frame_.c_str(), base_to_imu_source_.c_str(),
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
    copy_twist_ = declare_parameter<bool>("copy_twist", false);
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
    if (base_to_imu_source_ != "tf" && base_to_imu_source_ != "parameters") {
      throw std::runtime_error("base_to_imu_source must be tf or parameters");
    }
    if (tf_lookup_timeout_sec_ <= 0.0) {
      throw std::runtime_error("tf_lookup_timeout_sec must be positive");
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

  Eigen::Affine3d configured_base_to_imu() const
  {
    return xyz_rpy_to_affine(
      base_to_imu_x_, base_to_imu_y_, base_to_imu_z_,
      base_to_imu_roll_, base_to_imu_pitch_, base_to_imu_yaw_);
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

  bool ensure_base_to_imu()
  {
    if (has_base_t_imu_) {
      return true;
    }

    try {
      const auto tf_msg = tf_buffer_->lookupTransform(
        base_frame_, imu_frame_, tf2::TimePointZero, tf2::durationFromSec(tf_lookup_timeout_sec_));
      base_t_imu_ = transform_to_affine(tf_msg);
      has_base_t_imu_ = true;
      RCLCPP_INFO(
        get_logger(), "Loaded static transform %s -> %s from TF", base_frame_.c_str(),
        imu_frame_.c_str());
      return true;
    } catch (const std::exception & e) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Waiting for static TF %s -> %s before publishing odom -> base_link: %s",
        base_frame_.c_str(), imu_frame_.c_str(), e.what());
      return false;
    }
  }

  bool input_frames_are_acceptable(const nav_msgs::msg::Odometry & msg)
  {
    const bool parent_ok = msg.header.frame_id.empty() || msg.header.frame_id == fastlio_odom_frame_;
    const bool child_ok = msg.child_frame_id.empty() || msg.child_frame_id == fastlio_body_frame_;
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

  void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    if (!input_frames_are_acceptable(*msg)) {
      return;
    }
    if (!ensure_base_to_imu()) {
      return;
    }

    // FAST-LIO 的 body 语义对应内置 IMU；先统一到 ROS 轴，再扣掉 base_link->imu_link 外参。
    const Eigen::Affine3d fastlio_odom_t_imu_raw = pose_to_affine(msg->pose.pose);
    const Eigen::Affine3d odom_t_imu = fastlio_pose_to_ros(fastlio_odom_t_imu_raw);
    const Eigen::Affine3d odom_t_base = odom_t_imu * base_t_imu_.inverse();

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
      if (!copy_twist_) {
        out.twist.twist.linear.x = 0.0;
        out.twist.twist.linear.y = 0.0;
        out.twist.twist.linear.z = 0.0;
        out.twist.twist.angular.x = 0.0;
        out.twist.twist.angular.y = 0.0;
        out.twist.twist.angular.z = 0.0;
        std::fill(out.twist.covariance.begin(), out.twist.covariance.end(), 0.0);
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
  std::string republished_cloud_frame_;
  std::string base_to_imu_source_;

  bool publish_tf_{true};
  bool publish_odom_{true};
  bool enable_odom_input_{true};
  bool republish_body_cloud_{true};
  bool restamp_outputs_with_ros_time_{true};
  bool strict_input_frames_{false};
  bool copy_twist_{false};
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

  bool has_base_t_imu_{false};
  Eigen::Affine3d base_t_imu_{Eigen::Affine3d::Identity()};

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
