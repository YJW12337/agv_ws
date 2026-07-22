#include <pcl/common/transforms.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>

#include <Eigen/Geometry>

#include <fastlio_loop_backend/msg/keyframe.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace
{
using Point = pcl::PointXYZINormal;
using Cloud = pcl::PointCloud<Point>;

struct PoseRecord
{
  std::uint32_t id{0};
  double stamp{0.0};
  std::string relative_pcd_path;
  std::filesystem::path absolute_pcd_path;
  Eigen::Vector3d translation{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond rotation{Eigen::Quaterniond::Identity()};
};

std::filesystem::path resolve_path(
  const std::filesystem::path & base_dir, const std::filesystem::path & raw_path)
{
  if (raw_path.is_absolute()) {
    return raw_path;
  }
  return base_dir / raw_path;
}

builtin_interfaces::msg::Time stamp_from_sec(const double stamp_sec)
{
  builtin_interfaces::msg::Time stamp;
  const double clamped = std::max(0.0, stamp_sec);
  stamp.sec = static_cast<std::int32_t>(std::floor(clamped));
  stamp.nanosec = static_cast<std::uint32_t>(
    std::round((clamped - static_cast<double>(stamp.sec)) * 1e9));
  if (stamp.nanosec >= 1000000000u) {
    ++stamp.sec;
    stamp.nanosec -= 1000000000u;
  }
  return stamp;
}

Eigen::Affine3f pose_to_affine(const PoseRecord & pose)
{
  Eigen::Affine3f transform = Eigen::Affine3f::Identity();
  transform.linear() = pose.rotation.cast<float>().toRotationMatrix();
  transform.translation() = pose.translation.cast<float>();
  return transform;
}

geometry_msgs::msg::Pose pose_to_msg(const PoseRecord & pose)
{
  geometry_msgs::msg::Pose msg;
  msg.position.x = pose.translation.x();
  msg.position.y = pose.translation.y();
  msg.position.z = pose.translation.z();
  msg.orientation.x = pose.rotation.x();
  msg.orientation.y = pose.rotation.y();
  msg.orientation.z = pose.rotation.z();
  msg.orientation.w = pose.rotation.w();
  return msg;
}

std::vector<PoseRecord> load_poses(
  const std::filesystem::path & session_dir, const std::string & poses_file)
{
  const auto poses_path = resolve_path(session_dir, poses_file);
  std::ifstream in(poses_path);
  if (!in) {
    throw std::runtime_error("failed to open poses file: " + poses_path.string());
  }

  std::vector<PoseRecord> poses;
  std::string line;
  std::size_t line_number = 0;
  while (std::getline(in, line)) {
    ++line_number;
    if (line.empty() || line.front() == '#') {
      continue;
    }

    PoseRecord pose;
    double qx = 0.0;
    double qy = 0.0;
    double qz = 0.0;
    double qw = 1.0;
    std::istringstream ss(line);
    if (!(ss >> pose.id >> pose.stamp >> pose.relative_pcd_path >> pose.translation.x() >>
      pose.translation.y() >> pose.translation.z() >> qx >> qy >> qz >> qw))
    {
      throw std::runtime_error(
        "invalid poses line " + std::to_string(line_number) + " in " + poses_path.string());
    }

    pose.absolute_pcd_path = resolve_path(session_dir, pose.relative_pcd_path);
    pose.rotation = Eigen::Quaterniond{qw, qx, qy, qz};
    if (pose.rotation.norm() < std::numeric_limits<double>::epsilon()) {
      pose.rotation = Eigen::Quaterniond::Identity();
    } else {
      pose.rotation.normalize();
    }
    poses.push_back(std::move(pose));
  }

  std::sort(poses.begin(), poses.end(), [](const PoseRecord & lhs, const PoseRecord & rhs) {
    return lhs.id < rhs.id;
  });
  return poses;
}

}  // namespace

class OfflineKeyframeReplayerNode final : public rclcpp::Node
{
public:
  OfflineKeyframeReplayerNode()
  : Node("offline_keyframe_replayer_node")
  {
    session_dir_param_ = declare_parameter<std::string>("session_dir", "mapping_sessions");
    poses_file_ = declare_parameter<std::string>("poses_file", "poses_optimized.txt");
    keyframe_topic_ =
      declare_parameter<std::string>("keyframe_topic", "/fastlio_loop/replay/keyframe");
    current_cloud_topic_ =
      declare_parameter<std::string>("current_cloud_topic", "/fastlio_loop/replay/current_cloud");
    accumulated_cloud_topic_ =
      declare_parameter<std::string>("accumulated_cloud_topic", "/fastlio_loop/replay/accumulated_cloud");
    odom_topic_ = declare_parameter<std::string>("odom_topic", "/fastlio_loop/replay/odom");
    path_topic_ = declare_parameter<std::string>("path_topic", "/fastlio_loop/replay/path");

    fixed_frame_id_ = declare_parameter<std::string>("fixed_frame_id", "map");
    keyframe_cloud_frame_id_ = declare_parameter<std::string>("keyframe_cloud_frame_id", "body");
    child_frame_id_ = declare_parameter<std::string>("child_frame_id", "base_link");
    replay_rate_hz_ = declare_parameter<double>("replay_rate_hz", 2.0);
    use_recorded_timing_ = declare_parameter<bool>("use_recorded_timing", false);
    recorded_time_speed_ = declare_parameter<double>("recorded_time_speed", 1.0);
    use_original_timestamps_ = declare_parameter<bool>("use_original_timestamps", false);
    repeat_ = declare_parameter<bool>("repeat", false);
    start_keyframe_id_ = declare_parameter<int>("start_keyframe_id", -1);
    end_keyframe_id_ = declare_parameter<int>("end_keyframe_id", -1);

    publish_keyframe_msg_ = declare_parameter<bool>("publish_keyframe_msg", true);
    publish_current_cloud_ = declare_parameter<bool>("publish_current_cloud", true);
    publish_accumulated_cloud_ = declare_parameter<bool>("publish_accumulated_cloud", true);
    accumulated_publish_stride_ = declare_parameter<int>("accumulated_publish_stride", 1);
    publish_odom_ = declare_parameter<bool>("publish_odom", true);
    publish_path_ = declare_parameter<bool>("publish_path", true);

    validate_parameters();
    load_session();
    setup_publishers();
    setup_timer();

    RCLCPP_INFO(
      get_logger(),
      "Offline keyframe replay from session files only: session=%s poses=%s keyframes=%zu rate=%.2f Hz",
      session_dir_.string().c_str(), poses_file_.c_str(), poses_.size(), replay_rate_hz_);
  }

private:
  void validate_parameters() const
  {
    if (session_dir_param_.empty()) {
      throw std::runtime_error("session_dir must not be empty");
    }
    if (poses_file_.empty()) {
      throw std::runtime_error("poses_file must not be empty");
    }
    if (!publish_keyframe_msg_ && !publish_current_cloud_ && !publish_accumulated_cloud_ &&
      !publish_odom_ && !publish_path_)
    {
      throw std::runtime_error("at least one publish output must be enabled");
    }
    if (publish_keyframe_msg_ && keyframe_topic_.empty()) {
      throw std::runtime_error("keyframe_topic must not be empty when publish_keyframe_msg=true");
    }
    if (!use_recorded_timing_ && replay_rate_hz_ <= 0.0) {
      throw std::runtime_error("replay_rate_hz must be positive when use_recorded_timing=false");
    }
    if (recorded_time_speed_ <= 0.0) {
      throw std::runtime_error("recorded_time_speed must be positive");
    }
    if (accumulated_publish_stride_ <= 0) {
      throw std::runtime_error("accumulated_publish_stride must be positive");
    }
  }

  void load_session()
  {
    session_dir_ = std::filesystem::path(session_dir_param_);
    poses_ = load_poses(session_dir_, poses_file_);
    if (poses_.empty()) {
      throw std::runtime_error("poses file has no keyframes: " + resolve_path(session_dir_, poses_file_).string());
    }

    poses_.erase(
      std::remove_if(
        poses_.begin(), poses_.end(),
        [this](const PoseRecord & pose) {
          if (start_keyframe_id_ >= 0 && pose.id < static_cast<std::uint32_t>(start_keyframe_id_)) {
            return true;
          }
          if (end_keyframe_id_ >= 0 && pose.id > static_cast<std::uint32_t>(end_keyframe_id_)) {
            return true;
          }
          return false;
        }),
      poses_.end());
    if (poses_.empty()) {
      throw std::runtime_error("selected keyframe range is empty");
    }

    first_pose_stamp_ = poses_.front().stamp;
    path_msg_.header.frame_id = fixed_frame_id_;
  }

  void setup_publishers()
  {
    if (publish_keyframe_msg_) {
      keyframe_pub_ = create_publisher<fastlio_loop_backend::msg::Keyframe>(keyframe_topic_, rclcpp::QoS(20));
    }
    if (publish_current_cloud_) {
      current_cloud_pub_ =
        create_publisher<sensor_msgs::msg::PointCloud2>(current_cloud_topic_, rclcpp::SensorDataQoS());
    }
    if (publish_accumulated_cloud_) {
      accumulated_cloud_pub_ =
        create_publisher<sensor_msgs::msg::PointCloud2>(accumulated_cloud_topic_, rclcpp::QoS(1));
    }
    if (publish_odom_) {
      odom_pub_ = create_publisher<nav_msgs::msg::Odometry>(odom_topic_, rclcpp::QoS(20));
    }
    if (publish_path_) {
      path_pub_ = create_publisher<nav_msgs::msg::Path>(path_topic_, rclcpp::QoS(1).transient_local());
    }
  }

  void setup_timer()
  {
    replay_start_wall_time_ = std::chrono::steady_clock::now();
    if (use_recorded_timing_) {
      timer_ = create_wall_timer(
        std::chrono::milliseconds(10), std::bind(&OfflineKeyframeReplayerNode::timer_callback, this));
    } else {
      timer_ = create_wall_timer(
        std::chrono::duration<double>(1.0 / replay_rate_hz_),
        std::bind(&OfflineKeyframeReplayerNode::timer_callback, this));
    }
  }

  void timer_callback()
  {
    if (next_pose_index_ >= poses_.size()) {
      if (repeat_) {
        reset_replay();
      } else {
        RCLCPP_INFO_ONCE(get_logger(), "Offline keyframe replay finished: %zu keyframes", poses_.size());
        timer_->cancel();
        return;
      }
    }

    if (use_recorded_timing_ && !recorded_time_due()) {
      return;
    }

    publish_pose(poses_[next_pose_index_]);
    ++next_pose_index_;
  }

  bool recorded_time_due() const
  {
    const auto now = std::chrono::steady_clock::now();
    const auto elapsed = std::chrono::duration<double>(now - replay_start_wall_time_).count();
    const double target = (poses_[next_pose_index_].stamp - first_pose_stamp_) / recorded_time_speed_;
    return elapsed + 1e-6 >= std::max(0.0, target);
  }

  void reset_replay()
  {
    next_pose_index_ = 0;
    accumulated_cloud_.clear();
    path_msg_.poses.clear();
    replay_start_wall_time_ = std::chrono::steady_clock::now();
    RCLCPP_INFO(get_logger(), "Restart offline keyframe replay");
  }

  builtin_interfaces::msg::Time now_stamp()
  {
    return get_clock()->now();
  }

  builtin_interfaces::msg::Time replay_stamp(const PoseRecord & pose)
  {
    return use_original_timestamps_ ? stamp_from_sec(pose.stamp) : now_stamp();
  }

  void publish_pose(const PoseRecord & pose)
  {
    Cloud local_cloud;
    if (pcl::io::loadPCDFile<Point>(pose.absolute_pcd_path.string(), local_cloud) != 0) {
      RCLCPP_WARN(
        get_logger(), "Skip keyframe %u, failed to load %s",
        pose.id, pose.absolute_pcd_path.string().c_str());
      return;
    }
    if (local_cloud.empty()) {
      RCLCPP_WARN(get_logger(), "Skip empty keyframe %u: %s", pose.id, pose.absolute_pcd_path.string().c_str());
      return;
    }

    const auto stamp = replay_stamp(pose);
    publish_keyframe_message(pose, local_cloud, stamp);

    Cloud world_cloud;
    pcl::transformPointCloud(local_cloud, world_cloud, pose_to_affine(pose));
    publish_cloud(world_cloud, current_cloud_pub_, stamp, fixed_frame_id_);

    if (accumulated_cloud_pub_) {
      accumulated_cloud_ += world_cloud;
      if (next_pose_index_ % static_cast<std::size_t>(accumulated_publish_stride_) == 0) {
        publish_cloud(accumulated_cloud_, accumulated_cloud_pub_, stamp, fixed_frame_id_);
      }
    }

    publish_odometry(pose, stamp);
    publish_path(pose, stamp);

    RCLCPP_INFO(
      get_logger(), "Replayed optimized keyframe %u/%u: points=%zu pcd=%s",
      pose.id, poses_.back().id, local_cloud.size(), pose.relative_pcd_path.c_str());
  }

  void publish_keyframe_message(
    const PoseRecord & pose, const Cloud & local_cloud, const builtin_interfaces::msg::Time & stamp)
  {
    if (!keyframe_pub_) {
      return;
    }

    sensor_msgs::msg::PointCloud2 cloud_msg;
    pcl::toROSMsg(local_cloud, cloud_msg);
    cloud_msg.header.stamp = stamp;
    cloud_msg.header.frame_id = keyframe_cloud_frame_id_;

    fastlio_loop_backend::msg::Keyframe keyframe_msg;
    keyframe_msg.header.stamp = stamp;
    keyframe_msg.header.frame_id = fixed_frame_id_;
    keyframe_msg.id = pose.id;
    keyframe_msg.cloud = cloud_msg;
    keyframe_msg.pose = pose_to_msg(pose);
    keyframe_msg.session_dir = session_dir_.string();
    keyframe_msg.pcd_path = pose.relative_pcd_path;
    keyframe_pub_->publish(keyframe_msg);
  }

  void publish_cloud(
    const Cloud & cloud,
    const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr & publisher,
    const builtin_interfaces::msg::Time & stamp,
    const std::string & frame_id) const
  {
    if (!publisher) {
      return;
    }
    sensor_msgs::msg::PointCloud2 msg;
    pcl::toROSMsg(cloud, msg);
    msg.header.stamp = stamp;
    msg.header.frame_id = frame_id;
    publisher->publish(msg);
  }

  void publish_odometry(const PoseRecord & pose, const builtin_interfaces::msg::Time & stamp)
  {
    if (!odom_pub_) {
      return;
    }

    nav_msgs::msg::Odometry odom;
    odom.header.stamp = stamp;
    odom.header.frame_id = fixed_frame_id_;
    odom.child_frame_id = child_frame_id_;
    odom.pose.pose = pose_to_msg(pose);
    odom_pub_->publish(odom);
  }

  void publish_path(const PoseRecord & pose, const builtin_interfaces::msg::Time & stamp)
  {
    if (!path_pub_) {
      return;
    }

    geometry_msgs::msg::PoseStamped pose_stamped;
    pose_stamped.header.stamp = stamp;
    pose_stamped.header.frame_id = fixed_frame_id_;
    pose_stamped.pose = pose_to_msg(pose);
    path_msg_.header.stamp = stamp;
    path_msg_.poses.push_back(std::move(pose_stamped));
    path_pub_->publish(path_msg_);
  }

  std::string session_dir_param_;
  std::string poses_file_;
  std::string keyframe_topic_;
  std::string current_cloud_topic_;
  std::string accumulated_cloud_topic_;
  std::string odom_topic_;
  std::string path_topic_;
  std::string fixed_frame_id_;
  std::string keyframe_cloud_frame_id_;
  std::string child_frame_id_;
  double replay_rate_hz_{2.0};
  bool use_recorded_timing_{false};
  double recorded_time_speed_{1.0};
  bool use_original_timestamps_{false};
  bool repeat_{false};
  int start_keyframe_id_{-1};
  int end_keyframe_id_{-1};
  bool publish_keyframe_msg_{true};
  bool publish_current_cloud_{true};
  bool publish_accumulated_cloud_{true};
  int accumulated_publish_stride_{1};
  bool publish_odom_{true};
  bool publish_path_{true};

  std::filesystem::path session_dir_;
  std::vector<PoseRecord> poses_;
  std::size_t next_pose_index_{0};
  double first_pose_stamp_{0.0};
  std::chrono::steady_clock::time_point replay_start_wall_time_;

  Cloud accumulated_cloud_;
  nav_msgs::msg::Path path_msg_;

  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Publisher<fastlio_loop_backend::msg::Keyframe>::SharedPtr keyframe_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr current_cloud_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr accumulated_cloud_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<OfflineKeyframeReplayerNode>());
  rclcpp::shutdown();
  return 0;
}
