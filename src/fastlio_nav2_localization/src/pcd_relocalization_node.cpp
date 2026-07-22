#include <pcl/common/transforms.h>
#include <pcl/filters/filter.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/registration/ndt.h>
#include <pcl_conversions/pcl_conversions.h>

#include <small_gicp/pcl/pcl_registration.hpp>

#include <Eigen/Geometry>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2/time.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <unordered_set>
#include <utility>
#include <vector>

#ifndef FASTLIO_NAV2_LOCALIZATION_NODE_NAME
#define FASTLIO_NAV2_LOCALIZATION_NODE_NAME "pcd_relocalization_node"
#endif

#ifdef FASTLIO_NAV2_INITIAL_SUBMAP_DEFAULTS
constexpr bool kInitialSubmapDefaults = true;
#else
constexpr bool kInitialSubmapDefaults = false;
#endif

namespace
{
using Point = pcl::PointXYZI;
using Cloud = pcl::PointCloud<Point>;

constexpr double kPi = 3.14159265358979323846;

struct PoseRecord
{
  std::uint32_t id{0};
  double stamp{0.0};
  std::filesystem::path pcd_path;
  Eigen::Vector3d translation{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond rotation{Eigen::Quaterniond::Identity()};
};

struct DescriptorRecord
{
  std::uint32_t id{0};
  Eigen::Affine3f pose{Eigen::Affine3f::Identity()};
  std::filesystem::path pcd_path;
  std::string descriptor_source{"raw_keyframe"};
  std::vector<float> descriptor;
  std::size_t nonzero_bins{0};
  std::size_t window_begin_index{0};
  std::size_t window_end_index{0};
  std::size_t window_center_index{0};
};

struct MatchResult
{
  bool valid{false};
  std::uint32_t candidate_id{0};
  std::size_t descriptor_index{0};
  double sc_distance{std::numeric_limits<double>::infinity()};
  double yaw_diff_deg{0.0};
  int sector_shift{0};
  const DescriptorRecord * record{nullptr};
};

struct BufferedFrame
{
  rclcpp::Time stamp;
  Eigen::Affine3f odom_t_lidar{Eigen::Affine3f::Identity()};
  Cloud::Ptr cloud_odom{new Cloud};
};

struct Rpy
{
  double roll_deg{0.0};
  double pitch_deg{0.0};
  double yaw_deg{0.0};
};

struct RegistrationAttempt
{
  bool converged{false};
  double fitness{std::numeric_limits<double>::infinity()};
  double overlap{0.0};
  double overlap_source_to_target{0.0};
  double overlap_target_to_source{0.0};
  double yaw_correction_deg{0.0};
  std::string initial_guess_type{"none"};
  Eigen::Matrix4f transform_internal{Eigen::Matrix4f::Identity()};
  Cloud::Ptr aligned_internal{new Cloud};
};

struct InitialGuess
{
  std::string type;
  Eigen::Affine3f transform_internal{Eigen::Affine3f::Identity()};
};

struct LocalizationCandidate
{
  bool valid{false};
  MatchResult candidate;
  RegistrationAttempt attempt;
  Eigen::Affine3f map_t_odom{Eigen::Affine3f::Identity()};
};

enum class LocalizationMode
{
  InitialGlobal,
  LocalTracking,
  GlobalRecovery,
};

const char * localization_mode_name(const LocalizationMode mode)
{
  switch (mode) {
    case LocalizationMode::InitialGlobal:
      return "INITIAL_GLOBAL";
    case LocalizationMode::LocalTracking:
      return "LOCAL_TRACKING";
    case LocalizationMode::GlobalRecovery:
      return "GLOBAL_RECOVERY";
  }
  return "UNKNOWN";
}

std::filesystem::path resolve_path(
  const std::filesystem::path & base_dir, const std::filesystem::path & raw_path)
{
  if (raw_path.is_absolute()) {
    return raw_path;
  }
  return base_dir / raw_path;
}

double normalize_degrees(double angle)
{
  while (angle > 180.0) {
    angle -= 360.0;
  }
  while (angle <= -180.0) {
    angle += 360.0;
  }
  return angle;
}

double rad_to_deg(const double rad)
{
  return rad * 180.0 / kPi;
}

Eigen::Affine3f pose_to_affine(const PoseRecord & pose)
{
  Eigen::Affine3f transform = Eigen::Affine3f::Identity();
  transform.linear() = pose.rotation.cast<float>().toRotationMatrix();
  transform.translation() = pose.translation.cast<float>();
  return transform;
}

Rpy rotation_to_rpy(const Eigen::Matrix3f & rotation)
{
  Rpy rpy;
  rpy.roll_deg = rad_to_deg(std::atan2(rotation(2, 1), rotation(2, 2)));
  rpy.pitch_deg = rad_to_deg(
    std::atan2(-rotation(2, 0), std::sqrt(rotation(2, 1) * rotation(2, 1) + rotation(2, 2) * rotation(2, 2))));
  rpy.yaw_deg = rad_to_deg(std::atan2(rotation(1, 0), rotation(0, 0)));
  return rpy;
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

float axis_sign(const double sign)
{
  return sign >= 0.0 ? 1.0f : -1.0f;
}

Eigen::Matrix3f input_to_internal_matrix(
  const std::string & source_forward_axis,
  const double source_forward_sign,
  const std::string & source_left_axis,
  const double source_left_sign,
  const std::string & source_up_axis,
  const double source_up_sign)
{
  Eigen::Matrix3f remap = Eigen::Matrix3f::Zero();
  remap(0, axis_index(source_forward_axis)) = axis_sign(source_forward_sign);
  remap(1, axis_index(source_left_axis)) = axis_sign(source_left_sign);
  remap(2, axis_index(source_up_axis)) = axis_sign(source_up_sign);
  if (std::abs(remap.determinant()) < 0.5f) {
    throw std::runtime_error("source axes must use x/y/z exactly once");
  }
  return remap;
}

Eigen::Matrix4f homogeneous_remap(const Eigen::Matrix3f & linear_remap)
{
  Eigen::Matrix4f remap = Eigen::Matrix4f::Identity();
  remap.block<3, 3>(0, 0) = linear_remap;
  return remap;
}

Eigen::Affine3f yaw_transform(const double yaw_deg)
{
  Eigen::Affine3f transform = Eigen::Affine3f::Identity();
  transform.linear() =
    Eigen::AngleAxisf(static_cast<float>(yaw_deg * kPi / 180.0), Eigen::Vector3f::UnitZ()).toRotationMatrix();
  return transform;
}

Eigen::Matrix3f scan_context_projection_rotation(
  const Eigen::Quaternionf & pose_rotation,
  const Eigen::Matrix3f & input_to_internal)
{
  const Eigen::Matrix3f body_to_world_input = pose_rotation.normalized().toRotationMatrix();
  const Eigen::Matrix3f body_to_world =
    input_to_internal * body_to_world_input * input_to_internal.inverse();
  const float yaw = std::atan2(body_to_world(1, 0), body_to_world(0, 0));
  const Eigen::Matrix3f world_to_heading =
    Eigen::AngleAxisf(-yaw, Eigen::Vector3f::UnitZ()).toRotationMatrix();
  return world_to_heading * body_to_world * input_to_internal;
}

std::vector<PoseRecord> load_poses(
  const std::filesystem::path & session_dir,
  const std::string & poses_file)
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

    std::istringstream ss(line);
    PoseRecord pose;
    std::string pcd_path;
    double qx = 0.0;
    double qy = 0.0;
    double qz = 0.0;
    double qw = 1.0;
    if (!(ss >> pose.id >> pose.stamp >> pcd_path >> pose.translation.x() >> pose.translation.y() >>
      pose.translation.z() >> qx >> qy >> qz >> qw))
    {
      throw std::runtime_error(
        "invalid poses line " + std::to_string(line_number) + " in " + poses_path.string());
    }

    pose.pcd_path = resolve_path(session_dir, pcd_path);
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

Cloud::Ptr load_cloud(const std::filesystem::path & path)
{
  auto cloud = std::make_shared<Cloud>();
  if (pcl::io::loadPCDFile<Point>(path.string(), *cloud) != 0) {
    throw std::runtime_error("failed to load PCD: " + path.string());
  }
  std::vector<int> finite_indices;
  pcl::removeNaNFromPointCloud(*cloud, *cloud, finite_indices);
  cloud->is_dense = false;
  return cloud;
}

Cloud::Ptr voxel_downsample(const Cloud::Ptr & input, const double leaf_size)
{
  if (!input || input->empty() || leaf_size <= 0.0) {
    return input;
  }

  pcl::VoxelGrid<Point> voxel;
  voxel.setInputCloud(input);
  voxel.setLeafSize(
    static_cast<float>(leaf_size), static_cast<float>(leaf_size), static_cast<float>(leaf_size));
  auto output = std::make_shared<Cloud>();
  voxel.filter(*output);
  output->is_dense = false;
  return output;
}

Cloud::Ptr transform_cloud(const Cloud::Ptr & input, const Eigen::Affine3f & transform)
{
  auto output = std::make_shared<Cloud>();
  if (!input || input->empty()) {
    return output;
  }
  pcl::transformPointCloud(*input, *output, transform.matrix());
  output->is_dense = false;
  return output;
}

Cloud::Ptr merge_clouds(const std::vector<Cloud::Ptr> & clouds)
{
  auto merged = std::make_shared<Cloud>();
  std::size_t total = 0;
  for (const auto & cloud : clouds) {
    if (cloud) {
      total += cloud->size();
    }
  }
  merged->points.reserve(total);
  for (const auto & cloud : clouds) {
    if (cloud && !cloud->empty()) {
      *merged += *cloud;
    }
  }
  merged->width = static_cast<std::uint32_t>(merged->size());
  merged->height = 1;
  merged->is_dense = false;
  return merged;
}

Cloud::Ptr crop_local_radius(
  const Cloud::Ptr & input,
  const Eigen::Vector3f & center,
  const double radius)
{
  if (!input || input->empty() || radius <= 0.0) {
    return input;
  }

  const double radius_sq = radius * radius;
  auto output = std::make_shared<Cloud>();
  output->points.reserve(input->size());
  for (const auto & point : input->points) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
      continue;
    }
    const Eigen::Vector3f delta{point.x - center.x(), point.y - center.y(), point.z - center.z()};
    if (delta.squaredNorm() <= radius_sq) {
      output->push_back(point);
    }
  }
  output->width = static_cast<std::uint32_t>(output->size());
  output->height = 1;
  output->is_dense = false;
  return output;
}

Cloud::Ptr filter_source_cloud(
  const Cloud::Ptr & input,
  const bool enable_range_filter,
  const double min_range,
  const double max_range,
  const bool enable_z_filter,
  const double min_z,
  const double max_z)
{
  if (!input || input->empty() || (!enable_range_filter && !enable_z_filter)) {
    return input;
  }

  auto output = std::make_shared<Cloud>();
  output->points.reserve(input->size());
  const double min_range_sq = min_range * min_range;
  const double max_range_sq = max_range * max_range;
  for (const auto & point : input->points) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
      continue;
    }
    if (enable_range_filter) {
      const double range_sq = static_cast<double>(point.x) * point.x + static_cast<double>(point.y) * point.y;
      if (range_sq < min_range_sq || range_sq > max_range_sq) {
        continue;
      }
    }
    if (enable_z_filter && (point.z < min_z || point.z > max_z)) {
      continue;
    }
    output->push_back(point);
  }
  output->width = static_cast<std::uint32_t>(output->size());
  output->height = 1;
  output->is_dense = false;
  return output;
}

double nearest_overlap_ratio(
  const Cloud::Ptr & source,
  const Cloud::Ptr & target,
  const double max_distance)
{
  if (!source || !target || source->empty() || target->empty()) {
    return 0.0;
  }

  pcl::KdTreeFLANN<Point> tree;
  tree.setInputCloud(target);
  std::vector<int> indices(1);
  std::vector<float> distances(1);
  const float max_distance_sq = static_cast<float>(max_distance * max_distance);

  std::size_t inliers = 0;
  std::size_t valid = 0;
  for (const auto & point : source->points) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
      continue;
    }
    ++valid;
    if (tree.nearestKSearch(point, 1, indices, distances) > 0 && distances.front() <= max_distance_sq) {
      ++inliers;
    }
  }

  if (valid == 0) {
    return 0.0;
  }
  return static_cast<double>(inliers) / static_cast<double>(valid);
}

double nearest_mean_squared_distance(
  const Cloud::Ptr & source,
  const Cloud::Ptr & target,
  const double max_distance)
{
  if (!source || !target || source->empty() || target->empty()) {
    return std::numeric_limits<double>::infinity();
  }

  pcl::KdTreeFLANN<Point> tree;
  tree.setInputCloud(target);
  std::vector<int> indices(1);
  std::vector<float> distances(1);
  const double max_distance_sq = max_distance > 0.0 ?
    max_distance * max_distance :
    std::numeric_limits<double>::infinity();

  double distance_sum = 0.0;
  std::size_t valid = 0;
  for (const auto & point : source->points) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
      continue;
    }
    ++valid;
    if (tree.nearestKSearch(point, 1, indices, distances) > 0) {
      distance_sum += std::min(static_cast<double>(distances.front()), max_distance_sq);
    } else if (std::isfinite(max_distance_sq)) {
      distance_sum += max_distance_sq;
    }
  }

  if (valid == 0) {
    return std::numeric_limits<double>::infinity();
  }
  return distance_sum / static_cast<double>(valid);
}

double registration_attempt_quality(const RegistrationAttempt & attempt)
{
  const double fitness =
    std::isfinite(attempt.fitness) ? std::clamp(attempt.fitness, 0.0, 10.0) : 10.0;
  const double converged_bonus = attempt.converged ? 1000.0 : 0.0;
  // 走廊或重复结构中 fitness 可能很低但位姿偏移，优先选择 overlap 更好的结果。
  return converged_bonus +
         200.0 * attempt.overlap +
         120.0 * attempt.overlap_source_to_target +
         80.0 * attempt.overlap_target_to_source -
         fitness -
         0.02 * std::abs(attempt.yaw_correction_deg);
}

Eigen::Affine3f transform_stamped_to_affine(const geometry_msgs::msg::TransformStamped & msg)
{
  Eigen::Affine3f transform = Eigen::Affine3f::Identity();
  const auto & t = msg.transform.translation;
  const auto & r = msg.transform.rotation;
  Eigen::Quaternionf q{
    static_cast<float>(r.w),
    static_cast<float>(r.x),
    static_cast<float>(r.y),
    static_cast<float>(r.z)};
  if (q.norm() < std::numeric_limits<float>::epsilon()) {
    q = Eigen::Quaternionf::Identity();
  } else {
    q.normalize();
  }
  transform.linear() = q.toRotationMatrix();
  transform.translation() = Eigen::Vector3f{
    static_cast<float>(t.x), static_cast<float>(t.y), static_cast<float>(t.z)};
  return transform;
}

geometry_msgs::msg::TransformStamped affine_to_transform_stamped(
  const Eigen::Affine3f & transform,
  const std::string & parent,
  const std::string & child,
  const rclcpp::Time & stamp)
{
  geometry_msgs::msg::TransformStamped msg;
  msg.header.stamp = stamp;
  msg.header.frame_id = parent;
  msg.child_frame_id = child;
  msg.transform.translation.x = transform.translation().x();
  msg.transform.translation.y = transform.translation().y();
  msg.transform.translation.z = transform.translation().z();
  Eigen::Quaternionf q(transform.rotation());
  q.normalize();
  msg.transform.rotation.x = q.x();
  msg.transform.rotation.y = q.y();
  msg.transform.rotation.z = q.z();
  msg.transform.rotation.w = q.w();
  return msg;
}

std_msgs::msg::String make_status(const std::string & text)
{
  std_msgs::msg::String msg;
  msg.data = text;
  return msg;
}

}  // namespace

class PcdRelocalizationNode final : public rclcpp::Node
{
public:
  PcdRelocalizationNode()
  : Node(FASTLIO_NAV2_LOCALIZATION_NODE_NAME)
  {
    declare_and_load_parameters();
    validate_parameters();

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    status_pub_ = create_publisher<std_msgs::msg::String>(status_topic_, rclcpp::QoS(10));
    if (publish_debug_clouds_) {
      local_submap_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(local_submap_topic_, rclcpp::QoS(2));
      target_submap_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(target_submap_topic_, rclcpp::QoS(2));
      aligned_submap_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(aligned_submap_topic_, rclcpp::QoS(2));
    }

    load_historical_database();

    cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      pointcloud_topic_, rclcpp::SensorDataQoS(),
      std::bind(&PcdRelocalizationNode::cloud_callback, this, std::placeholders::_1));

    const auto period = std::chrono::duration_cast<std::chrono::milliseconds>(
      std::chrono::duration<double>(relocalization_period_sec_));
    relocalization_timer_ = create_wall_timer(period, std::bind(&PcdRelocalizationNode::relocalize, this));
    const auto map_odom_period = std::chrono::duration_cast<std::chrono::milliseconds>(
      std::chrono::duration<double>(map_odom_publish_period_sec_));
    map_odom_timer_ = create_wall_timer(
      map_odom_period, std::bind(&PcdRelocalizationNode::publish_latest_map_to_odom, this));

    RCLCPP_INFO(
      get_logger(),
      "PCD relocalization ready: session=%s keyframes=%zu map_points=%zu backend=%s mode=%s odom_prior=%s radius=%.1f frames=%s->%s->%s map_odom_tf=%.2fHz",
      session_dir_.string().c_str(), descriptors_.size(), global_map_ ? global_map_->size() : 0,
      registration_backend_.c_str(), localization_mode_param_.c_str(),
      use_odom_prior_tracking_ ? "true" : "false", odom_prior_target_radius_m_,
      map_frame_.c_str(), odom_frame_.c_str(), base_frame_.c_str(),
      1.0 / map_odom_publish_period_sec_);
  }

private:
  void declare_and_load_parameters()
  {
    const std::string default_status_topic =
      kInitialSubmapDefaults ? "/fastlio_nav2/initial_localization_status" :
      "/fastlio_nav2/relocalization_status";
    const std::string default_local_submap_topic =
      kInitialSubmapDefaults ? "/fastlio_nav2/initial/local_submap" :
      "/fastlio_nav2/local_submap";
    const std::string default_target_submap_topic =
      kInitialSubmapDefaults ? "/fastlio_nav2/initial/target_submap" :
      "/fastlio_nav2/target_submap";
    const std::string default_aligned_submap_topic =
      kInitialSubmapDefaults ? "/fastlio_nav2/initial/aligned_submap" :
      "/fastlio_nav2/aligned_submap";

    session_dir_ = declare_parameter<std::string>(
      "session_dir", "mapping_sessions/2026-06-05");
    poses_file_ = declare_parameter<std::string>("poses_file", "poses_optimized.txt");
    keyframes_dir_ = declare_parameter<std::string>("keyframes_dir", "keyframes");
    global_map_pcd_ = declare_parameter<std::string>("global_map_pcd", "red_yellow_removed_map.pcd");

    pointcloud_topic_ = declare_parameter<std::string>("pointcloud_topic", "/cloud_registered_imu");
    map_frame_ = declare_parameter<std::string>("map_frame", "map");
    odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
    lidar_frame_ = declare_parameter<std::string>("lidar_frame", "imu_link");
    tf_lookup_timeout_sec_ = declare_parameter<double>("tf_lookup_timeout_sec", 0.10);
    use_latest_tf_on_extrapolation_ = declare_parameter<bool>("use_latest_tf_on_extrapolation", true);

    min_accumulated_frames_ = declare_parameter<int>("min_accumulated_frames", 3);
    max_accumulated_frames_ = declare_parameter<int>("max_accumulated_frames", 30);
    local_submap_duration_sec_ = declare_parameter<double>("local_submap_duration_sec", 8.0);
    local_submap_radius_m_ = declare_parameter<double>("local_submap_radius_m", 35.0);
    local_submap_voxel_leaf_size_ = declare_parameter<double>("local_submap_voxel_leaf_size", 0.25);
    relocalization_period_sec_ = declare_parameter<double>("relocalization_period_sec", 2.0);
    map_odom_publish_period_sec_ = declare_parameter<double>("map_odom_publish_period_sec", 0.05);
    relocalize_once_ = declare_parameter<bool>("relocalize_once", kInitialSubmapDefaults);
    localization_mode_param_ = declare_parameter<std::string>("localization_mode", "auto");
    use_odom_prior_tracking_ = declare_parameter<bool>("use_odom_prior_tracking", true);
    odom_prior_target_radius_m_ = declare_parameter<double>("odom_prior_target_radius_m", 12.0);
    local_tracking_failures_before_global_ =
      declare_parameter<int>("local_tracking_failures_before_global", 3);
    global_recovery_min_interval_sec_ =
      declare_parameter<double>("global_recovery_min_interval_sec", 5.0);

    num_rings_ = declare_parameter<int>("num_rings", 20);
    num_sectors_ = declare_parameter<int>("num_sectors", kInitialSubmapDefaults ? 90 : 60);
    min_radius_m_ = declare_parameter<double>("min_radius_m", 1.0);
    max_radius_m_ = declare_parameter<double>("max_radius_m", kInitialSubmapDefaults ? 22.0 : 20.0);
    height_offset_m_ = declare_parameter<double>("height_offset_m", 0.0);
    enable_descriptor_z_filter_ = declare_parameter<bool>("enable_descriptor_z_filter", false);
    descriptor_min_z_m_ = declare_parameter<double>("descriptor_min_z_m", -0.2);
    descriptor_max_z_m_ = declare_parameter<double>("descriptor_max_z_m", 1.6);
    source_forward_axis_ = declare_parameter<std::string>("source_forward_axis", "z");
    source_left_axis_ = declare_parameter<std::string>("source_left_axis", "x");
    source_up_axis_ = declare_parameter<std::string>("source_up_axis", "y");
    source_forward_sign_ = declare_parameter<double>("source_forward_sign", 1.0);
    source_left_sign_ = declare_parameter<double>("source_left_sign", 1.0);
    source_up_sign_ = declare_parameter<double>("source_up_sign", 1.0);
    // 兼容旧参数名；新版配置使用显式 forward/left/up 三轴。
    input_vertical_axis_ = declare_parameter<std::string>("input_vertical_axis", "y");
    input_lateral_axis_sign_ = declare_parameter<double>("input_lateral_axis_sign", -1.0);
    source_already_ros_frame_ = declare_parameter<bool>("source_already_ros_frame", true);
    level_cloud_ = declare_parameter<bool>("level_cloud", true);
    descriptor_keyframe_stride_ = declare_parameter<int>("descriptor_keyframe_stride", 1);
    descriptor_database_mode_ = declare_parameter<std::string>(
      "descriptor_database_mode",
      kInitialSubmapDefaults ? "sliding_corrected_submaps" : "keyframe_corrected_submaps");
    submap_window_size_ = declare_parameter<int>("submap_window_size", 5);
    submap_stride_ = declare_parameter<int>("submap_stride", 2);
    submap_min_window_poses_ = declare_parameter<int>("submap_min_window_poses", 3);
    submap_pose_crop_radius_m_ = declare_parameter<double>("submap_pose_crop_radius_m", 14.0);
    use_corrected_map_descriptors_ = declare_parameter<bool>("use_corrected_map_descriptors", true);
    descriptor_submap_radius_m_ = declare_parameter<double>(
      "descriptor_submap_radius_m", kInitialSubmapDefaults ? 20.0 : 0.0);
    fallback_to_raw_keyframe_descriptors_ =
      declare_parameter<bool>("fallback_to_raw_keyframe_descriptors", !kInitialSubmapDefaults);
    fallback_to_raw_keyframe_target_ =
      declare_parameter<bool>("fallback_to_raw_keyframe_target", !kInitialSubmapDefaults);
    top_k_candidates_ = declare_parameter<int>("top_k_candidates", kInitialSubmapDefaults ? 15 : 3);
    initial_top_k_candidates_ = declare_parameter<int>("initial_top_k_candidates", 50);
    global_recovery_top_k_candidates_ =
      declare_parameter<int>("global_recovery_top_k_candidates", top_k_candidates_);
    enable_candidate_spatial_dedup_ =
      declare_parameter<bool>("enable_candidate_spatial_dedup", true);
    candidate_spatial_dedup_radius_m_ =
      declare_parameter<double>("candidate_spatial_dedup_radius_m", 3.0);
    candidate_neighbor_expansion_ =
      declare_parameter<int>("candidate_neighbor_expansion", 1);
    max_sc_distance_ = declare_parameter<double>("max_sc_distance", 0.25);
    min_descriptor_nonzero_bins_ =
      declare_parameter<int>("min_descriptor_nonzero_bins", kInitialSubmapDefaults ? 80 : 50);
    min_match_valid_sectors_ =
      declare_parameter<int>("min_match_valid_sectors", kInitialSubmapDefaults ? 10 : 6);

    global_map_voxel_leaf_size_ = declare_parameter<double>("global_map_voxel_leaf_size", 0.20);
    target_submap_radius_m_ = declare_parameter<double>(
      "target_submap_radius_m", kInitialSubmapDefaults ? 22.0 : 28.0);
    fallback_keyframe_half_window_ = declare_parameter<int>("fallback_keyframe_half_window", 5);
    min_source_points_ = declare_parameter<int>("min_source_points", 500);
    min_target_points_ = declare_parameter<int>("min_target_points", 1000);

    registration_backend_ = declare_parameter<std::string>("registration_backend", "small_gicp");
    registration_voxel_leaf_size_ = declare_parameter<double>("registration_voxel_leaf_size", 0.30);
    enable_source_range_filter_ = declare_parameter<bool>("enable_source_range_filter", true);
    source_min_range_m_ = declare_parameter<double>("source_min_range_m", 1.0);
    source_max_range_m_ = declare_parameter<double>("source_max_range_m", 35.0);
    enable_source_z_filter_ = declare_parameter<bool>("enable_source_z_filter", true);
    source_min_z_m_ = declare_parameter<double>("source_min_z_m", -1.2);
    source_max_z_m_ = declare_parameter<double>("source_max_z_m", 3.0);
    gicp_max_iterations_ = declare_parameter<int>("gicp_max_iterations", 48);
    gicp_max_correspondence_distance_ = declare_parameter<double>("gicp_max_correspondence_distance", 2.0);
    gicp_transformation_epsilon_ = declare_parameter<double>("gicp_transformation_epsilon", 1e-4);
    gicp_euclidean_fitness_epsilon_ = declare_parameter<double>("gicp_euclidean_fitness_epsilon", 1e-4);
    fitness_score_max_range_ = declare_parameter<double>("fitness_score_max_range", 2.0);
    small_gicp_num_threads_ = declare_parameter<int>("small_gicp_num_threads", 0);
    small_gicp_correspondence_randomness_ = declare_parameter<int>("small_gicp_correspondence_randomness", 15);
    small_gicp_rotation_epsilon_ = declare_parameter<double>("small_gicp_rotation_epsilon", 1e-4);
    ndt_resolution_ = declare_parameter<double>("ndt_resolution", 1.0);
    ndt_step_size_ = declare_parameter<double>("ndt_step_size", 0.10);

    max_fitness_score_ = declare_parameter<double>("max_fitness_score", 0.50);
    overlap_distance_m_ = declare_parameter<double>("overlap_distance_m", 0.50);
    min_overlap_ratio_ = declare_parameter<double>("min_overlap_ratio", 0.35);
    max_candidate_translation_m_ = declare_parameter<double>("max_candidate_translation_m", 8.0);
    max_z_diff_m_ = declare_parameter<double>("max_z_diff_m", 0.8);
    max_roll_pitch_deg_ = declare_parameter<double>("max_roll_pitch_deg", 8.0);
    max_map_odom_roll_pitch_deg_ = declare_parameter<double>("max_map_odom_roll_pitch_deg", 5.0);
    publish_planar_map_to_odom_ = declare_parameter<bool>("publish_planar_map_to_odom", true);
    constrain_registration_to_ground_vehicle_ =
      declare_parameter<bool>("constrain_registration_to_ground_vehicle", true);
    planar_map_odom_z_ = declare_parameter<double>("planar_map_odom_z", 0.0);
    max_yaw_correction_deg_ = declare_parameter<double>("max_yaw_correction_deg", 45.0);
    max_map_odom_jump_m_ = declare_parameter<double>("max_map_odom_jump_m", 2.0);
    max_map_odom_jump_yaw_deg_ = declare_parameter<double>("max_map_odom_jump_yaw_deg", 20.0);
    require_initial_confirmation_ = declare_parameter<bool>("require_initial_confirmation", true);
    initial_confirmation_count_ = declare_parameter<int>("initial_confirmation_count", 3);
    initial_vote_window_size_ = declare_parameter<int>("initial_vote_window_size", 8);
    initial_confirmation_max_translation_m_ =
      declare_parameter<double>("initial_confirmation_max_translation_m", 0.8);
    initial_confirmation_max_yaw_deg_ = declare_parameter<double>("initial_confirmation_max_yaw_deg", 8.0);

    publish_debug_clouds_ = declare_parameter<bool>("publish_debug_clouds", true);
    local_submap_topic_ = declare_parameter<std::string>("local_submap_topic", default_local_submap_topic);
    target_submap_topic_ = declare_parameter<std::string>("target_submap_topic", default_target_submap_topic);
    aligned_submap_topic_ = declare_parameter<std::string>("aligned_submap_topic", default_aligned_submap_topic);
    status_topic_ = declare_parameter<std::string>("status_topic", default_status_topic);

    // launch 文件用空字符串表示“不覆盖 yaml”，这里恢复成配置里的实用默认值。
    if (session_dir_.empty()) {
      session_dir_ = "mapping_sessions/2026-06-05";
    }
    if (map_frame_.empty()) {
      map_frame_ = "map";
    }
    if (odom_frame_.empty()) {
      odom_frame_ = "odom";
    }
    if (base_frame_.empty()) {
      base_frame_ = "base_link";
    }
    if (lidar_frame_.empty()) {
      lidar_frame_ = "imu_link";
    }
  }

  void validate_parameters() const
  {
    if (session_dir_.empty() || poses_file_.empty()) {
      throw std::runtime_error("session_dir and poses_file must not be empty");
    }
    if (map_frame_.empty() || odom_frame_.empty() || base_frame_.empty() || lidar_frame_.empty()) {
      throw std::runtime_error("map_frame, odom_frame, base_frame and lidar_frame must not be empty");
    }
    if (tf_lookup_timeout_sec_ <= 0.0 || relocalization_period_sec_ <= 0.0 ||
      map_odom_publish_period_sec_ <= 0.0)
    {
      throw std::runtime_error("time parameters must be positive");
    }
    if (localization_mode_param_ != "auto" && localization_mode_param_ != "global_only") {
      throw std::runtime_error("localization_mode must be auto or global_only");
    }
    if (odom_prior_target_radius_m_ <= 0.0 || local_tracking_failures_before_global_ <= 0 ||
      global_recovery_min_interval_sec_ < 0.0)
    {
      throw std::runtime_error("odom prior tracking parameters are invalid");
    }
    if (min_accumulated_frames_ <= 0 || max_accumulated_frames_ < min_accumulated_frames_) {
      throw std::runtime_error("requires 0 < min_accumulated_frames <= max_accumulated_frames");
    }
    if (local_submap_duration_sec_ <= 0.0 || local_submap_radius_m_ <= 0.0) {
      throw std::runtime_error("local submap parameters must be positive");
    }
    if (num_rings_ <= 0 || num_sectors_ <= 0 || max_radius_m_ <= min_radius_m_) {
      throw std::runtime_error("invalid Scan Context ring/sector/radius parameters");
    }
    if (enable_descriptor_z_filter_ && descriptor_max_z_m_ <= descriptor_min_z_m_) {
      throw std::runtime_error("descriptor z filter max must be larger than min");
    }
    if (std::abs(source_forward_sign_) < std::numeric_limits<double>::epsilon() ||
      std::abs(source_left_sign_) < std::numeric_limits<double>::epsilon() ||
      std::abs(source_up_sign_) < std::numeric_limits<double>::epsilon())
    {
      throw std::runtime_error("source axis signs must be non-zero");
    }
    (void)input_to_internal_matrix(
      source_forward_axis_, source_forward_sign_,
      source_left_axis_, source_left_sign_,
      source_up_axis_, source_up_sign_);
    if (max_map_odom_roll_pitch_deg_ < 0.0) {
      throw std::runtime_error("max_map_odom_roll_pitch_deg must be non-negative");
    }
    if (descriptor_keyframe_stride_ <= 0 || top_k_candidates_ <= 0 ||
      initial_top_k_candidates_ <= 0 || global_recovery_top_k_candidates_ <= 0)
    {
      throw std::runtime_error("descriptor_keyframe_stride and top-K candidate counts must be positive");
    }
    if (candidate_spatial_dedup_radius_m_ < 0.0 || candidate_neighbor_expansion_ < 0) {
      throw std::runtime_error("candidate spatial dedup/neighbor expansion parameters are invalid");
    }
    if (descriptor_database_mode_ != "keyframe_corrected_submaps" &&
      descriptor_database_mode_ != "sliding_corrected_submaps")
    {
      throw std::runtime_error(
        "descriptor_database_mode must be keyframe_corrected_submaps or sliding_corrected_submaps");
    }
    if (submap_window_size_ <= 0 || submap_stride_ <= 0 || submap_min_window_poses_ <= 0 ||
      submap_min_window_poses_ > submap_window_size_ || submap_pose_crop_radius_m_ <= 0.0)
    {
      throw std::runtime_error("sliding submap parameters are invalid");
    }
    if (descriptor_submap_radius_m_ < 0.0) {
      throw std::runtime_error("descriptor_submap_radius_m must be non-negative");
    }
    if (descriptor_database_mode_ == "keyframe_corrected_submaps" &&
      !use_corrected_map_descriptors_ && !fallback_to_raw_keyframe_descriptors_)
    {
      throw std::runtime_error(
        "at least one descriptor source must be enabled: corrected map or raw keyframe fallback");
    }
    if (min_match_valid_sectors_ < 0 || min_match_valid_sectors_ > num_sectors_) {
      throw std::runtime_error("min_match_valid_sectors must be in [0, num_sectors]");
    }
    if (target_submap_radius_m_ <= 0.0 || fallback_keyframe_half_window_ < 0) {
      throw std::runtime_error("target submap parameters are invalid");
    }
    if (min_source_points_ <= 0 || min_target_points_ <= 0) {
      throw std::runtime_error("min_source_points and min_target_points must be positive");
    }
    if (registration_backend_ != "small_gicp" && registration_backend_ != "ndt") {
      throw std::runtime_error("registration_backend must be small_gicp or ndt");
    }
    if (source_max_range_m_ <= source_min_range_m_ || source_max_z_m_ <= source_min_z_m_) {
      throw std::runtime_error("source range/z filter max must be larger than min");
    }
    if (gicp_max_iterations_ <= 0 || gicp_max_correspondence_distance_ <= 0.0 ||
      gicp_transformation_epsilon_ <= 0.0 || gicp_euclidean_fitness_epsilon_ <= 0.0)
    {
      throw std::runtime_error("registration iteration/epsilon parameters must be positive");
    }
    if (small_gicp_num_threads_ < 0 || small_gicp_correspondence_randomness_ <= 0 ||
      small_gicp_rotation_epsilon_ <= 0.0)
    {
      throw std::runtime_error("small_gicp parameters are invalid");
    }
    if (ndt_resolution_ <= 0.0 || ndt_step_size_ <= 0.0) {
      throw std::runtime_error("ndt_resolution and ndt_step_size must be positive");
    }
    if (overlap_distance_m_ <= 0.0 || min_overlap_ratio_ < 0.0 || min_overlap_ratio_ > 1.0) {
      throw std::runtime_error("overlap parameters are invalid");
    }
    if (initial_confirmation_count_ <= 0 || initial_vote_window_size_ <= 0 ||
      initial_vote_window_size_ < initial_confirmation_count_ ||
      initial_confirmation_max_translation_m_ < 0.0 ||
      initial_confirmation_max_yaw_deg_ < 0.0)
    {
      throw std::runtime_error("initial confirmation parameters are invalid");
    }
  }

  void load_historical_database()
  {
    const auto session_dir = std::filesystem::path(session_dir_);
    if (!std::filesystem::exists(session_dir)) {
      throw std::runtime_error("session_dir does not exist: " + session_dir.string());
    }
    session_dir_ = session_dir;
    poses_ = load_poses(session_dir_, poses_file_);
    if (poses_.empty()) {
      throw std::runtime_error("poses file has no keyframes");
    }

    raw_fastlio_to_ros_ = input_to_internal_matrix(
      source_forward_axis_, source_forward_sign_,
      source_left_axis_, source_left_sign_,
      source_up_axis_, source_up_sign_);
    raw_fastlio_to_ros_h_ = homogeneous_remap(raw_fastlio_to_ros_);

    // 历史 FAST-LIO 资产在加载边界统一转成 ROS/Nav2 轴；配准内部也使用同一套 ROS 轴。
    input_to_internal_ = Eigen::Matrix3f::Identity();
    input_to_internal_h_ = Eigen::Matrix4f::Identity();

    load_global_map();
    build_scan_context_database();
  }

  void build_scan_context_database()
  {
    if (descriptor_database_mode_ == "sliding_corrected_submaps") {
      build_sliding_corrected_submap_database();
      return;
    }

    descriptors_.clear();
    std::size_t loaded = 0;
    std::size_t corrected_used = 0;
    std::size_t corrected_empty = 0;
    std::size_t corrected_sparse = 0;
    std::size_t raw_used = 0;
    std::size_t raw_sparse = 0;
    const bool corrected_available =
      use_corrected_map_descriptors_ && global_map_ && !global_map_->empty();

    if (use_corrected_map_descriptors_) {
      RCLCPP_INFO(
        get_logger(),
        "Building Scan Context database from corrected map submaps: enabled=%s available=%s radius=%.1f fallback_raw=%s",
        use_corrected_map_descriptors_ ? "true" : "false",
        corrected_available ? "true" : "false",
        descriptor_submap_radius(),
        fallback_to_raw_keyframe_descriptors_ ? "true" : "false");
      if (!corrected_available) {
        RCLCPP_WARN(
          get_logger(),
          "Corrected map descriptors requested but global map is empty; %s",
          fallback_to_raw_keyframe_descriptors_ ? "falling back to raw keyframes" :
          "no raw fallback is enabled");
      }
    }

    for (std::size_t i = 0; i < poses_.size(); i += static_cast<std::size_t>(descriptor_keyframe_stride_)) {
      const auto & pose = poses_[i];
      try {
        const auto pose_ros = historical_pose_to_ros(pose_to_affine(pose));
        std::vector<float> descriptor;
        std::size_t nonzero_bins = 0;
        std::string descriptor_source;

        if (corrected_available) {
          // 与后续精配准 target 保持同源：从 red_yellow_removed_map.pcd 裁剪 corrected submap，
          // 再变回该历史关键帧的 LiDAR 局部坐标生成 Scan Context。
          const auto corrected_cloud = build_corrected_descriptor_cloud(pose_ros);
          if (corrected_cloud && !corrected_cloud->empty()) {
            descriptor = make_descriptor(*corrected_cloud, Eigen::Quaternionf(pose_ros.rotation()));
            nonzero_bins = descriptor_nonzero_bins(descriptor);
            if (nonzero_bins >= static_cast<std::size_t>(min_descriptor_nonzero_bins_)) {
              descriptor_source = "corrected_map";
              ++corrected_used;
            } else {
              ++corrected_sparse;
              descriptor.clear();
            }
          } else {
            ++corrected_empty;
          }
        }

        if (descriptor.empty()) {
          if (!fallback_to_raw_keyframe_descriptors_) {
            continue;
          }
          const auto raw_cloud = historical_cloud_to_ros(load_cloud(pose.pcd_path));
          descriptor = make_descriptor(*raw_cloud, Eigen::Quaternionf(pose_ros.rotation()));
          nonzero_bins = descriptor_nonzero_bins(descriptor);
          if (nonzero_bins < static_cast<std::size_t>(min_descriptor_nonzero_bins_)) {
            ++raw_sparse;
            continue;
          }
          descriptor_source = "raw_keyframe";
          ++raw_used;
        }

        descriptors_.push_back(
          DescriptorRecord{
            pose.id, pose_ros, pose.pcd_path, descriptor_source, std::move(descriptor), nonzero_bins, i, i, i});
        ++loaded;
      } catch (const std::exception & e) {
        RCLCPP_WARN(get_logger(), "Skip descriptor keyframe %u: %s", pose.id, e.what());
      }
      if (loaded > 0 && loaded % 50 == 0) {
        RCLCPP_INFO(get_logger(), "Loaded SC descriptors: %zu", loaded);
      }
    }

    if (descriptors_.empty()) {
      throw std::runtime_error("no valid Scan Context descriptors were loaded");
    }
    RCLCPP_INFO(
      get_logger(),
      "Scan Context database loaded: descriptors=%zu corrected_map=%zu raw_keyframe=%zu corrected_empty=%zu corrected_sparse=%zu raw_sparse=%zu",
      descriptors_.size(), corrected_used, raw_used, corrected_empty, corrected_sparse, raw_sparse);
  }

  void build_sliding_corrected_submap_database()
  {
    descriptors_.clear();
    if (!global_map_ || global_map_->empty()) {
      throw std::runtime_error(
        "sliding_corrected_submaps requires a non-empty red_yellow_removed_map.pcd/global_map_pcd");
    }

    std::size_t loaded = 0;
    std::size_t sparse_cloud = 0;
    std::size_t sparse_descriptor = 0;
    const std::size_t window = static_cast<std::size_t>(submap_window_size_);
    const std::size_t stride = static_cast<std::size_t>(submap_stride_);
    const std::size_t min_window = static_cast<std::size_t>(submap_min_window_poses_);

    RCLCPP_INFO(
      get_logger(),
      "Building sliding corrected-submap SC database: poses=%zu window=%zu stride=%zu pose_crop=%.1f descriptor_radius=%.1f top_k=%d raw_fallback=%s",
      poses_.size(), window, stride, submap_pose_crop_radius_m_, descriptor_submap_radius(),
      top_k_candidates_, fallback_to_raw_keyframe_descriptors_ ? "true" : "false");

    for (std::size_t begin = 0; begin < poses_.size(); begin += stride) {
      const std::size_t exclusive_end = std::min(begin + window, poses_.size());
      if (exclusive_end <= begin || exclusive_end - begin < min_window) {
        break;
      }
      const std::size_t end = exclusive_end - 1;
      const std::size_t center = begin + (exclusive_end - begin) / 2;

      try {
        const auto anchor_pose = historical_pose_to_ros(pose_to_affine(poses_.at(center)));
        const auto map_submap = crop_global_map_by_pose_window(begin, end, submap_pose_crop_radius_m_);
        if (!map_submap || map_submap->size() < static_cast<std::size_t>(min_target_points_)) {
          ++sparse_cloud;
          continue;
        }

        const auto lidar_t_map = anchor_pose.inverse();
        auto local_submap = transform_cloud(map_submap, lidar_t_map);
        local_submap = crop_local_radius(local_submap, Eigen::Vector3f::Zero(), descriptor_submap_radius());
        const auto descriptor = make_descriptor(*local_submap, Eigen::Quaternionf(anchor_pose.rotation()));
        const auto nonzero_bins = descriptor_nonzero_bins(descriptor);
        if (nonzero_bins < static_cast<std::size_t>(min_descriptor_nonzero_bins_)) {
          ++sparse_descriptor;
          continue;
        }

        descriptors_.push_back(
          DescriptorRecord{
            poses_.at(center).id,
            anchor_pose,
            poses_.at(center).pcd_path,
            "sliding_corrected_submap",
            descriptor,
            nonzero_bins,
            begin,
            end,
            center});
        ++loaded;
      } catch (const std::exception & e) {
        RCLCPP_WARN(
          get_logger(), "Skip sliding submap window [%zu,%zu]: %s", begin, end, e.what());
      }

      if (loaded > 0 && loaded % 50 == 0) {
        RCLCPP_INFO(get_logger(), "Loaded sliding SC submaps: %zu", loaded);
      }
    }

    if (descriptors_.empty()) {
      throw std::runtime_error("no valid sliding corrected-submap Scan Context descriptors were loaded");
    }
    RCLCPP_INFO(
      get_logger(),
      "Sliding corrected-submap SC database loaded: descriptors=%zu sparse_cloud=%zu sparse_descriptor=%zu",
      descriptors_.size(), sparse_cloud, sparse_descriptor);
  }

  void load_global_map()
  {
    const auto global_map_path = resolve_path(session_dir_, global_map_pcd_);
    if (!std::filesystem::exists(global_map_path)) {
      RCLCPP_WARN(
        get_logger(), "Global map PCD not found, target submap will fall back to keyframes: %s",
        global_map_path.string().c_str());
      global_map_.reset(new Cloud);
      return;
    }

    RCLCPP_INFO(get_logger(), "Loading global map: %s", global_map_path.string().c_str());
    global_map_ = historical_cloud_to_ros(load_cloud(global_map_path));
    RCLCPP_INFO(get_logger(), "Global map raw points: %zu", global_map_->size());
    global_map_ = voxel_downsample(global_map_, global_map_voxel_leaf_size_);
    RCLCPP_INFO(get_logger(), "Global map downsampled points: %zu", global_map_->size());

    if (!global_map_->empty()) {
      global_map_tree_.setInputCloud(global_map_);
    }
  }

  double descriptor_submap_radius() const
  {
    if (descriptor_submap_radius_m_ > 0.0) {
      return descriptor_submap_radius_m_;
    }
    return std::max(target_submap_radius_m_, max_radius_m_);
  }

  Cloud::Ptr build_corrected_descriptor_cloud(const Eigen::Affine3f & map_t_lidar) const
  {
    const double radius = descriptor_submap_radius();
    const auto map_crop = crop_global_map(map_t_lidar.translation(), radius);
    if (!map_crop || map_crop->empty()) {
      return Cloud::Ptr(new Cloud);
    }

    const Eigen::Affine3f lidar_t_map = map_t_lidar.inverse();
    auto local = transform_cloud(map_crop, lidar_t_map);
    return crop_local_radius(local, Eigen::Vector3f::Zero(), radius);
  }

  bool lookup_odom_to_source(
    const std::string & source_frame,
    const rclcpp::Time & stamp,
    Eigen::Affine3f & odom_t_source)
  {
    try {
      const auto tf_msg = tf_buffer_->lookupTransform(
        odom_frame_, source_frame, stamp, tf2::durationFromSec(tf_lookup_timeout_sec_));
      odom_t_source = source_transform_to_ros(transform_stamped_to_affine(tf_msg));
      return true;
    } catch (const std::exception & exact_error) {
      if (!use_latest_tf_on_extrapolation_) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 2000,
          "Waiting for TF %s -> %s at cloud stamp: %s",
          odom_frame_.c_str(), source_frame.c_str(), exact_error.what());
        return false;
      }

      try {
        // FAST-LIO 的点云和里程计时间戳偶尔会轻微错开；启动定位时优先不中断局部子图累计。
        const auto latest_tf_msg = tf_buffer_->lookupTransform(
          odom_frame_, source_frame, tf2::TimePointZero, tf2::durationFromSec(tf_lookup_timeout_sec_));
        odom_t_source = source_transform_to_ros(transform_stamped_to_affine(latest_tf_msg));
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 3000,
          "Using latest TF %s -> %s because exact cloud stamp lookup failed: %s",
          odom_frame_.c_str(), source_frame.c_str(), exact_error.what());
        return true;
      } catch (const std::exception & latest_error) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 2000,
          "Waiting for TF %s -> %s: exact failed: %s; latest failed: %s",
          odom_frame_.c_str(), source_frame.c_str(), exact_error.what(), latest_error.what());
        return false;
      }
    }
  }

  void cloud_callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    const std::string source_frame = msg->header.frame_id.empty() ? lidar_frame_ : msg->header.frame_id;
    Eigen::Affine3f odom_t_lidar;
    if (!lookup_odom_to_source(source_frame, rclcpp::Time(msg->header.stamp), odom_t_lidar)) {
      return;
    }

    Cloud::Ptr cloud_lidar(new Cloud);
    pcl::fromROSMsg(*msg, *cloud_lidar);
    std::vector<int> finite_indices;
    pcl::removeNaNFromPointCloud(*cloud_lidar, *cloud_lidar, finite_indices);
    if (cloud_lidar->empty()) {
      return;
    }

    cloud_lidar = source_cloud_to_ros(cloud_lidar);
    auto cloud_odom = transform_cloud(cloud_lidar, odom_t_lidar);

    std::lock_guard<std::mutex> lock(buffer_mutex_);
    BufferedFrame frame;
    frame.stamp = rclcpp::Time(msg->header.stamp);
    frame.odom_t_lidar = odom_t_lidar;
    frame.cloud_odom = cloud_odom;
    frames_.push_back(std::move(frame));
    latest_stamp_ = rclcpp::Time(msg->header.stamp);
    latest_odom_t_lidar_ = odom_t_lidar;
    prune_frames_locked();
  }

  void prune_frames_locked()
  {
    while (static_cast<int>(frames_.size()) > max_accumulated_frames_) {
      frames_.pop_front();
    }
    if (frames_.empty()) {
      return;
    }
    const rclcpp::Time latest = frames_.back().stamp;
    while (!frames_.empty() && (latest - frames_.front().stamp).seconds() > local_submap_duration_sec_) {
      frames_.pop_front();
    }
  }

  void relocalize()
  {
    publish_last_map_to_odom(latest_stamp_);

    if (relocalize_once_ && has_localization_) {
      return;
    }

    std::vector<BufferedFrame> snapshot;
    {
      std::lock_guard<std::mutex> lock(buffer_mutex_);
      if (static_cast<int>(frames_.size()) < min_accumulated_frames_) {
        publish_status("waiting_for_local_submap frames=" + std::to_string(frames_.size()));
        return;
      }
      snapshot.assign(frames_.begin(), frames_.end());
    }

    const auto & latest_frame = snapshot.back();
    auto source_local_raw = build_current_local_submap(snapshot, latest_frame.odom_t_lidar);
    if (!source_local_raw || source_local_raw->size() < static_cast<std::size_t>(min_source_points_)) {
      publish_status("reject source_points=" + std::to_string(source_local_raw ? source_local_raw->size() : 0));
      return;
    }

    const auto source_internal = prepare_source_for_registration(source_local_raw);
    if (source_internal->size() < static_cast<std::size_t>(min_source_points_)) {
      publish_status("reject filtered_source=" + std::to_string(source_internal->size()));
      return;
    }

    if (using_auto_state_machine() && !has_localization_) {
      localization_mode_ = LocalizationMode::InitialGlobal;
    }

    if (using_auto_state_machine() && has_localization_ &&
      localization_mode_ == LocalizationMode::LocalTracking && use_odom_prior_tracking_)
    {
      if (try_local_tracking(source_local_raw, source_internal, latest_frame)) {
        local_tracking_failures_ = 0;
        return;
      }

      ++local_tracking_failures_;
      if (local_tracking_failures_ < local_tracking_failures_before_global_) {
        publish_status(
          "mode=LOCAL_TRACKING reject local_tracking_failed failures=" +
          std::to_string(local_tracking_failures_) + "/" +
          std::to_string(local_tracking_failures_before_global_));
        return;
      }

      localization_mode_ = LocalizationMode::GlobalRecovery;
      publish_status(
        "switch_mode mode=GLOBAL_RECOVERY reason=local_tracking_failures failures=" +
        std::to_string(local_tracking_failures_));
    }

    if (using_auto_state_machine() && localization_mode_ == LocalizationMode::GlobalRecovery) {
      const auto now = get_clock()->now();
      if (last_global_recovery_attempt_time_.nanoseconds() > 0 &&
        (now - last_global_recovery_attempt_time_).seconds() < global_recovery_min_interval_sec_)
      {
        publish_status("mode=GLOBAL_RECOVERY waiting_interval");
        return;
      }
      last_global_recovery_attempt_time_ = now;
    }

    const auto current_descriptor = make_descriptor(
      *source_local_raw, Eigen::Quaternionf(latest_frame.odom_t_lidar.rotation()));
    if (descriptor_nonzero_bins(current_descriptor) < static_cast<std::size_t>(min_descriptor_nonzero_bins_)) {
      publish_status(
        std::string("mode=") + localization_mode_name(localization_mode_) +
        " reject sparse_current_descriptor");
      return;
    }

    auto best_valid = run_global_localization(
      current_descriptor, source_local_raw, source_internal, latest_frame);
    if (best_valid.valid) {
      if (!has_localization_ && !confirm_initial_localization(best_valid)) {
        return;
      }
      const auto accepted_mode = localization_mode_;
      accept_localization(best_valid, latest_frame.stamp);
      if (using_auto_state_machine()) {
        localization_mode_ = LocalizationMode::LocalTracking;
        local_tracking_failures_ = 0;
      }
      publish_status(
        std::string("mode=") + localization_mode_name(accepted_mode) +
        " next=" + localization_mode_name(localization_mode_) + " " +
        make_accept_status(best_valid.candidate, best_valid.attempt, best_valid.map_t_odom));
      return;
    }

    publish_status(
      std::string("mode=") + localization_mode_name(localization_mode_) +
      " reject all_global_candidates_failed");
  }

  bool using_auto_state_machine() const
  {
    return localization_mode_param_ == "auto";
  }

  bool try_local_tracking(
    const Cloud::Ptr & source_local_raw,
    const Cloud::Ptr & source_internal,
    const BufferedFrame & latest_frame)
  {
    const Eigen::Affine3f predicted_map_t_lidar = last_map_t_odom_ * latest_frame.odom_t_lidar;
    const auto target_raw = build_prediction_target_submap(predicted_map_t_lidar);
    if (!target_raw || target_raw->size() < static_cast<std::size_t>(min_target_points_)) {
      publish_status(
        "mode=LOCAL_TRACKING reject target_points=" +
        std::to_string(target_raw ? target_raw->size() : 0));
      return false;
    }

    const auto target_internal = prepare_target_for_registration(target_raw);
    if (target_internal->size() < static_cast<std::size_t>(min_target_points_)) {
      publish_status(
        "mode=LOCAL_TRACKING reject filtered_target=" + std::to_string(target_internal->size()));
      return false;
    }

    MatchResult odom_prior_candidate;
    odom_prior_candidate.valid = true;
    odom_prior_candidate.sc_distance = 0.0;
    const auto attempt = run_registration(
      odom_prior_candidate, source_internal, target_internal, latest_frame.odom_t_lidar);
    const Eigen::Affine3f map_t_lidar = transform_to_output_frame(attempt.transform_internal);
    const auto reasons = evaluate_attempt(
      odom_prior_candidate, attempt, map_t_lidar, latest_frame.odom_t_lidar);
    publish_debug_clouds(source_local_raw, target_raw, attempt.aligned_internal, latest_frame.stamp);

    if (!reasons.empty()) {
      publish_status(
        "mode=LOCAL_TRACKING " +
        make_reject_status(odom_prior_candidate, attempt, reasons, map_t_lidar, latest_frame.odom_t_lidar));
      return false;
    }

    LocalizationCandidate localization;
    localization.valid = true;
    localization.candidate = odom_prior_candidate;
    localization.attempt = attempt;
    const Eigen::Affine3f map_t_odom_raw = map_t_lidar * latest_frame.odom_t_lidar.inverse();
    localization.map_t_odom =
      publish_planar_map_to_odom_ ? planarize_map_to_odom(map_t_odom_raw) : map_t_odom_raw;
    accept_localization(localization, latest_frame.stamp);
    publish_status(
      "mode=LOCAL_TRACKING " +
      make_accept_status(localization.candidate, localization.attempt, localization.map_t_odom));
    return true;
  }

  LocalizationCandidate run_global_localization(
    const std::vector<float> & current_descriptor,
    const Cloud::Ptr & source_local_raw,
    const Cloud::Ptr & source_internal,
    const BufferedFrame & latest_frame)
  {
    const auto candidates = detect_candidates(current_descriptor, candidate_limit_for_current_mode());
    if (candidates.empty()) {
      publish_status(
        std::string("mode=") + localization_mode_name(localization_mode_) +
        " reject no_scan_context_candidate");
      return LocalizationCandidate{};
    }

    LocalizationCandidate best_valid;
    for (const auto & candidate : candidates) {
      if (!candidate.valid) {
        continue;
      }

      const auto target_raw = build_target_submap(candidate);
      if (!target_raw || target_raw->size() < static_cast<std::size_t>(min_target_points_)) {
        publish_status(
          std::string("mode=") + localization_mode_name(localization_mode_) +
          " reject candidate=" + std::to_string(candidate.candidate_id) +
          " target_points=" + std::to_string(target_raw ? target_raw->size() : 0));
        continue;
      }

      const auto target_internal = prepare_target_for_registration(target_raw);
      if (target_internal->size() < static_cast<std::size_t>(min_target_points_)) {
        publish_status(
          std::string("mode=") + localization_mode_name(localization_mode_) +
          " reject candidate=" + std::to_string(candidate.candidate_id) +
          " filtered_target=" + std::to_string(target_internal->size()));
        continue;
      }

      const auto attempt = run_registration(
        candidate, source_internal, target_internal, latest_frame.odom_t_lidar);
      const Eigen::Affine3f map_t_lidar = transform_to_output_frame(attempt.transform_internal);
      const auto reasons = evaluate_attempt(candidate, attempt, map_t_lidar, latest_frame.odom_t_lidar);
      publish_debug_clouds(source_local_raw, target_raw, attempt.aligned_internal, latest_frame.stamp);

      if (!reasons.empty()) {
        publish_status(
          std::string("mode=") + localization_mode_name(localization_mode_) + " " +
          make_reject_status(candidate, attempt, reasons, map_t_lidar, latest_frame.odom_t_lidar));
        continue;
      }

      const Eigen::Affine3f map_t_odom_raw = map_t_lidar * latest_frame.odom_t_lidar.inverse();
      const Eigen::Affine3f map_t_odom =
        publish_planar_map_to_odom_ ? planarize_map_to_odom(map_t_odom_raw) : map_t_odom_raw;
      if (!best_valid.valid ||
        registration_attempt_quality(attempt) > registration_attempt_quality(best_valid.attempt))
      {
        best_valid.valid = true;
        best_valid.candidate = candidate;
        best_valid.attempt = attempt;
        best_valid.map_t_odom = map_t_odom;
      }
    }

    return best_valid;
  }

  void accept_localization(const LocalizationCandidate & localization, const rclcpp::Time & stamp)
  {
    pending_initial_confirmation_count_ = 0;
    initial_vote_history_.clear();
    last_map_t_odom_ = localization.map_t_odom;
    has_localization_ = true;
    publish_last_map_to_odom(stamp);
  }

  void publish_last_map_to_odom(const rclcpp::Time & stamp)
  {
    if (!has_localization_) {
      return;
    }
    const rclcpp::Time tf_stamp = stamp.nanoseconds() > 0 ? stamp : get_clock()->now();
    tf_broadcaster_->sendTransform(
      affine_to_transform_stamped(last_map_t_odom_, map_frame_, odom_frame_, tf_stamp));
  }

  void publish_latest_map_to_odom()
  {
    rclcpp::Time stamp{0, 0, RCL_ROS_TIME};
    {
      std::lock_guard<std::mutex> lock(buffer_mutex_);
      stamp = latest_stamp_;
    }
    try {
      const auto latest_tf = tf_buffer_->lookupTransform(odom_frame_, base_frame_, tf2::TimePointZero);
      const rclcpp::Time tf_stamp(latest_tf.header.stamp);
      if (stamp.nanoseconds() == 0 || tf_stamp > stamp) {
        stamp = tf_stamp;
      }
    } catch (const std::exception &) {
      // 启动早期 odom->base_link 可能还没进 TF buffer，此时使用点云时间戳兜底。
    }

    // 重定位精配准仍按 relocalization_period_sec 运行；这里仅高频重发最近一次有效
    // map->odom，并优先对齐最新 odom TF 时间，避免 RViz/Nav2 订阅的 odom/点云
    // 时间戳比 map->odom 新而触发未来外推。
    publish_last_map_to_odom(stamp);
  }

  std::pair<double, double> map_odom_delta_xy_yaw(
    const Eigen::Affine3f & reference_map_t_odom,
    const Eigen::Affine3f & current_map_t_odom) const
  {
    const Eigen::Affine3f delta = reference_map_t_odom.inverse() * current_map_t_odom;
    const Eigen::Affine3f delta_internal = transform_to_internal_frame(delta);
    const auto translation = delta_internal.translation();
    const double delta_xy = std::hypot(static_cast<double>(translation.x()), static_cast<double>(translation.y()));
    const double delta_yaw =
      std::abs(normalize_degrees(rotation_to_rpy(delta_internal.rotation()).yaw_deg));
    return {delta_xy, delta_yaw};
  }

  bool confirm_initial_localization(LocalizationCandidate & localization)
  {
    if (!require_initial_confirmation_ || initial_confirmation_count_ <= 1) {
      initial_vote_history_.clear();
      return true;
    }

    // 初始定位不能只相信一次 best：保留最近若干帧结果，按 map->odom 的平移/yaw
    // 聚成投票簇，只有同一簇票数足够才真正发布第一帧 map->odom。
    LocalizationCandidate vote = localization;
    vote.attempt.aligned_internal.reset(new Cloud);
    initial_vote_history_.push_back(vote);
    while (initial_vote_history_.size() > static_cast<std::size_t>(initial_vote_window_size_)) {
      initial_vote_history_.pop_front();
    }

    std::vector<std::size_t> best_cluster;
    double best_cluster_quality = -std::numeric_limits<double>::infinity();
    for (std::size_t center = 0; center < initial_vote_history_.size(); ++center) {
      std::vector<std::size_t> cluster;
      double cluster_quality = -std::numeric_limits<double>::infinity();
      for (std::size_t index = 0; index < initial_vote_history_.size(); ++index) {
        const auto [delta_xy, delta_yaw] = map_odom_delta_xy_yaw(
          initial_vote_history_[center].map_t_odom,
          initial_vote_history_[index].map_t_odom);
        if (delta_xy <= initial_confirmation_max_translation_m_ &&
          delta_yaw <= initial_confirmation_max_yaw_deg_)
        {
          cluster.push_back(index);
          cluster_quality = std::max(
            cluster_quality,
            registration_attempt_quality(initial_vote_history_[index].attempt));
        }
      }

      const bool better_count = cluster.size() > best_cluster.size();
      const bool equal_count_better_quality =
        cluster.size() == best_cluster.size() && cluster_quality > best_cluster_quality;
      if (better_count || equal_count_better_quality) {
        best_cluster = std::move(cluster);
        best_cluster_quality = cluster_quality;
      }
    }

    if (best_cluster.empty()) {
      pending_initial_confirmation_count_ = 0;
      publish_status("pending_initial_localization count=0/" + std::to_string(initial_confirmation_count_));
      return false;
    }

    std::size_t best_index = best_cluster.front();
    double best_quality = registration_attempt_quality(initial_vote_history_[best_index].attempt);
    for (const auto index : best_cluster) {
      const double quality = registration_attempt_quality(initial_vote_history_[index].attempt);
      if (quality > best_quality) {
        best_index = index;
        best_quality = quality;
      }
    }

    LocalizationCandidate voted = initial_vote_history_[best_index];
    double max_delta_xy = 0.0;
    double max_delta_yaw = 0.0;
    for (const auto index : best_cluster) {
      const auto [delta_xy, delta_yaw] =
        map_odom_delta_xy_yaw(voted.map_t_odom, initial_vote_history_[index].map_t_odom);
      max_delta_xy = std::max(max_delta_xy, delta_xy);
      max_delta_yaw = std::max(max_delta_yaw, delta_yaw);
    }

    pending_initial_confirmation_count_ = static_cast<int>(best_cluster.size());
    pending_initial_map_t_odom_ = voted.map_t_odom;
    if (pending_initial_confirmation_count_ < initial_confirmation_count_) {
      publish_status(make_pending_initial_status(voted, max_delta_xy, max_delta_yaw, false));
      return false;
    }

    localization = voted;
    publish_status(
      "initial_vote_accept votes=" + std::to_string(pending_initial_confirmation_count_) + "/" +
      std::to_string(initial_confirmation_count_) + " " +
      make_accept_status(localization.candidate, localization.attempt, localization.map_t_odom));
    initial_vote_history_.clear();
    return true;
  }

  Cloud::Ptr build_current_local_submap(
    const std::vector<BufferedFrame> & snapshot,
    const Eigen::Affine3f & latest_odom_t_lidar) const
  {
    std::vector<Cloud::Ptr> clouds;
    clouds.reserve(snapshot.size());
    for (const auto & frame : snapshot) {
      clouds.push_back(frame.cloud_odom);
    }

    auto merged_odom = merge_clouds(clouds);
    merged_odom = crop_local_radius(merged_odom, latest_odom_t_lidar.translation(), local_submap_radius_m_);
    const Eigen::Affine3f lidar_t_odom = latest_odom_t_lidar.inverse();
    auto local = transform_cloud(merged_odom, lidar_t_odom);
    local = voxel_downsample(local, local_submap_voxel_leaf_size_);
    return local;
  }

  std::vector<float> make_descriptor(const Cloud & cloud, const Eigen::Quaternionf & pose_rotation) const
  {
    std::vector<float> descriptor(
      static_cast<std::size_t>(num_rings_ * num_sectors_),
      -std::numeric_limits<float>::infinity());

    const Eigen::Matrix3f body_to_sc =
      level_cloud_ ? scan_context_projection_rotation(pose_rotation, input_to_internal_) : input_to_internal_;
    const double radius_range = max_radius_m_ - min_radius_m_;
    const double sector_angle = 2.0 * kPi / static_cast<double>(num_sectors_);

    for (const auto & point : cloud.points) {
      if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
        continue;
      }
      const Eigen::Vector3f local = body_to_sc * Eigen::Vector3f{point.x, point.y, point.z};
      // Scan Context 只用于候选检索，单独去掉天花板/低矮地面能避免 max-height 被大面积平面主导。
      if (enable_descriptor_z_filter_ &&
        (local.z() < descriptor_min_z_m_ || local.z() > descriptor_max_z_m_))
      {
        continue;
      }
      const double radius = std::hypot(static_cast<double>(local.x()), static_cast<double>(local.y()));
      if (radius < min_radius_m_ || radius >= max_radius_m_) {
        continue;
      }

      double angle = std::atan2(static_cast<double>(local.y()), static_cast<double>(local.x()));
      if (angle < 0.0) {
        angle += 2.0 * kPi;
      }

      const int ring = std::clamp(
        static_cast<int>((radius - min_radius_m_) / radius_range * static_cast<double>(num_rings_)),
        0, num_rings_ - 1);
      const int sector = std::clamp(static_cast<int>(angle / sector_angle), 0, num_sectors_ - 1);
      descriptor[descriptor_index(ring, sector)] =
        std::max(descriptor[descriptor_index(ring, sector)], local.z() + static_cast<float>(height_offset_m_));
    }

    for (auto & value : descriptor) {
      if (!std::isfinite(value)) {
        value = 0.0f;
      }
    }
    return descriptor;
  }

  int candidate_limit_for_current_mode() const
  {
    if (!has_localization_ || localization_mode_ == LocalizationMode::InitialGlobal) {
      return initial_top_k_candidates_;
    }
    if (localization_mode_ == LocalizationMode::GlobalRecovery) {
      return global_recovery_top_k_candidates_;
    }
    return top_k_candidates_;
  }

  double candidate_xy_distance(
    const DescriptorRecord & lhs,
    const DescriptorRecord & rhs) const
  {
    const auto delta = lhs.pose.translation() - rhs.pose.translation();
    return std::hypot(static_cast<double>(delta.x()), static_cast<double>(delta.y()));
  }

  std::vector<MatchResult> detect_candidates(
    const std::vector<float> & descriptor,
    const int candidate_limit) const
  {
    std::vector<MatchResult> matches;
    matches.reserve(descriptors_.size());
    std::vector<MatchResult> by_descriptor_index(descriptors_.size());
    for (std::size_t index = 0; index < descriptors_.size(); ++index) {
      const auto & historical = descriptors_[index];
      const auto [distance, shift] = scan_context_distance(descriptor, historical.descriptor);
      MatchResult match;
      match.valid = true;
      match.candidate_id = historical.id;
      match.descriptor_index = index;
      match.sc_distance = distance;
      match.sector_shift = shift;
      match.yaw_diff_deg = normalize_degrees(
        static_cast<double>(shift) * 360.0 / static_cast<double>(num_sectors_));
      match.record = &historical;
      matches.push_back(match);
      by_descriptor_index[index] = match;
    }

    std::sort(matches.begin(), matches.end(), [](const MatchResult & lhs, const MatchResult & rhs) {
      return lhs.sc_distance < rhs.sc_distance;
    });

    const std::size_t limit = std::min(
      matches.size(),
      static_cast<std::size_t>(std::max(1, candidate_limit)));
    std::vector<MatchResult> selected;
    selected.reserve(limit);
    std::vector<MatchResult> spatial_seeds;
    spatial_seeds.reserve(limit);
    std::unordered_set<std::size_t> used_indices;

    const auto append_if_new = [&](const MatchResult & match) {
        if (selected.size() >= limit || !match.valid || !match.record) {
          return;
        }
        if (used_indices.insert(match.descriptor_index).second) {
          selected.push_back(match);
        }
      };

    const auto append_seed_and_neighbors = [&](const MatchResult & seed) {
        append_if_new(seed);
        for (int radius = 1; radius <= candidate_neighbor_expansion_; ++radius) {
          if (selected.size() >= limit) {
            return;
          }
          const auto base_index = static_cast<int>(seed.descriptor_index);
          const int before = base_index - radius;
          const int after = base_index + radius;
          if (before >= 0) {
            append_if_new(by_descriptor_index[static_cast<std::size_t>(before)]);
          }
          if (after >= 0 && static_cast<std::size_t>(after) < by_descriptor_index.size()) {
            append_if_new(by_descriptor_index[static_cast<std::size_t>(after)]);
          }
        }
      };

    for (const auto & match : matches) {
      if (selected.size() >= limit || !match.record) {
        break;
      }

      bool too_close_to_existing_seed = false;
      if (enable_candidate_spatial_dedup_ && candidate_spatial_dedup_radius_m_ > 0.0) {
        for (const auto & seed : spatial_seeds) {
          if (seed.record &&
            candidate_xy_distance(*match.record, *seed.record) < candidate_spatial_dedup_radius_m_)
          {
            too_close_to_existing_seed = true;
            break;
          }
        }
      }
      if (too_close_to_existing_seed) {
        continue;
      }

      spatial_seeds.push_back(match);
      append_seed_and_neighbors(match);
    }

    return selected;
  }

  std::pair<double, int> scan_context_distance(
    const std::vector<float> & current,
    const std::vector<float> & candidate) const
  {
    double best_distance = std::numeric_limits<double>::infinity();
    int best_shift = 0;
    for (int shift = 0; shift < num_sectors_; ++shift) {
      double cosine_sum = 0.0;
      int valid_columns = 0;
      for (int sector = 0; sector < num_sectors_; ++sector) {
        const int candidate_sector = (sector + shift) % num_sectors_;
        double dot = 0.0;
        double current_norm = 0.0;
        double candidate_norm = 0.0;
        for (int ring = 0; ring < num_rings_; ++ring) {
          const double a = current[descriptor_index(ring, sector)];
          const double b = candidate[descriptor_index(ring, candidate_sector)];
          dot += a * b;
          current_norm += a * a;
          candidate_norm += b * b;
        }
        if (current_norm > 1e-9 && candidate_norm > 1e-9) {
          cosine_sum += dot / (std::sqrt(current_norm) * std::sqrt(candidate_norm));
          ++valid_columns;
        }
      }
      if (valid_columns < min_match_valid_sectors_) {
        continue;
      }
      const double distance = 1.0 - cosine_sum / static_cast<double>(valid_columns);
      if (distance < best_distance) {
        best_distance = distance;
        best_shift = shift;
      }
    }

    if (!std::isfinite(best_distance)) {
      return {1.0, 0};
    }
    return {best_distance, best_shift};
  }

  std::size_t descriptor_nonzero_bins(const std::vector<float> & descriptor) const
  {
    return static_cast<std::size_t>(std::count_if(descriptor.begin(), descriptor.end(), [](const float value) {
      return std::abs(value) > 1e-6f;
    }));
  }

  std::size_t descriptor_index(const int ring, const int sector) const
  {
    return static_cast<std::size_t>(ring * num_sectors_ + sector);
  }

  Cloud::Ptr build_prediction_target_submap(const Eigen::Affine3f & predicted_map_t_lidar)
  {
    if (!global_map_ || global_map_->empty()) {
      return Cloud::Ptr(new Cloud);
    }
    return crop_global_map(predicted_map_t_lidar.translation(), odom_prior_target_radius_m_);
  }

  Cloud::Ptr build_target_submap(const MatchResult & candidate)
  {
    if (candidate.record == nullptr) {
      return Cloud::Ptr(new Cloud);
    }
    if (candidate.record->descriptor_source == "sliding_corrected_submap") {
      const auto target = crop_global_map_by_pose_window(
        candidate.record->window_begin_index,
        candidate.record->window_end_index,
        submap_pose_crop_radius_m_);
      if (target && target->size() >= static_cast<std::size_t>(min_target_points_)) {
        return target;
      }
      RCLCPP_WARN(
        get_logger(),
        "Sliding corrected target too sparse for candidate %u window=[%zu,%zu]: points=%zu",
        candidate.candidate_id,
        candidate.record->window_begin_index,
        candidate.record->window_end_index,
        target ? target->size() : 0);
      if (!fallback_to_raw_keyframe_target_) {
        return Cloud::Ptr(new Cloud);
      }
    }
    if (global_map_ && !global_map_->empty()) {
      auto target = crop_global_map(candidate.record->pose.translation(), target_submap_radius_m_);
      if (target && target->size() >= static_cast<std::size_t>(min_target_points_)) {
        return target;
      }
      RCLCPP_WARN(
        get_logger(),
        "Global map crop too sparse for candidate %u: points=%zu, fallback to keyframes",
        candidate.candidate_id, target ? target->size() : 0);
    }
    if (!fallback_to_raw_keyframe_target_) {
      return Cloud::Ptr(new Cloud);
    }
    return build_keyframe_target_submap(candidate.candidate_id);
  }

  Cloud::Ptr crop_global_map(const Eigen::Vector3f & center, const double radius) const
  {
    auto output = std::make_shared<Cloud>();
    if (!global_map_ || global_map_->empty()) {
      return output;
    }

    Point search;
    search.x = center.x();
    search.y = center.y();
    search.z = center.z();
    search.intensity = 0.0f;
    std::vector<int> indices;
    std::vector<float> distances;
    if (global_map_tree_.radiusSearch(search, radius, indices, distances) <= 0) {
      return output;
    }

    output->points.reserve(indices.size());
    for (const int index : indices) {
      output->push_back(global_map_->points[static_cast<std::size_t>(index)]);
    }
    output->width = static_cast<std::uint32_t>(output->size());
    output->height = 1;
    output->is_dense = false;
    return output;
  }

  Cloud::Ptr crop_global_map_by_pose_window(
    const std::size_t begin_index,
    const std::size_t end_index,
    const double radius) const
  {
    auto output = std::make_shared<Cloud>();
    if (!global_map_ || global_map_->empty() || radius <= 0.0 ||
      begin_index >= poses_.size() || end_index >= poses_.size() || begin_index > end_index)
    {
      return output;
    }

    std::unordered_set<int> selected;
    selected.reserve(static_cast<std::size_t>(min_target_points_) * 2U);
    std::vector<int> indices;
    std::vector<float> distances;

    for (std::size_t i = begin_index; i <= end_index; ++i) {
      const auto pose = historical_pose_to_ros(pose_to_affine(poses_.at(i)));
      Point search;
      search.x = pose.translation().x();
      search.y = pose.translation().y();
      search.z = pose.translation().z();
      search.intensity = 0.0f;
      indices.clear();
      distances.clear();
      if (global_map_tree_.radiusSearch(search, radius, indices, distances) <= 0) {
        continue;
      }
      for (const int index : indices) {
        selected.insert(index);
      }
    }

    output->points.reserve(selected.size());
    for (const int index : selected) {
      if (index >= 0 && static_cast<std::size_t>(index) < global_map_->size()) {
        output->push_back(global_map_->points[static_cast<std::size_t>(index)]);
      }
    }
    output->width = static_cast<std::uint32_t>(output->size());
    output->height = 1;
    output->is_dense = false;
    return output;
  }

  Cloud::Ptr build_keyframe_target_submap(const std::uint32_t center_id) const
  {
    auto submap = std::make_shared<Cloud>();
    const int center = static_cast<int>(center_id);
    const int begin = std::max(0, center - fallback_keyframe_half_window_);
    const int end = center + fallback_keyframe_half_window_;

    for (int id = begin; id <= end; ++id) {
      const auto pose_it = std::find_if(poses_.begin(), poses_.end(), [id](const PoseRecord & pose) {
        return pose.id == static_cast<std::uint32_t>(id);
      });
      if (pose_it == poses_.end()) {
        continue;
      }
      try {
        auto cloud = load_cloud(pose_it->pcd_path);
        cloud = historical_cloud_to_ros(cloud);
        cloud = transform_cloud(cloud, historical_pose_to_ros(pose_to_affine(*pose_it)));
        *submap += *cloud;
      } catch (const std::exception & e) {
        RCLCPP_WARN(get_logger(), "Skip target keyframe %d: %s", id, e.what());
      }
    }
    submap->width = static_cast<std::uint32_t>(submap->size());
    submap->height = 1;
    submap->is_dense = false;
    return submap;
  }

  Cloud::Ptr prepare_source_for_registration(const Cloud::Ptr & source_raw) const
  {
    auto source_internal = transform_cloud_to_internal(source_raw);
    source_internal = filter_source_cloud(
      source_internal,
      enable_source_range_filter_,
      source_min_range_m_,
      source_max_range_m_,
      enable_source_z_filter_,
      source_min_z_m_,
      source_max_z_m_);
    return voxel_downsample(source_internal, registration_voxel_leaf_size_);
  }

  Cloud::Ptr prepare_target_for_registration(const Cloud::Ptr & target_raw) const
  {
    auto target_internal = transform_cloud_to_internal(target_raw);
    return voxel_downsample(target_internal, registration_voxel_leaf_size_);
  }

  Cloud::Ptr transform_cloud_to_internal(const Cloud::Ptr & cloud) const
  {
    Eigen::Affine3f remap = Eigen::Affine3f::Identity();
    remap.matrix() = input_to_internal_h_;
    return transform_cloud(cloud, remap);
  }

  Cloud::Ptr historical_cloud_to_ros(const Cloud::Ptr & cloud) const
  {
    Eigen::Affine3f remap = Eigen::Affine3f::Identity();
    remap.matrix() = raw_fastlio_to_ros_h_;
    return transform_cloud(cloud, remap);
  }

  Cloud::Ptr source_cloud_to_ros(const Cloud::Ptr & cloud) const
  {
    if (source_already_ros_frame_) {
      return cloud;
    }
    return historical_cloud_to_ros(cloud);
  }

  Eigen::Affine3f historical_pose_to_ros(const Eigen::Affine3f & raw_pose) const
  {
    Eigen::Affine3f converted = Eigen::Affine3f::Identity();
    converted.matrix() = raw_fastlio_to_ros_h_ * raw_pose.matrix() * raw_fastlio_to_ros_h_.inverse();
    return converted;
  }

  Eigen::Affine3f source_transform_to_ros(const Eigen::Affine3f & raw_transform) const
  {
    if (source_already_ros_frame_) {
      return raw_transform;
    }
    return historical_pose_to_ros(raw_transform);
  }

  Eigen::Affine3f transform_to_internal_frame(const Eigen::Affine3f & transform) const
  {
    Eigen::Affine3f converted = Eigen::Affine3f::Identity();
    converted.matrix() = input_to_internal_h_ * transform.matrix() * input_to_internal_h_.inverse();
    return converted;
  }

  Eigen::Affine3f transform_to_output_frame(const Eigen::Matrix4f & transform_internal) const
  {
    Eigen::Affine3f converted = Eigen::Affine3f::Identity();
    converted.matrix() = input_to_internal_h_.inverse() * transform_internal * input_to_internal_h_;
    return converted;
  }

  Eigen::Affine3f yaw_transform_raw(const double yaw_deg) const
  {
    Eigen::Affine3f raw = Eigen::Affine3f::Identity();
    raw.matrix() = input_to_internal_h_.inverse() * yaw_transform(yaw_deg).matrix() * input_to_internal_h_;
    return raw;
  }

  Eigen::Affine3f planarize_map_to_odom(const Eigen::Affine3f & map_t_odom) const
  {
    const auto rpy = rotation_to_rpy(map_t_odom.rotation());
    Eigen::Affine3f planar = Eigen::Affine3f::Identity();
    planar.translation() = Eigen::Vector3f{
      map_t_odom.translation().x(),
      map_t_odom.translation().y(),
      static_cast<float>(planar_map_odom_z_)};
    planar.linear() =
      Eigen::AngleAxisf(static_cast<float>(rpy.yaw_deg * kPi / 180.0), Eigen::Vector3f::UnitZ()).toRotationMatrix();
    return planar;
  }

  RegistrationAttempt run_registration(
    const MatchResult & candidate,
    const Cloud::Ptr & source_internal,
    const Cloud::Ptr & target_internal,
    const Eigen::Affine3f & odom_t_lidar) const
  {
    std::vector<InitialGuess> guesses;
    const auto add_guess = [&guesses, this](const std::string & type, const Eigen::Affine3f & raw_guess) {
      const auto internal = transform_to_internal_frame(raw_guess);
      for (const auto & existing : guesses) {
        if ((existing.transform_internal.matrix() - internal.matrix()).norm() < 1e-3f) {
          return;
        }
      }
      guesses.push_back(InitialGuess{type, internal});
    };

    if (candidate.record) {
      const Eigen::Affine3f candidate_pose = candidate.record->pose;
      add_guess("candidate_pose", candidate_pose);
      add_guess("sc_yaw", candidate_pose * yaw_transform_raw(candidate.yaw_diff_deg));
      add_guess("neg_sc_yaw", candidate_pose * yaw_transform_raw(-candidate.yaw_diff_deg));
    }
    if (has_localization_) {
      // 已定位后，上一帧 map->odom 给出的预测通常比 SC 候选更连续。
      Eigen::Affine3f predicted = last_map_t_odom_ * odom_t_lidar;
      add_guess("last_map_odom", predicted);
    }
    if (guesses.empty()) {
      add_guess("identity", Eigen::Affine3f::Identity());
    }

    if (registration_backend_ == "ndt") {
      pcl::NormalDistributionsTransform<Point, Point> ndt;
      ndt.setInputSource(source_internal);
      ndt.setInputTarget(target_internal);
      ndt.setMaximumIterations(gicp_max_iterations_);
      ndt.setMaxCorrespondenceDistance(gicp_max_correspondence_distance_);
      ndt.setTransformationEpsilon(gicp_transformation_epsilon_);
      ndt.setResolution(ndt_resolution_);
      ndt.setStepSize(ndt_step_size_);
      return run_initial_guesses(ndt, guesses, source_internal, target_internal, odom_t_lidar);
    }

    small_gicp::RegistrationPCL<Point, Point> gicp;
    gicp.setInputSource(source_internal);
    gicp.setInputTarget(target_internal);
    gicp.setRegistrationType("GICP");
    gicp.setMaximumIterations(gicp_max_iterations_);
    gicp.setMaxCorrespondenceDistance(gicp_max_correspondence_distance_);
    gicp.setTransformationEpsilon(gicp_transformation_epsilon_);
    gicp.setEuclideanFitnessEpsilon(gicp_euclidean_fitness_epsilon_);
    gicp.setRotationEpsilon(small_gicp_rotation_epsilon_);
    gicp.setNumThreads(resolved_registration_threads());
    gicp.setCorrespondenceRandomness(small_gicp_correspondence_randomness_);
    gicp.setVerbosity(false);
    return run_initial_guesses(gicp, guesses, source_internal, target_internal, odom_t_lidar);
  }

  template<typename RegistrationT>
  RegistrationAttempt run_initial_guesses(
    RegistrationT & registration,
    const std::vector<InitialGuess> & guesses,
    const Cloud::Ptr & source_internal,
    const Cloud::Ptr & target_internal,
    const Eigen::Affine3f & odom_t_lidar) const
  {
    RegistrationAttempt best;
    for (const auto & guess : guesses) {
      RegistrationAttempt attempt;
      attempt.aligned_internal.reset(new Cloud);
      registration.align(*attempt.aligned_internal, guess.transform_internal.matrix());
      attempt.converged = registration.hasConverged();
      attempt.transform_internal = registration.getFinalTransformation();
      attempt.initial_guess_type = guess.type;
      apply_ground_vehicle_constraint_if_needed(attempt, source_internal, odom_t_lidar);
      update_attempt_metrics(attempt, guess, target_internal);

      const bool better =
        registration_attempt_quality(attempt) > registration_attempt_quality(best);
      const bool fallback_better = !best.converged && attempt.fitness < best.fitness;
      if (better || fallback_better) {
        best = std::move(attempt);
      }
    }
    return best;
  }

  void apply_ground_vehicle_constraint_if_needed(
    RegistrationAttempt & attempt,
    const Cloud::Ptr & source_internal,
    const Eigen::Affine3f & odom_t_lidar) const
  {
    if (!constrain_registration_to_ground_vehicle_ || !source_internal || source_internal->empty()) {
      return;
    }

    const Eigen::Affine3f map_t_lidar_raw = transform_to_output_frame(attempt.transform_internal);
    const Eigen::Affine3f map_t_odom_raw = map_t_lidar_raw * odom_t_lidar.inverse();
    const Eigen::Affine3f map_t_odom_ground_vehicle = planarize_map_to_odom(map_t_odom_raw);
    const Eigen::Affine3f map_t_lidar_ground_vehicle = map_t_odom_ground_vehicle * odom_t_lidar;

    // GICP/NDT 可在局部极小值里给出轻微 roll/pitch/z 漂移；导航用的 map->odom
    // 是平面车模型，这里把配准结果也压回同一个约束后再重新计算质量。
    attempt.transform_internal = transform_to_internal_frame(map_t_lidar_ground_vehicle).matrix();
    attempt.aligned_internal.reset(new Cloud);
    pcl::transformPointCloud(*source_internal, *attempt.aligned_internal, attempt.transform_internal);
    if (attempt.initial_guess_type.find("+ground") == std::string::npos) {
      attempt.initial_guess_type += "+ground";
    }
  }

  void update_attempt_metrics(
    RegistrationAttempt & attempt,
    const InitialGuess & guess,
    const Cloud::Ptr & target_internal) const
  {
    attempt.fitness =
      nearest_mean_squared_distance(attempt.aligned_internal, target_internal, fitness_score_max_range_);
    const auto overlap_source = nearest_overlap_ratio(attempt.aligned_internal, target_internal, overlap_distance_m_);
    const auto overlap_target = nearest_overlap_ratio(target_internal, attempt.aligned_internal, overlap_distance_m_);
    attempt.overlap_source_to_target = overlap_source;
    attempt.overlap_target_to_source = overlap_target;
    attempt.overlap = std::min(overlap_source, overlap_target);
    const double initial_yaw = rotation_to_rpy(guess.transform_internal.rotation()).yaw_deg;
    const double final_yaw = rotation_to_rpy(attempt.transform_internal.block<3, 3>(0, 0)).yaw_deg;
    attempt.yaw_correction_deg = normalize_degrees(final_yaw - initial_yaw);
  }

  std::vector<std::string> evaluate_attempt(
    const MatchResult & candidate,
    const RegistrationAttempt & attempt,
    const Eigen::Affine3f & map_t_lidar,
    const Eigen::Affine3f & odom_t_lidar) const
  {
    std::vector<std::string> reasons;
    if (!attempt.converged) {
      reasons.push_back("not_converged");
    }
    if (attempt.fitness > max_fitness_score_) {
      reasons.push_back("fitness");
    }
    if (attempt.overlap < min_overlap_ratio_) {
      reasons.push_back("overlap");
    }
    if (candidate.sc_distance > max_sc_distance_) {
      reasons.push_back("sc_distance");
    }
    if (candidate.record) {
      const Eigen::Vector3f delta = map_t_lidar.translation() - candidate.record->pose.translation();
      if (delta.norm() > max_candidate_translation_m_) {
        reasons.push_back("candidate_translation");
      }
      const Eigen::Affine3f candidate_inv_current = candidate.record->pose.inverse() * map_t_lidar;
      const Eigen::Affine3f candidate_inv_current_internal = transform_to_internal_frame(candidate_inv_current);
      if (std::abs(candidate_inv_current_internal.translation().z()) > max_z_diff_m_) {
        reasons.push_back("z");
      }
    }

    const Eigen::Affine3f map_t_lidar_internal = transform_to_internal_frame(map_t_lidar);
    const auto rpy = rotation_to_rpy(map_t_lidar_internal.rotation());
    if (std::abs(rpy.roll_deg) > max_roll_pitch_deg_ || std::abs(rpy.pitch_deg) > max_roll_pitch_deg_) {
      reasons.push_back("roll_pitch");
    }
    const Eigen::Affine3f map_t_odom_raw = map_t_lidar * odom_t_lidar.inverse();
    const Eigen::Affine3f map_t_odom_for_validation =
      publish_planar_map_to_odom_ ? planarize_map_to_odom(map_t_odom_raw) : map_t_odom_raw;
    const auto map_odom_rpy = rotation_to_rpy(map_t_odom_for_validation.rotation());
    if (std::abs(map_odom_rpy.roll_deg) > max_map_odom_roll_pitch_deg_ ||
      std::abs(map_odom_rpy.pitch_deg) > max_map_odom_roll_pitch_deg_)
    {
      reasons.push_back("map_odom_roll_pitch");
    }
    if (std::abs(attempt.yaw_correction_deg) > max_yaw_correction_deg_) {
      reasons.push_back("yaw_correction");
    }

    if (has_localization_) {
      const Eigen::Affine3f map_t_odom =
        publish_planar_map_to_odom_ ? planarize_map_to_odom(map_t_odom_raw) : map_t_odom_raw;
      const Eigen::Affine3f delta = last_map_t_odom_.inverse() * map_t_odom;
      const Eigen::Affine3f delta_internal = transform_to_internal_frame(delta);
      const double jump_yaw = std::abs(rotation_to_rpy(delta_internal.rotation()).yaw_deg);
      if (delta_internal.translation().norm() > max_map_odom_jump_m_) {
        reasons.push_back("map_odom_jump");
      }
      if (jump_yaw > max_map_odom_jump_yaw_deg_) {
        reasons.push_back("map_odom_yaw_jump");
      }
    }

    return reasons;
  }

  int resolved_registration_threads() const
  {
    if (small_gicp_num_threads_ > 0) {
      return small_gicp_num_threads_;
    }
    const auto hardware_threads = std::thread::hardware_concurrency();
    return hardware_threads > 0 ? static_cast<int>(hardware_threads) : 4;
  }

  void publish_debug_clouds(
    const Cloud::Ptr & source_local_raw,
    const Cloud::Ptr & target_raw,
    const Cloud::Ptr & aligned_internal,
    const rclcpp::Time & stamp) const
  {
    if (!publish_debug_clouds_) {
      return;
    }
    if (local_submap_pub_ && source_local_raw) {
      publish_cloud(local_submap_pub_, source_local_raw, lidar_frame_, stamp);
    }
    if (target_submap_pub_ && target_raw) {
      publish_cloud(target_submap_pub_, target_raw, map_frame_, stamp);
    }
    if (aligned_submap_pub_ && aligned_internal) {
      const auto aligned_raw = transform_to_output_cloud(aligned_internal);
      publish_cloud(aligned_submap_pub_, aligned_raw, map_frame_, stamp);
    }
  }

  Cloud::Ptr transform_to_output_cloud(const Cloud::Ptr & cloud_internal) const
  {
    Eigen::Affine3f remap = Eigen::Affine3f::Identity();
    remap.matrix() = input_to_internal_h_.inverse();
    return transform_cloud(cloud_internal, remap);
  }

  void publish_cloud(
    const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr & publisher,
    const Cloud::Ptr & cloud,
    const std::string & frame,
    const rclcpp::Time & stamp) const
  {
    if (!publisher || !cloud) {
      return;
    }
    sensor_msgs::msg::PointCloud2 msg;
    pcl::toROSMsg(*cloud, msg);
    msg.header.frame_id = frame;
    msg.header.stamp = stamp;
    publisher->publish(msg);
  }

  void publish_status(const std::string & text)
  {
    if (status_pub_) {
      status_pub_->publish(make_status(text));
    }
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000, "%s", text.c_str());
  }

  std::string make_reject_status(
    const MatchResult & candidate,
    const RegistrationAttempt & attempt,
    const std::vector<std::string> & reasons,
    const Eigen::Affine3f & map_t_lidar,
    const Eigen::Affine3f & odom_t_lidar) const
  {
    const auto map_lidar_rpy = rotation_to_rpy(transform_to_internal_frame(map_t_lidar).rotation());
    const Eigen::Affine3f map_t_odom_raw = map_t_lidar * odom_t_lidar.inverse();
    const auto map_odom_rpy = rotation_to_rpy(transform_to_internal_frame(map_t_odom_raw).rotation());
    std::ostringstream out;
    out << "reject candidate=" << candidate.candidate_id
        << " source=" << (candidate.record ? candidate.record->descriptor_source : "none");
    if (candidate.record && candidate.record->descriptor_source == "sliding_corrected_submap") {
      out << " window=[" << candidate.record->window_begin_index << ','
          << candidate.record->window_end_index << ']';
    }
    out
        << " sc=" << std::fixed << std::setprecision(3) << candidate.sc_distance
        << " fitness=" << attempt.fitness
        << " overlap=" << attempt.overlap
        << " overlap_st=" << attempt.overlap_source_to_target
        << " overlap_ts=" << attempt.overlap_target_to_source
        << " guess=" << attempt.initial_guess_type
        << " yaw_corr=" << attempt.yaw_correction_deg
        << " map_lidar_rpy=[" << map_lidar_rpy.roll_deg << ','
        << map_lidar_rpy.pitch_deg << ',' << map_lidar_rpy.yaw_deg << ']'
        << " map_odom_raw_rpy=[" << map_odom_rpy.roll_deg << ','
        << map_odom_rpy.pitch_deg << ',' << map_odom_rpy.yaw_deg << ']'
        << " reason=";
    for (std::size_t i = 0; i < reasons.size(); ++i) {
      if (i > 0) {
        out << ',';
      }
      out << reasons[i];
    }
    return out.str();
  }

  std::string make_accept_status(
    const MatchResult & candidate,
    const RegistrationAttempt & attempt,
    const Eigen::Affine3f & map_t_odom) const
  {
    const auto rpy = rotation_to_rpy(transform_to_internal_frame(map_t_odom).rotation());
    std::ostringstream out;
    out << "accept candidate=" << candidate.candidate_id
        << " source=" << (candidate.record ? candidate.record->descriptor_source : "none");
    if (candidate.record && candidate.record->descriptor_source == "sliding_corrected_submap") {
      out << " window=[" << candidate.record->window_begin_index << ','
          << candidate.record->window_end_index << ']';
    }
    out
        << " sc=" << std::fixed << std::setprecision(3) << candidate.sc_distance
        << " fitness=" << attempt.fitness
        << " overlap=" << attempt.overlap
        << " overlap_st=" << attempt.overlap_source_to_target
        << " overlap_ts=" << attempt.overlap_target_to_source
        << " guess=" << attempt.initial_guess_type
        << " yaw_corr=" << attempt.yaw_correction_deg
        << " map_odom_xyz=[" << map_t_odom.translation().x() << ','
        << map_t_odom.translation().y() << ',' << map_t_odom.translation().z() << ']'
        << " rpy=[" << rpy.roll_deg << ',' << rpy.pitch_deg << ',' << rpy.yaw_deg << ']';
    return out.str();
  }

  std::string make_pending_initial_status(
    const LocalizationCandidate & localization,
    const double delta_xy,
    const double delta_yaw,
    const bool reset) const
  {
    const auto rpy = rotation_to_rpy(transform_to_internal_frame(localization.map_t_odom).rotation());
    std::ostringstream out;
    out << (reset ? "reset_initial_localization" : "pending_initial_localization")
        << " count=" << pending_initial_confirmation_count_ << '/' << initial_confirmation_count_
        << " vote_window=" << initial_vote_history_.size() << '/' << initial_vote_window_size_
        << " candidate=" << localization.candidate.candidate_id
        << " source=" << (localization.candidate.record ?
          localization.candidate.record->descriptor_source : "none");
    if (localization.candidate.record &&
      localization.candidate.record->descriptor_source == "sliding_corrected_submap")
    {
      out << " window=[" << localization.candidate.record->window_begin_index << ','
          << localization.candidate.record->window_end_index << ']';
    }
    out
        << " sc=" << std::fixed << std::setprecision(3) << localization.candidate.sc_distance
        << " fitness=" << localization.attempt.fitness
        << " overlap=" << localization.attempt.overlap
        << " overlap_st=" << localization.attempt.overlap_source_to_target
        << " overlap_ts=" << localization.attempt.overlap_target_to_source
        << " quality=" << registration_attempt_quality(localization.attempt)
        << " delta_xy=" << delta_xy
        << " delta_yaw=" << delta_yaw
        << " map_odom_xyz=[" << localization.map_t_odom.translation().x() << ','
        << localization.map_t_odom.translation().y() << ',' << localization.map_t_odom.translation().z() << ']'
        << " rpy=[" << rpy.roll_deg << ',' << rpy.pitch_deg << ',' << rpy.yaw_deg << ']';
    return out.str();
  }

  std::filesystem::path session_dir_;
  std::string poses_file_;
  std::string keyframes_dir_;
  std::string global_map_pcd_;
  std::string pointcloud_topic_;
  std::string map_frame_;
  std::string odom_frame_;
  std::string base_frame_;
  std::string lidar_frame_;
  double tf_lookup_timeout_sec_{0.10};
  bool use_latest_tf_on_extrapolation_{true};

  int min_accumulated_frames_{3};
  int max_accumulated_frames_{30};
  double local_submap_duration_sec_{8.0};
  double local_submap_radius_m_{35.0};
  double local_submap_voxel_leaf_size_{0.25};
  double relocalization_period_sec_{2.0};
  double map_odom_publish_period_sec_{0.05};
  bool relocalize_once_{false};
  std::string localization_mode_param_{"auto"};
  bool use_odom_prior_tracking_{true};
  double odom_prior_target_radius_m_{12.0};
  int local_tracking_failures_before_global_{3};
  double global_recovery_min_interval_sec_{5.0};

  int num_rings_{20};
  int num_sectors_{60};
  double min_radius_m_{1.0};
  double max_radius_m_{20.0};
  double height_offset_m_{0.0};
  bool enable_descriptor_z_filter_{false};
  double descriptor_min_z_m_{-0.2};
  double descriptor_max_z_m_{1.6};
  std::string source_forward_axis_{"z"};
  std::string source_left_axis_{"x"};
  std::string source_up_axis_{"y"};
  double source_forward_sign_{1.0};
  double source_left_sign_{1.0};
  double source_up_sign_{1.0};
  std::string input_vertical_axis_{"y"};
  double input_lateral_axis_sign_{-1.0};
  bool source_already_ros_frame_{true};
  bool level_cloud_{true};
  int descriptor_keyframe_stride_{1};
  std::string descriptor_database_mode_{"keyframe_corrected_submaps"};
  int submap_window_size_{5};
  int submap_stride_{2};
  int submap_min_window_poses_{3};
  double submap_pose_crop_radius_m_{14.0};
  bool use_corrected_map_descriptors_{true};
  double descriptor_submap_radius_m_{0.0};
  bool fallback_to_raw_keyframe_descriptors_{true};
  bool fallback_to_raw_keyframe_target_{true};
  int top_k_candidates_{3};
  int initial_top_k_candidates_{50};
  int global_recovery_top_k_candidates_{15};
  bool enable_candidate_spatial_dedup_{true};
  double candidate_spatial_dedup_radius_m_{3.0};
  int candidate_neighbor_expansion_{1};
  double max_sc_distance_{0.25};
  int min_descriptor_nonzero_bins_{50};
  int min_match_valid_sectors_{6};

  double global_map_voxel_leaf_size_{0.20};
  double target_submap_radius_m_{28.0};
  int fallback_keyframe_half_window_{5};
  int min_source_points_{500};
  int min_target_points_{1000};

  std::string registration_backend_{"small_gicp"};
  double registration_voxel_leaf_size_{0.30};
  bool enable_source_range_filter_{true};
  double source_min_range_m_{1.0};
  double source_max_range_m_{35.0};
  bool enable_source_z_filter_{true};
  double source_min_z_m_{-1.2};
  double source_max_z_m_{3.0};
  int gicp_max_iterations_{48};
  double gicp_max_correspondence_distance_{2.0};
  double gicp_transformation_epsilon_{1e-4};
  double gicp_euclidean_fitness_epsilon_{1e-4};
  double fitness_score_max_range_{2.0};
  int small_gicp_num_threads_{0};
  int small_gicp_correspondence_randomness_{15};
  double small_gicp_rotation_epsilon_{1e-4};
  double ndt_resolution_{1.0};
  double ndt_step_size_{0.10};

  double max_fitness_score_{0.50};
  double overlap_distance_m_{0.50};
  double min_overlap_ratio_{0.35};
  double max_candidate_translation_m_{8.0};
  double max_z_diff_m_{0.8};
  double max_roll_pitch_deg_{8.0};
  double max_map_odom_roll_pitch_deg_{5.0};
  bool publish_planar_map_to_odom_{true};
  bool constrain_registration_to_ground_vehicle_{true};
  double planar_map_odom_z_{0.0};
  double max_yaw_correction_deg_{45.0};
  double max_map_odom_jump_m_{2.0};
  double max_map_odom_jump_yaw_deg_{20.0};
  bool require_initial_confirmation_{true};
  int initial_confirmation_count_{3};
  int initial_vote_window_size_{8};
  double initial_confirmation_max_translation_m_{0.8};
  double initial_confirmation_max_yaw_deg_{8.0};

  bool publish_debug_clouds_{true};
  std::string local_submap_topic_;
  std::string target_submap_topic_;
  std::string aligned_submap_topic_;
  std::string status_topic_;

  Eigen::Matrix3f raw_fastlio_to_ros_{Eigen::Matrix3f::Identity()};
  Eigen::Matrix4f raw_fastlio_to_ros_h_{Eigen::Matrix4f::Identity()};
  Eigen::Matrix3f input_to_internal_{Eigen::Matrix3f::Identity()};
  Eigen::Matrix4f input_to_internal_h_{Eigen::Matrix4f::Identity()};
  std::vector<PoseRecord> poses_;
  std::vector<DescriptorRecord> descriptors_;
  Cloud::Ptr global_map_{new Cloud};
  pcl::KdTreeFLANN<Point> global_map_tree_;

  std::mutex buffer_mutex_;
  std::deque<BufferedFrame> frames_;
  rclcpp::Time latest_stamp_{0, 0, RCL_ROS_TIME};
  Eigen::Affine3f latest_odom_t_lidar_{Eigen::Affine3f::Identity()};
  Eigen::Affine3f last_map_t_odom_{Eigen::Affine3f::Identity()};
  Eigen::Affine3f pending_initial_map_t_odom_{Eigen::Affine3f::Identity()};
  std::deque<LocalizationCandidate> initial_vote_history_;
  rclcpp::Time last_global_recovery_attempt_time_{0, 0, RCL_ROS_TIME};
  LocalizationMode localization_mode_{LocalizationMode::InitialGlobal};
  int local_tracking_failures_{0};
  int pending_initial_confirmation_count_{0};
  bool has_localization_{false};

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::TimerBase::SharedPtr relocalization_timer_;
  rclcpp::TimerBase::SharedPtr map_odom_timer_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr local_submap_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr target_submap_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr aligned_submap_pub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<PcdRelocalizationNode>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger(FASTLIO_NAV2_LOCALIZATION_NODE_NAME), "%s", e.what());
  }
  rclcpp::shutdown();
  return 0;
}
