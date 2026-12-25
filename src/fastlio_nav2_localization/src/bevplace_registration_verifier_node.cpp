#include <atomic>
#include <deque>
#include <chrono>
#include <thread>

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

#include <geometry_msgs/msg/pose_array.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/int64_multi_array.hpp>
#include <std_msgs/msg/int64.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2/exceptions.h>
#include <tf2/time.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <mutex>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>
#include <stdexcept>

#include "prior_attempt.hpp"

namespace
{
using Point = pcl::PointXYZ;
using Cloud = pcl::PointCloud<Point>;

constexpr double kPi = 3.14159265358979323846;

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
  int rank{-1};
  std::uint32_t candidate_id{0};
  Eigen::Affine3f initial_map_t_lidar{Eigen::Affine3f::Identity()};
  Eigen::Affine3f map_t_lidar{Eigen::Affine3f::Identity()};
  Eigen::Affine3f map_t_odom{Eigen::Affine3f::Identity()};
  // 本次配准所用的 odom→lidar（当前轮速 odom 位姿），用于在 lidar 处量真实位置修正。
  Eigen::Affine3f odom_t_lidar{Eigen::Affine3f::Identity()};
  // 评分时把点云的 z 拉到候选关键帧高度所用的偏移（= 发布位姿 z − 候选 z）。
  // 只在 use_candidate_keyframe_target 且配准目标来自关键帧时非零；仅用于日志观察，
  // 不参与任何门控（门控本来就只看 x/y/yaw）。
  double scoring_z_offset_m{0.0};
  Cloud::Ptr target{new Cloud};
  Cloud::Ptr aligned{new Cloud};
};

struct KeyframeTargetRecord
{
  std::uint32_t id{0};
  std::filesystem::path pcd_path;
  Eigen::Affine3f map_t_lidar{Eigen::Affine3f::Identity()};
};

std::vector<std::string> split_csv_row(const std::string & line)
{
  std::vector<std::string> fields;
  std::stringstream stream(line);
  std::string field;
  while (std::getline(stream, field, ',')) {
    fields.push_back(field);
  }
  return fields;
}

std::filesystem::path resolve_path(
  const std::filesystem::path & base_dir, const std::filesystem::path & raw_path)
{
  if (raw_path.is_absolute()) {
    return raw_path;
  }
  return base_dir / raw_path;
}

double rad_to_deg(const double rad)
{
  return rad * 180.0 / kPi;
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

Eigen::Matrix3f axis_remap(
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

Eigen::Affine3f transform_from_pose(const geometry_msgs::msg::Pose & pose)
{
  Eigen::Affine3f transform = Eigen::Affine3f::Identity();
  Eigen::Quaternionf q{
    static_cast<float>(pose.orientation.w),
    static_cast<float>(pose.orientation.x),
    static_cast<float>(pose.orientation.y),
    static_cast<float>(pose.orientation.z)};
  if (q.norm() < std::numeric_limits<float>::epsilon()) {
    q = Eigen::Quaternionf::Identity();
  } else {
    q.normalize();
  }
  transform.linear() = q.toRotationMatrix();
  transform.translation() = Eigen::Vector3f{
    static_cast<float>(pose.position.x),
    static_cast<float>(pose.position.y),
    static_cast<float>(pose.position.z)};
  return transform;
}

Eigen::Affine3f transform_from_tf(const geometry_msgs::msg::TransformStamped & msg)
{
  Eigen::Affine3f transform = Eigen::Affine3f::Identity();
  const auto & t = msg.transform.translation;
  const auto & r = msg.transform.rotation;
  Eigen::Quaternionf q{static_cast<float>(r.w), static_cast<float>(r.x), static_cast<float>(r.y), static_cast<float>(r.z)};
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

geometry_msgs::msg::TransformStamped transform_to_msg(
  const Eigen::Affine3f & transform,
  const std::string & parent,
  const std::string & child,
  const rclcpp::Time & stamp)
{
  geometry_msgs::msg::TransformStamped msg;
  msg.header.frame_id = parent;
  msg.child_frame_id = child;
  msg.header.stamp = stamp;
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

geometry_msgs::msg::Pose pose_from_transform(const Eigen::Affine3f & transform)
{
  geometry_msgs::msg::Pose pose;
  pose.position.x = transform.translation().x();
  pose.position.y = transform.translation().y();
  pose.position.z = transform.translation().z();
  Eigen::Quaternionf q(transform.rotation());
  q.normalize();
  pose.orientation.x = q.x();
  pose.orientation.y = q.y();
  pose.orientation.z = q.z();
  pose.orientation.w = q.w();
  return pose;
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
  voxel.setLeafSize(static_cast<float>(leaf_size), static_cast<float>(leaf_size), static_cast<float>(leaf_size));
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

double nearest_overlap_ratio(const Cloud::Ptr & source, const Cloud::Ptr & target, const double max_distance)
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
  return valid > 0 ? static_cast<double>(inliers) / static_cast<double>(valid) : 0.0;
}

double nearest_mean_squared_distance(const Cloud::Ptr & source, const Cloud::Ptr & target, const double max_distance)
{
  if (!source || !target || source->empty() || target->empty()) {
    return std::numeric_limits<double>::infinity();
  }
  pcl::KdTreeFLANN<Point> tree;
  tree.setInputCloud(target);
  std::vector<int> indices(1);
  std::vector<float> distances(1);
  const double max_distance_sq = max_distance > 0.0 ? max_distance * max_distance : std::numeric_limits<double>::infinity();
  double sum = 0.0;
  std::size_t valid = 0;
  for (const auto & point : source->points) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
      continue;
    }
    ++valid;
    if (tree.nearestKSearch(point, 1, indices, distances) > 0) {
      sum += std::min(static_cast<double>(distances.front()), max_distance_sq);
    } else if (std::isfinite(max_distance_sq)) {
      sum += max_distance_sq;
    }
  }
  return valid > 0 ? sum / static_cast<double>(valid) : std::numeric_limits<double>::infinity();
}

std::string join_reasons(const std::vector<std::string> & reasons)
{
  std::ostringstream out;
  for (std::size_t i = 0; i < reasons.size(); ++i) {
    if (i > 0) {
      out << ',';
    }
    out << reasons[i];
  }
  return out.str();
}

double attempt_quality(const RegistrationAttempt & attempt)
{
  const double fitness = std::isfinite(attempt.fitness) ? std::clamp(attempt.fitness, 0.0, 10.0) : 10.0;
  return (attempt.converged ? 1000.0 : 0.0) +
         200.0 * attempt.overlap +
         120.0 * attempt.overlap_source_to_target +
         80.0 * attempt.overlap_target_to_source -
         fitness -
         0.02 * std::abs(attempt.yaw_correction_deg);
}
}  // namespace

namespace {
// tf2 的 Buffer 默认只缓存 10s。本节点一次判定要把整条链跑完（源点云 → torch 候选 →
// RANSAC → 多候选 × 多 yaw × 平移网格 small_gicp），实测判完时源点云的 stamp 已经过去
// ~12s，超出 10s 缓存 → lookupTransform(odom, lidar, 该 stamp) 抛 ExtrapolationException
// → 退化用「最新 TF」 → 点云内容与 odom 时刻错位 Δt → 跳变门看到的是 v×Δt 这个假跳变
// （实测 jump_xy=1.79m、jump_yaw=3.2°，恰好等于这段时间的行驶位移/转角）而拒掉本来
// fitness/overlap 都很好的正确候选。缓存必须覆盖「一次判定的耗时」，否则即使点云时间戳
// 域已经修好（restamp_with_ros_time），这里照样会把正确的候选判成跳变。
constexpr double kTfCacheTimeSec = 60.0;
}  // namespace

class BevplaceRegistrationVerifierNode : public rclcpp::Node
{
public:
  BevplaceRegistrationVerifierNode()
  : Node("bevplace_registration_verifier_node"),
    tf_buffer_(get_clock(), tf2::durationFromSec(kTfCacheTimeSec)),
    tf_listener_(tf_buffer_)
  {
    declare_parameters();
    load_parameters();
    prior_mode_ = declare_parameter<std::string>("prior_mode", "legacy");
    if (prior_mode_ != "legacy") {
      if ((prior_mode_ != "synced" && prior_mode_ != "fixed") ||
        !publish_map_to_odom_ || publish_localization_seed_ ||
        !use_candidate_keyframe_target_ || !publish_planar_map_to_odom_)
      {
        throw std::invalid_argument("prior_mode needs a planar BEVPlace keyframe verifier publishing map->odom");
      }
      anchor_pub_ = create_publisher<geometry_msgs::msg::TransformStamped>(
        "/fastlio_nav2/prior_anchor", rclcpp::QoS(1).reliable().transient_local());
      // The default group may be inside small_gicp when the client cancels.
      cancel_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
      rclcpp::SubscriptionOptions options;
      options.callback_group = cancel_group_;
      cancel_sub_ = create_subscription<std_msgs::msg::Int64>(
        "/fastlio_nav2/prior_cancel", 10,
        [this](const std_msgs::msg::Int64::SharedPtr msg) {
          std::lock_guard<std::mutex> lock(anchor_mutex_);
          cancelled_through_.store(std::max(cancelled_through_.load(), msg->data));
        }, options);
      RCLCPP_INFO(get_logger(), "prior_mode=%s, publishing accepted anchors", prior_mode_.c_str());
    }
    if (publish_map_to_odom_) {
      tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(*this);
    }
    load_global_map();
    if (use_candidate_keyframe_target_) {
      load_keyframe_database();
    }

    // 该 topic 每次重定位只发送一帧预处理子图，必须可靠交付；KeepLast(1) 避免旧查询堆积。
    rclcpp::QoS source_cloud_qos{rclcpp::KeepLast(1)};
    source_cloud_qos.reliable().durability_volatile();
    source_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      source_cloud_topic_, source_cloud_qos,
      std::bind(&BevplaceRegistrationVerifierNode::source_callback, this, std::placeholders::_1));
    candidate_ids_sub_ = create_subscription<std_msgs::msg::Int64MultiArray>(
      candidate_ids_topic_, 10,
      std::bind(&BevplaceRegistrationVerifierNode::candidate_ids_callback, this, std::placeholders::_1));
    candidates_sub_ = create_subscription<geometry_msgs::msg::PoseArray>(
      candidates_topic_, 10,
      std::bind(&BevplaceRegistrationVerifierNode::candidates_callback, this, std::placeholders::_1));
    if (enable_manual_initial_pose_) {
      initial_pose_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
        manual_initial_pose_topic_, 10,
        std::bind(&BevplaceRegistrationVerifierNode::manual_initial_pose_callback, this, std::placeholders::_1));
    }
    status_pub_ = create_publisher<std_msgs::msg::String>(status_topic_, 10);
    if (!local_tracking_status_topic_.empty()) {
      local_tracking_status_sub_ = create_subscription<std_msgs::msg::String>(
        local_tracking_status_topic_, 10,
        std::bind(&BevplaceRegistrationVerifierNode::local_tracking_status_callback, this,
          std::placeholders::_1));
    }
    if (yellow_offset_enable_ || yellow_lat_freeze_enable_) {
      if (!yellow_offset_segment_topic_.empty()) {
        yellow_segment_sub_ = create_subscription<std_msgs::msg::Int32>(
          yellow_offset_segment_topic_, 10,
          [this](const std_msgs::msg::Int32::SharedPtr msg) {
            const int seg = static_cast<int>(msg->data);
            yellow_segment_.store(seg, std::memory_order_relaxed);
            if (seg == 0) {
              return;  // 转弯/换道：保持当前 armed 状态，避免 offset 抖动
            }
            if (yellow_offset_segments_.count(seg)) {
              if (!yellow_offset_arm_on_active_) {
                yellow_armed_.store(true, std::memory_order_relaxed);
              }
            } else {
              yellow_armed_.store(false, std::memory_order_relaxed);
            }
          });
      }
      if (!yellow_offset_active_topic_.empty()) {
        yellow_active_sub_ = create_subscription<std_msgs::msg::Bool>(
          yellow_offset_active_topic_, 10,
          [this](const std_msgs::msg::Bool::SharedPtr msg) {
            const bool active = msg->data;
            yellow_active_.store(active, std::memory_order_relaxed);
            if (active && yellow_offset_segments_.count(
                yellow_segment_.load(std::memory_order_relaxed))) {
              yellow_armed_.store(true, std::memory_order_relaxed);
            }
          });
      }
      if (yellow_lat_freeze_enable_ && !yellow_lat_normal_topic_.empty()) {
        yellow_normal_sub_ = create_subscription<std_msgs::msg::Float32MultiArray>(
          yellow_lat_normal_topic_, 10,
          std::bind(&BevplaceRegistrationVerifierNode::yellow_normal_callback, this,
                    std::placeholders::_1));
      }
      RCLCPP_INFO(
        get_logger(), "yellow offset: fixed=%d seg=%zu xy=(%.3f, %.3f) "
        "lat_freeze=%d normal_topic=%s",
        yellow_offset_enable_ ? 1 : 0, yellow_offset_segments_.size(),
        yellow_offset_x_, yellow_offset_y_, yellow_lat_freeze_enable_ ? 1 : 0,
        yellow_lat_normal_topic_.c_str());
    }
    if (publish_localization_seed_) {
      rclcpp::QoS localization_seed_qos{rclcpp::KeepLast(1)};
      localization_seed_qos.reliable().transient_local();
      localization_seed_pub_ = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
        localization_seed_topic_, localization_seed_qos);
    }
    rclcpp::QoS global_map_qos{rclcpp::KeepLast(1)};
    global_map_qos.reliable().transient_local();
    global_map_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(global_map_topic_, global_map_qos);
    local_submap_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(local_submap_topic_, 2);
    target_submap_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(target_submap_topic_, 2);
    aligned_submap_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(aligned_submap_topic_, 2);
    publish_cloud(global_map_pub_, global_map_, map_frame_, now());

    // 独立线程发布 map->odom TF，避免 small_gicp 验证阻塞 ROS executor 导致 TF 超时。
    map_odom_thread_running_ = true;
    map_odom_thread_ = std::thread([this]() {
      const auto period = std::chrono::duration<double>(map_odom_publish_period_sec_);
      while (map_odom_thread_running_) {
        publish_latest_map_to_odom();
        std::this_thread::sleep_for(period);
      }
    });
    candidate_sync_timer_ = create_wall_timer(
      std::chrono::milliseconds(100),
      std::bind(&BevplaceRegistrationVerifierNode::check_candidate_sync_timeout, this));

    publish_status(
      "bevplace_verifier ready backend=" + registration_backend_ +
      " global_map_points=" + std::to_string(global_map_->size()) +
      " publish_map_to_odom=" + std::string(publish_map_to_odom_ ? "true" : "false") +
      " publish_localization_seed=" + std::string(publish_localization_seed_ ? "true" : "false"));
  }

  ~BevplaceRegistrationVerifierNode()
  {
    map_odom_thread_running_ = false;
    if (map_odom_thread_.joinable()) {
      map_odom_thread_.join();
    }
  }

private:
  void declare_parameters()
  {
    declare_parameter<std::string>("session_dir", "mapping_sessions/2026-06-12_15-29-00");
    declare_parameter<std::string>("global_map_pcd", "red_yellow_removed_map.pcd");
    declare_parameter<std::string>("source_cloud_topic", "/fastlio_nav2/bevplace/source_cloud");
    declare_parameter<std::string>("candidates_topic", "/fastlio_nav2/bevplace/candidates");
    declare_parameter<std::string>("candidate_ids_topic", "/fastlio_nav2/bevplace/candidate_ids");
    declare_parameter<std::string>("status_topic", "/fastlio_nav2/bevplace/verifier/status");
    declare_parameter<std::string>("global_map_topic", "/fastlio_nav2/bevplace/global_map");
    declare_parameter<std::string>("local_submap_topic", "/fastlio_nav2/bevplace/verifier/local_submap");
    declare_parameter<std::string>("target_submap_topic", "/fastlio_nav2/bevplace/verifier/target_submap");
    declare_parameter<std::string>("aligned_submap_topic", "/fastlio_nav2/bevplace/verifier/aligned_submap");
    declare_parameter<std::string>("map_frame", "map");
    declare_parameter<std::string>("odom_frame", "odom");
    declare_parameter<std::string>("lidar_frame", "imu_link");
    declare_parameter<std::string>("base_frame", "base_link");
    declare_parameter<bool>("enable_manual_initial_pose", true);
    declare_parameter<std::string>("manual_initial_pose_topic", "/initialpose");
    declare_parameter<double>("tf_lookup_timeout_sec", 0.10);
    declare_parameter<bool>("use_latest_tf_on_extrapolation", true);
    declare_parameter<std::string>("source_forward_axis", "z");
    declare_parameter<std::string>("source_left_axis", "x");
    declare_parameter<std::string>("source_up_axis", "y");
    declare_parameter<double>("source_forward_sign", -1.0);
    declare_parameter<double>("source_left_sign", -1.0);
    declare_parameter<double>("source_up_sign", 1.0);
    declare_parameter<double>("global_map_voxel_leaf_size", 0.20);
    declare_parameter<double>("target_submap_radius_m", 12.0);
    declare_parameter<std::string>("bev_database_dir", "bevplace_prepared_accum2/A_all");
    declare_parameter<bool>("use_candidate_keyframe_target", true);
    declare_parameter<bool>("enable_keyframe_yaw_search", true);
    declare_parameter<double>("keyframe_yaw_search_step_deg", 30.0);
    declare_parameter<int>("keyframe_yaw_search_steps", 6);
    declare_parameter<bool>("enable_keyframe_translation_search", true);
    declare_parameter<double>("keyframe_translation_search_range_m", 0.5);
    declare_parameter<double>("keyframe_translation_search_step_m", 0.5);
    declare_parameter<int>("max_candidates_to_verify", 5);
    declare_parameter<int>("min_source_points", 80);
    declare_parameter<int>("min_target_points", 120);
    declare_parameter<double>("source_cloud_max_age_sec", 1.0);
    declare_parameter<double>("candidate_sync_timeout_sec", 3.0);
    declare_parameter<bool>("source_cloud_preprocessed", true);
    declare_parameter<double>("registration_voxel_leaf_size", 0.30);
    declare_parameter<bool>("enable_registration_range_filter", true);
    declare_parameter<double>("registration_min_range_m", 1.0);
    declare_parameter<double>("registration_max_range_m", 28.0);
    declare_parameter<bool>("enable_registration_z_filter", true);
    declare_parameter<double>("registration_min_z_m", -0.8);
    declare_parameter<double>("registration_max_z_m", 2.4);
    declare_parameter<std::string>("registration_backend", "small_gicp");
    declare_parameter<int>("gicp_max_iterations", 48);
    declare_parameter<double>("gicp_max_correspondence_distance", 2.0);
    declare_parameter<double>("gicp_transformation_epsilon", 1e-4);
    declare_parameter<double>("gicp_euclidean_fitness_epsilon", 1e-4);
    declare_parameter<int>("small_gicp_num_threads", 6);
    declare_parameter<int>("small_gicp_correspondence_randomness", 15);
    declare_parameter<double>("small_gicp_rotation_epsilon", 1e-4);
    declare_parameter<double>("ndt_resolution", 1.0);
    declare_parameter<double>("ndt_step_size", 0.10);
    declare_parameter<double>("fitness_score_max_range", 2.0);
    declare_parameter<double>("max_fitness_score", 1.0);
    // 冷启动（还没有任何定位）时没有跳变门做参照，fitness 必须独自承担「这个候选到底是
    // 不是这个地方」的判定，所以用更紧的一道门。实测同一地点的两组候选分得非常开：
    // 正确地点 fitness 0.35~0.97，错地点 1.42~1.81 —— 用 2.0 会把错的也放行。
    // 设为 0 或负数 = 关闭（直接用 max_fitness_score）。
    declare_parameter<double>("max_fitness_score_cold_start", 1.0);
    // 冷启动歧义门：两个不相邻的地点都通过门控、且 fitness 相差不到这么多倍时，
    // 说明检索本身分不清，宁可这次不发布。
    declare_parameter<bool>("enable_cold_start_ambiguity_gate", true);
    declare_parameter<double>("cold_start_ambiguity_distance_m", 1.0);
    declare_parameter<double>("cold_start_ambiguity_fitness_ratio", 0.70);
    declare_parameter<double>("overlap_distance_m", 0.65);
    declare_parameter<double>("min_overlap_ratio", 0.18);
    declare_parameter<double>("max_yaw_correction_deg", 90.0);
    declare_parameter<double>("max_map_odom_roll_pitch_deg", 5.0);
    declare_parameter<double>("max_map_odom_jump_m", 2.5);
    declare_parameter<double>("max_map_odom_jump_yaw_deg", 25.0);
    // 大平移品质门：跳变门只限制「一次最多搬多远」，区分不了「真漂了 0.7m」和「错配 0.7m」。
    // 实测 2026-11-27 10:22:20：第 3 个临时停靠点一次 FULL 纠偏把 map->odom 平移改了
    // (−0.64,−0.19)m，而 40 s 前同一地点的行进匹配与位姿只差 0.04 m、期间车只走了不到
    // 6 m —— 0.67 m 不可能是真实漂移；该匹配 fit 1.17 / ov 0.505、单票、无次优，
    // 之后整段过道进度被多算 ~0.8 m，直到下一个停靠点的高质量匹配才拨回。
    // 真正的停靠点大漂移订正质量都很好（同轮 10:29:56 的 0.9 m 订正是 fit 0.28/ov 0.90）。
    // 因此：平移跳变 > large_correction_gate_jump_m 的「全量落地」修正额外要求
    // fit <= large_correction_max_fitness 且 overlap >= large_correction_min_overlap，
    // 不够就拒绝、等下一条更好的匹配。<=0 关闭该门；yaw_only 不受影响（位置本来就不落地）。
    // 2026-12-02 用户要求 0.3 -> 0.6：0.3~0.6m 的停靠纠偏不再走品质门，交给通用
    // fitness/overlap/跳变/一致性门；0.6m 以上仍要求 fit<=0.8、overlap>=0.6。
    declare_parameter<double>("large_correction_gate_jump_m", 0.6);
    declare_parameter<double>("large_correction_max_fitness", 0.8);
    declare_parameter<double>("large_correction_min_overlap", 0.6);
    // 大平移的“多票一致”放行（2026-11-30）：位姿可能带 1~2m 固定偏移（FAST-LIO），
    // 停靠点的大跳变匹配质量只有 fit≈0.9/ov≈0.55，过不了上面的品质门；但最近几次
    // **独立尝试**（不同点云）算出的机器人位置彼此一致（≤tol）时，这个偏移就是真实
    // 的一致结果，允许放行，再交给既有的一致性/中位定稿做多票确认。
    // 0 或 min_votes<=1 = 关闭。
    declare_parameter<double>("large_jump_consensus_tol_m", 0.30);
    declare_parameter<double>("large_jump_consensus_max_fitness", 1.00);
    declare_parameter<int>("large_jump_consensus_min_votes", 3);
    declare_parameter<double>("large_jump_consensus_window_sec", 120.0);
    // 跳变门的「诚实标签」：本次尝试的点云数据已经积压了这么久（秒）时，跳变十有八九
    // 是「按 stamp 查到的 odom 与点云内容不是同一时刻」造成的时序错位，而不是匹配错了。
    // 此时把拒绝原因写成 stale_odom_tag（并顺带在日志里给出 age_sec），让现场一眼看出
    // 该去修时间链（雷达 stamp 域 / TF 缓冲饥饿 / 节点积压），而不是去放宽跳变门限。
    declare_parameter<bool>("enable_stale_attempt_label", true);
    declare_parameter<double>("stale_attempt_age_sec", 2.0);
    // 已被取代的裁决：不发布、不采纳，直接回 reject superseded_verdict。
    // 判别标准不是「绝对 age」（验证器自己就要 4~7 秒才出结论，按 age 判会把全部尝试
    // 都扔掉），而是「这份候选的点云/初值形成之后，是否有另一次采纳已经落地」：
    // 客户端的初值是在收到上一条 accept 之前算的，用的就是旧的 map->odom，GICP 只会
    // 围着错的初值收敛。实测 2026-11-12 run2 16:08:05 那条：种子偏 31°，GICP 只纠回
    // 4.4°，fitness 1.31 / overlap 0.46 照样过门；跳变门也因为 24.7m 力臂把那 13m
    // 平移抵掉、只算出 1.10m 而放行，最终把已经采纳的正确结果覆盖掉、车头甩 31°。
    // margin_sec：容忍点云 stamp 与本地时钟的几十毫秒级偏差，避免把「紧跟着 accept
    // 之后提交的新尝试」误判成被取代。
    declare_parameter<bool>("drop_superseded_verdicts", true);
    declare_parameter<double>("superseded_verdict_margin_sec", 0.20);
    // 行进中纠偏（客户端 running_correction_mode == yaw_only）单次允许落地的旋转上限。
    // 这类尝试只改「朝向」，且绕机器人当前位置转，平移一律不落地——实测 2026-11-12
    // run1 15:29:00/15:29:59 两次低重叠采纳各平移 1.48m/1.88m，累计把定位推偏 3.4m，
    // 之后 6 次正确匹配（3.5m）又全被 2.0m 跳变门挡掉。只放行旋转能保住直线段的
    // 航向兜底，又不会让一次单票匹配把车的位置搬走。上限取 3°：run1/run3 里最大的
    // 正常行进纠偏旋转是 1.88°/1.54°，而 run2 那种 31° 错跳会被这里挡死。
    declare_parameter<double>("running_correction_max_yaw_deg", 3.0);
    // 行进中专用质量门：原有 max_fitness_score(2.0)/min_overlap_ratio(0.15) 是给停靠/全局
    // 用的宽阈值；行进中是「单票 + 车在动」，低重叠匹配能把车头拧偏一两度。
    // 实测 2026-11-14：被采纳的两条坏结果 fitness 1.56/1.51（同轮其余 0.47~1.06）、
    // overlap 0.410/0.453（其余 0.535~0.740）。只对 yaw_only 生效，full/disabled 不受影响。
    declare_parameter<double>("running_correction_max_fitness", 2.0);
    declare_parameter<double>("running_correction_min_overlap", 0.15);
    // 修正量合理性门（按里程，yaw_only 与停靠/全局纠偏都生效）：
    // 允许的单次航向修正量 = max(min_deg, rate * 距上次采纳的里程)，rate 默认 0.15 °/m
    // （实测真实漂移 0.03~0.08 °/m，留一倍余量）。这样 12m 最多 1.8°、20m 最多 3°，
    // 而 6.5m 要拧 2.8°/12.7m 要拧 3.2° 这类（5~15 倍于真实速率）一律判错匹配。
    // 高置信匹配（fitness <= override_fitness）和丢失恢复模式可越过该门。
    declare_parameter<double>("running_correction_dyaw_rate_max_per_m", 0.15);
    declare_parameter<double>("running_correction_dyaw_rate_min_deg", 1.0);
    declare_parameter<double>("running_correction_dyaw_rate_override_fitness", 0.5);
    // ---- 静止豁免 ----
    // 速率门是「漂移 ∝ 里程」模型，对「静止时本来就存在的固定偏差」不成立。
    // 实测 2026-11-18 15:57 轮：该段起点带 ~3.4° 偏差，verifier 连续 8 次测出 −2.4~−4.1°，
    // 全部被速率门拒；其中 15:58:16/38/47 三次发生在停车 84s 内（odom 只动 5mm），
    // 允许值锁死在 1.88°。车按错误航向走，23m 偏出约 1.3m，最后右侧柱子进入
    // 0.8m 前向检测窗而停车。
    // 现在：确认「真的停着」（最近 window 内平移和转角都很小，原地转向不算静止）时，
    // 改走「匹配质量够好 或 连续两次同向且幅度接近」两条路之一，并保留绝对上限。
    declare_parameter<bool>("stationary_bypass_enable", true);
    declare_parameter<double>("stationary_window_sec", 2.0);
    declare_parameter<double>("stationary_max_disp_m", 0.06);
    declare_parameter<double>("stationary_max_yaw_deg", 3.0);
    declare_parameter<double>("stationary_max_dyaw_deg", 10.0);
    declare_parameter<double>("stationary_agree_tol_deg", 0.8);
    declare_parameter<double>("stationary_agree_window_sec", 120.0);
    declare_parameter<double>("stationary_good_fitness", 0.7);
    declare_parameter<double>("stationary_good_overlap", 0.60);
    // 可选绝对上限（0 = 关闭）。默认关闭：速率门已随里程缩放，加固定上限会误伤
    // 「80m 没纠过、真的漂了 5°」这种合法的大修正。
    declare_parameter<double>("running_correction_max_dyaw_deg", 0.0);
    // yaw_only 尝试跳过「位置跳变门」(max_map_odom_jump_m)。
    // 原因：yaw_only 落地时是「绕机器人当前位置转」，位置按定义不动；而跳变门量的是
    // 「匹配位置 vs 预测位置」的直线距离，在 odom 原点离车几十米的力臂下，1° 航向差就顶
    // 1~2 m。实测 2026-11-14 15:26 轮：航向已经漂到 3~5°，所有行进尝试的 jump 都是
    // 3.4~8.5 m，全被这张门挡掉 → 漂大之后再也纠不回来（整轮 0 采纳）。
    // 关掉这张门不会放松任何现有门限：yaw 仍受 running_correction_max_yaw_deg(1°) 封顶，
    // 位置根本不落地，错配由 running_correction_max_fitness/min_overlap + 二次确认负责。
    declare_parameter<bool>("running_correction_skip_position_jump_gate", true);
    // 行进中角度修正的「二次确认」：真实系统性漂移在相邻两次纠正之间同号且量级接近；
    // 而实测同一轮出现过 −0.16 / −1.70 / +0.25 / −0.37 这种来回翻的噪声序列。
    // 打开后：第一份过质量门的结果只做参照、不落地，下一份同号且差值 <= tol 才落地。
    declare_parameter<bool>("running_correction_require_consistent_yaw", true);
    declare_parameter<double>("running_correction_yaw_consistency_tol_deg", 0.5);
    declare_parameter<double>("running_correction_yaw_consistency_window_sec", 120.0);
    // 小于这个角度不做二次确认（噪声量级，落地与否都无所谓，别为了它多等一票）。
    declare_parameter<double>("running_correction_yaw_consistency_min_deg", 0.1);
    declare_parameter<bool>("enable_consistency_filter", true);
    declare_parameter<int>("consistency_min_samples", 3);
    declare_parameter<double>("consistency_max_spread_m", 0.5);
    // 运动后重定位的「一致性窗口已失效」判定：离上次采纳定位时 odom 位移超过这么多米，
    // 就说明窗口里存的还是「运动前」的旧解（运动期不会有 attempt 过门，窗口不刷新），
    // 此时再拿新结果和旧解比，正确结果也会被判 consistency_reject。
    // 触发后：清空窗口，并把本次结果按「重新锚定」直接采纳（等同冷启动；跳变门/overlap
    // 门仍然生效）。<=0 关闭该判定，退化成「必须攒够 consistency_min_samples 次」的老行为。
    declare_parameter<double>("consistency_reset_odom_dist_m", 0.5);
    // 定位结果中位数聚合：同一次停留内把前 N 个「过全部门控+一致性」的结果攒起来，
    // 发布它们的分量中位数（x/y 逐分量、yaw 圆周中位），攒满即冻结，不再随
    // 「这次凑巧成功了几次、最后一次是哪个」变化。所有门限（fitness/overlap/跳变/
    // 一致性散布）一条不动，只改「从通过的结果里取哪个值」。<=1 关闭（退化为逐次采纳）。
    declare_parameter<bool>("enable_result_median_filter", true);
    declare_parameter<int>("result_median_window", 3);
    // 一致性定稿：窗口里的样本必须「彼此吻合」才算定稿，否则继续采样（窗口按最近 N 个
    // 滑动，某一轮候选偏了能被后来的样本挤掉）。吻合判据：两两 x/y 距 <= radius 且
    // yaw 圆周差 <= yaw_tol；取成员最多的一簇，簇大小 >= min_samples 即定稿，发布值改取
    // 这簇的中位（而不是把偏样本也平均进来）。这不是收紧任何门限：每个样本照旧要过
    // fitness/overlap/跳变/一致性；这里只决定「几个已过门的样本互相同意才敢定稿」。
    declare_parameter<bool>("enable_result_consensus", true);
    declare_parameter<double>("result_consensus_radius_m", 0.25);
    declare_parameter<double>("result_consensus_yaw_deg", 1.5);
    declare_parameter<int>("result_consensus_min_samples", 2);
    // 高置信首票直接定稿：若本轮是新停留的第 1 个通过全部现有门控的样本，且本身
    // fitness/overlap 足够好，则不等第二票/一致性窗口，直接置 agg_finalized 并发布。
    // 弱匹配仍走原来的多票定稿。默认 false 保持旧行为，Livox 配置里已开启。
    declare_parameter<bool>("enable_high_confidence_first_vote_finalize", false);
    declare_parameter<double>("high_confidence_first_vote_max_fitness", 0.9);
    declare_parameter<double>("high_confidence_first_vote_min_overlap", 0.55);
    // 丢失恢复开关，默认关闭：跳变门始终生效（始终以实时 RViz 位置为参照，超限拒/不超采纳）。
    declare_parameter<bool>("enable_stale_recovery", false);
    declare_parameter<double>("stale_recovery_timeout_sec", 60.0);
    declare_parameter<bool>("publish_planar_map_to_odom", true);
    declare_parameter<bool>("constrain_registration_to_ground_vehicle", true);
    declare_parameter<double>("planar_map_odom_z", 0.0);
    declare_parameter<bool>("publish_map_to_odom", false);
    // 黄线避让已知横向位移补偿：只改发布的 map->odom（不改内部定位估计）。
    // 当门控段号在 yellow_offset_segments 内、且避让 active 后，给 map->odom 的平移加上
    // (yellow_offset_x, yellow_offset_y)（map 系，米），按 ramp_in/out 渐入渐出。
    declare_parameter<bool>("yellow_offset_enable", false);
    declare_parameter<double>("yellow_offset_x", 0.0);
    declare_parameter<double>("yellow_offset_y", 0.0);
    declare_parameter<std::string>("yellow_offset_segments", "3");
    declare_parameter<std::string>(
      "yellow_offset_segment_topic", "/yellow_line_segment_gate/segment");
    declare_parameter<std::string>(
      "yellow_offset_active_topic", "/yellow_line_avoid/active");
    declare_parameter<bool>("yellow_offset_arm_on_active", true);
    declare_parameter<double>("yellow_offset_ramp_in_sec", 60.0);
    declare_parameter<double>("yellow_offset_ramp_out_sec", 2.0);
    // 动态横向冻结（B）：避让 active 时冻结发布位姿的横向分量，之后持续扣 lat_offset；
    // 每换一条直道（段号变化）清零刷新。只改发布的 map->odom，内部定位仍是原始估计。
    declare_parameter<bool>("yellow_lat_freeze_enable", false);
    declare_parameter<std::string>(
      "yellow_lat_normal_topic", "/yellow_line_segment_gate/normal");
    declare_parameter<double>("yellow_lat_max_m", 4.0);
    declare_parameter<bool>("publish_localization_seed", false);
    declare_parameter<std::string>(
      "localization_seed_topic", "/fastlio_nav2/bevplace/local_tracking_seed");
    // TEASER 局部跟踪的 status 主题；非空时 verifier 监听它，收到 TEASER accept 后把
    // map->odom 的持续发布权交出去（第一次定位由 verifier 直接发，后续由 TEASER 接管）。
    declare_parameter<std::string>("local_tracking_status_topic", "");
    declare_parameter<double>("map_odom_publish_period_sec", 0.05);
    declare_parameter<bool>("publish_debug_clouds", true);
    declare_parameter<bool>("enable_map_odom_smoothing", true);
    declare_parameter<double>("map_odom_smooth_time_constant_sec", 3.0);
  }

  void load_parameters()
  {
    session_dir_ = get_parameter("session_dir").as_string();
    global_map_pcd_ = get_parameter("global_map_pcd").as_string();
    source_cloud_topic_ = get_parameter("source_cloud_topic").as_string();
    candidates_topic_ = get_parameter("candidates_topic").as_string();
    candidate_ids_topic_ = get_parameter("candidate_ids_topic").as_string();
    status_topic_ = get_parameter("status_topic").as_string();
    global_map_topic_ = get_parameter("global_map_topic").as_string();
    local_submap_topic_ = get_parameter("local_submap_topic").as_string();
    target_submap_topic_ = get_parameter("target_submap_topic").as_string();
    aligned_submap_topic_ = get_parameter("aligned_submap_topic").as_string();
    map_frame_ = get_parameter("map_frame").as_string();
    odom_frame_ = get_parameter("odom_frame").as_string();
    lidar_frame_ = get_parameter("lidar_frame").as_string();
    base_frame_ = get_parameter("base_frame").as_string();
    enable_manual_initial_pose_ = get_parameter("enable_manual_initial_pose").as_bool();
    manual_initial_pose_topic_ = get_parameter("manual_initial_pose_topic").as_string();
    tf_lookup_timeout_sec_ = get_parameter("tf_lookup_timeout_sec").as_double();
    use_latest_tf_on_extrapolation_ = get_parameter("use_latest_tf_on_extrapolation").as_bool();
    raw_fastlio_to_ros_.linear() = axis_remap(
      get_parameter("source_forward_axis").as_string(),
      get_parameter("source_forward_sign").as_double(),
      get_parameter("source_left_axis").as_string(),
      get_parameter("source_left_sign").as_double(),
      get_parameter("source_up_axis").as_string(),
      get_parameter("source_up_sign").as_double());
    global_map_voxel_leaf_size_ = get_parameter("global_map_voxel_leaf_size").as_double();
    target_submap_radius_m_ = get_parameter("target_submap_radius_m").as_double();
    bev_database_dir_ = get_parameter("bev_database_dir").as_string();
    use_candidate_keyframe_target_ = get_parameter("use_candidate_keyframe_target").as_bool();
    enable_keyframe_yaw_search_ = get_parameter("enable_keyframe_yaw_search").as_bool();
    keyframe_yaw_search_step_deg_ = get_parameter("keyframe_yaw_search_step_deg").as_double();
    keyframe_yaw_search_steps_ = get_parameter("keyframe_yaw_search_steps").as_int();
    enable_keyframe_translation_search_ = get_parameter("enable_keyframe_translation_search").as_bool();
    keyframe_translation_search_range_m_ = get_parameter("keyframe_translation_search_range_m").as_double();
    keyframe_translation_search_step_m_ = get_parameter("keyframe_translation_search_step_m").as_double();
    max_candidates_to_verify_ = get_parameter("max_candidates_to_verify").as_int();
    min_source_points_ = get_parameter("min_source_points").as_int();
    min_target_points_ = get_parameter("min_target_points").as_int();
    source_cloud_max_age_sec_ = get_parameter("source_cloud_max_age_sec").as_double();
    candidate_sync_timeout_sec_ = get_parameter("candidate_sync_timeout_sec").as_double();
    source_cloud_preprocessed_ = get_parameter("source_cloud_preprocessed").as_bool();
    registration_voxel_leaf_size_ = get_parameter("registration_voxel_leaf_size").as_double();
    enable_registration_range_filter_ = get_parameter("enable_registration_range_filter").as_bool();
    registration_min_range_m_ = get_parameter("registration_min_range_m").as_double();
    registration_max_range_m_ = get_parameter("registration_max_range_m").as_double();
    enable_registration_z_filter_ = get_parameter("enable_registration_z_filter").as_bool();
    registration_min_z_m_ = get_parameter("registration_min_z_m").as_double();
    registration_max_z_m_ = get_parameter("registration_max_z_m").as_double();
    registration_backend_ = get_parameter("registration_backend").as_string();
    gicp_max_iterations_ = get_parameter("gicp_max_iterations").as_int();
    gicp_max_correspondence_distance_ = get_parameter("gicp_max_correspondence_distance").as_double();
    gicp_transformation_epsilon_ = get_parameter("gicp_transformation_epsilon").as_double();
    gicp_euclidean_fitness_epsilon_ = get_parameter("gicp_euclidean_fitness_epsilon").as_double();
    small_gicp_num_threads_ = get_parameter("small_gicp_num_threads").as_int();
    small_gicp_correspondence_randomness_ = get_parameter("small_gicp_correspondence_randomness").as_int();
    small_gicp_rotation_epsilon_ = get_parameter("small_gicp_rotation_epsilon").as_double();
    ndt_resolution_ = get_parameter("ndt_resolution").as_double();
    ndt_step_size_ = get_parameter("ndt_step_size").as_double();
    fitness_score_max_range_ = get_parameter("fitness_score_max_range").as_double();
    max_fitness_score_ = get_parameter("max_fitness_score").as_double();
    max_fitness_score_cold_start_ = get_parameter("max_fitness_score_cold_start").as_double();
    enable_cold_start_ambiguity_gate_ = get_parameter("enable_cold_start_ambiguity_gate").as_bool();
    cold_start_ambiguity_distance_m_ = get_parameter("cold_start_ambiguity_distance_m").as_double();
    cold_start_ambiguity_fitness_ratio_ =
      get_parameter("cold_start_ambiguity_fitness_ratio").as_double();
    overlap_distance_m_ = get_parameter("overlap_distance_m").as_double();
    min_overlap_ratio_ = get_parameter("min_overlap_ratio").as_double();
    max_yaw_correction_deg_ = get_parameter("max_yaw_correction_deg").as_double();
    max_map_odom_roll_pitch_deg_ = get_parameter("max_map_odom_roll_pitch_deg").as_double();
    max_map_odom_jump_m_ = get_parameter("max_map_odom_jump_m").as_double();
    max_map_odom_jump_yaw_deg_ = get_parameter("max_map_odom_jump_yaw_deg").as_double();
    large_correction_gate_jump_m_ = get_parameter("large_correction_gate_jump_m").as_double();
    large_correction_max_fitness_ = get_parameter("large_correction_max_fitness").as_double();
    large_correction_min_overlap_ = get_parameter("large_correction_min_overlap").as_double();
    large_jump_consensus_tol_m_ = get_parameter("large_jump_consensus_tol_m").as_double();
    large_jump_consensus_max_fitness_ =
      get_parameter("large_jump_consensus_max_fitness").as_double();
    large_jump_consensus_min_votes_ = get_parameter("large_jump_consensus_min_votes").as_int();
    large_jump_consensus_window_sec_ =
      get_parameter("large_jump_consensus_window_sec").as_double();
    enable_stale_attempt_label_ = get_parameter("enable_stale_attempt_label").as_bool();
    stale_attempt_age_sec_ = get_parameter("stale_attempt_age_sec").as_double();
    drop_superseded_verdicts_ = get_parameter("drop_superseded_verdicts").as_bool();
    superseded_verdict_margin_sec_ = get_parameter("superseded_verdict_margin_sec").as_double();
    running_correction_max_yaw_deg_ = get_parameter("running_correction_max_yaw_deg").as_double();
    running_correction_max_fitness_ = get_parameter("running_correction_max_fitness").as_double();
    running_correction_max_dyaw_deg_ = get_parameter("running_correction_max_dyaw_deg").as_double();
    running_correction_dyaw_rate_max_per_m_ =
      get_parameter("running_correction_dyaw_rate_max_per_m").as_double();
    running_correction_dyaw_rate_min_deg_ =
      get_parameter("running_correction_dyaw_rate_min_deg").as_double();
    running_correction_dyaw_rate_override_fitness_ =
      get_parameter("running_correction_dyaw_rate_override_fitness").as_double();
    stationary_bypass_enable_ = get_parameter("stationary_bypass_enable").as_bool();
    stationary_window_sec_ = get_parameter("stationary_window_sec").as_double();
    stationary_max_disp_m_ = get_parameter("stationary_max_disp_m").as_double();
    stationary_max_yaw_deg_ = get_parameter("stationary_max_yaw_deg").as_double();
    stationary_max_dyaw_deg_ = get_parameter("stationary_max_dyaw_deg").as_double();
    stationary_agree_tol_deg_ = get_parameter("stationary_agree_tol_deg").as_double();
    stationary_agree_window_sec_ = get_parameter("stationary_agree_window_sec").as_double();
    stationary_good_fitness_ = get_parameter("stationary_good_fitness").as_double();
    stationary_good_overlap_ = get_parameter("stationary_good_overlap").as_double();
    running_correction_min_overlap_ = get_parameter("running_correction_min_overlap").as_double();
    running_correction_skip_position_jump_gate_ =
      get_parameter("running_correction_skip_position_jump_gate").as_bool();
    running_correction_require_consistent_yaw_ =
      get_parameter("running_correction_require_consistent_yaw").as_bool();
    running_correction_yaw_consistency_tol_deg_ =
      get_parameter("running_correction_yaw_consistency_tol_deg").as_double();
    running_correction_yaw_consistency_window_sec_ =
      get_parameter("running_correction_yaw_consistency_window_sec").as_double();
    running_correction_yaw_consistency_min_deg_ =
      get_parameter("running_correction_yaw_consistency_min_deg").as_double();
    enable_consistency_filter_ = get_parameter("enable_consistency_filter").as_bool();
    consistency_min_samples_ = get_parameter("consistency_min_samples").as_int();
    consistency_max_spread_m_ = get_parameter("consistency_max_spread_m").as_double();
    consistency_reset_odom_dist_m_ = get_parameter("consistency_reset_odom_dist_m").as_double();
    enable_result_median_filter_ = get_parameter("enable_result_median_filter").as_bool();
    result_median_window_ = get_parameter("result_median_window").as_int();
    enable_result_consensus_ = get_parameter("enable_result_consensus").as_bool();
    result_consensus_radius_m_ = get_parameter("result_consensus_radius_m").as_double();
    result_consensus_yaw_deg_ = get_parameter("result_consensus_yaw_deg").as_double();
    result_consensus_min_samples_ = get_parameter("result_consensus_min_samples").as_int();
    enable_high_confidence_first_vote_finalize_ =
      get_parameter("enable_high_confidence_first_vote_finalize").as_bool();
    high_confidence_first_vote_max_fitness_ =
      get_parameter("high_confidence_first_vote_max_fitness").as_double();
    high_confidence_first_vote_min_overlap_ =
      get_parameter("high_confidence_first_vote_min_overlap").as_double();
    enable_stale_recovery_ = get_parameter("enable_stale_recovery").as_bool();
    stale_recovery_timeout_sec_ = get_parameter("stale_recovery_timeout_sec").as_double();
    publish_planar_map_to_odom_ = get_parameter("publish_planar_map_to_odom").as_bool();
    constrain_registration_to_ground_vehicle_ = get_parameter("constrain_registration_to_ground_vehicle").as_bool();
    planar_map_odom_z_ = get_parameter("planar_map_odom_z").as_double();
    publish_map_to_odom_ = get_parameter("publish_map_to_odom").as_bool();
    yellow_offset_enable_ = get_parameter("yellow_offset_enable").as_bool();
    yellow_offset_x_ = get_parameter("yellow_offset_x").as_double();
    yellow_offset_y_ = get_parameter("yellow_offset_y").as_double();
    yellow_offset_segment_topic_ = get_parameter("yellow_offset_segment_topic").as_string();
    yellow_offset_active_topic_ = get_parameter("yellow_offset_active_topic").as_string();
    yellow_offset_arm_on_active_ = get_parameter("yellow_offset_arm_on_active").as_bool();
    yellow_offset_ramp_in_sec_ = get_parameter("yellow_offset_ramp_in_sec").as_double();
    yellow_offset_ramp_out_sec_ = get_parameter("yellow_offset_ramp_out_sec").as_double();
    yellow_offset_segments_.clear();
    {
      std::stringstream ss(get_parameter("yellow_offset_segments").as_string());
      std::string item;
      while (std::getline(ss, item, ',')) {
        try {
          yellow_offset_segments_.insert(std::stoi(item));
        } catch (...) {
          RCLCPP_WARN(get_logger(), "yellow_offset_segments 忽略无效段号: %s", item.c_str());
        }
      }
    }
    yellow_offset_last_update_ = now();
    yellow_lat_freeze_enable_ = get_parameter("yellow_lat_freeze_enable").as_bool();
    yellow_lat_normal_topic_ = get_parameter("yellow_lat_normal_topic").as_string();
    yellow_lat_max_m_ = get_parameter("yellow_lat_max_m").as_double();
    publish_localization_seed_ = get_parameter("publish_localization_seed").as_bool();
    localization_seed_topic_ = get_parameter("localization_seed_topic").as_string();
    local_tracking_status_topic_ = get_parameter("local_tracking_status_topic").as_string();
    map_odom_publish_period_sec_ = get_parameter("map_odom_publish_period_sec").as_double();
    publish_debug_clouds_ = get_parameter("publish_debug_clouds").as_bool();
    enable_map_odom_smoothing_ = get_parameter("enable_map_odom_smoothing").as_bool();
    map_odom_smooth_time_constant_sec_ = get_parameter("map_odom_smooth_time_constant_sec").as_double();

    if (registration_backend_ != "small_gicp" && registration_backend_ != "ndt") {
      throw std::runtime_error("registration_backend must be small_gicp or ndt");
    }
    if (keyframe_yaw_search_step_deg_ <= 0.0 || keyframe_yaw_search_steps_ < 0) {
      throw std::runtime_error("keyframe yaw search parameters must be non-negative");
    }
    if (keyframe_translation_search_range_m_ < 0.0 || keyframe_translation_search_step_m_ <= 0.0) {
      throw std::runtime_error(
        "keyframe translation search requires range >= 0 and step > 0");
    }
    if (consistency_min_samples_ < 1) {
      throw std::runtime_error("consistency_min_samples must be >= 1");
    }
    if (consistency_max_spread_m_ < 0.0) {
      throw std::runtime_error("consistency_max_spread_m must be non-negative");
    }
    if (result_median_window_ < 1) {
      throw std::runtime_error("result_median_window must be >= 1");
    }
    if (result_consensus_min_samples_ < 1 ||
      result_consensus_min_samples_ > std::max(1, result_median_window_))
    {
      throw std::runtime_error(
              "result_consensus_min_samples must be in [1, result_median_window]");
    }
    if (result_consensus_radius_m_ < 0.0 || result_consensus_yaw_deg_ < 0.0) {
      throw std::runtime_error("result_consensus_radius_m/yaw_deg must be non-negative");
    }
    if (high_confidence_first_vote_max_fitness_ < 0.0 ||
      high_confidence_first_vote_min_overlap_ < 0.0 ||
      high_confidence_first_vote_min_overlap_ > 1.0)
    {
      throw std::runtime_error(
              "high_confidence_first_vote_max_fitness must be >= 0 and min_overlap in [0, 1]");
    }
    if (candidate_sync_timeout_sec_ <= 0.0) {
      throw std::runtime_error("candidate_sync_timeout_sec must be positive");
    }
  }

  void load_global_map()
  {
    const auto path = resolve_path(session_dir_, global_map_pcd_);
    RCLCPP_INFO(get_logger(), "Loading BEVPlace verifier map: %s", path.string().c_str());
    global_map_ = transform_cloud(load_cloud(path), raw_fastlio_to_ros_);
    RCLCPP_INFO(get_logger(), "BEVPlace verifier map raw/ros points: %zu", global_map_->size());
    global_map_ = voxel_downsample(global_map_, global_map_voxel_leaf_size_);
    RCLCPP_INFO(get_logger(), "BEVPlace verifier map downsampled points: %zu", global_map_->size());
    if (global_map_->empty()) {
      throw std::runtime_error("BEVPlace verifier global map is empty");
    }
    global_map_tree_.setInputCloud(global_map_);
  }

  void load_keyframe_database()
  {
    const auto database_dir = resolve_path(session_dir_, bev_database_dir_);
    const auto manifest_path = database_dir / "manifest.csv";
    std::ifstream input(manifest_path);
    if (!input.is_open()) {
      throw std::runtime_error("failed to open BEVPlace manifest: " + manifest_path.string());
    }

    std::string line;
    if (!std::getline(input, line)) {
      throw std::runtime_error("BEVPlace manifest is empty: " + manifest_path.string());
    }
    const auto header = split_csv_row(line);
    std::unordered_map<std::string, std::size_t> column;
    for (std::size_t i = 0; i < header.size(); ++i) {
      column.emplace(header[i], i);
    }
    const std::vector<std::string> required{
      "id", "pcd_path", "ros_x", "ros_y", "ros_z", "ros_qx", "ros_qy", "ros_qz", "ros_qw"};
    for (const auto & name : required) {
      if (column.find(name) == column.end()) {
        throw std::runtime_error("BEVPlace manifest missing column: " + name);
      }
    }

    keyframe_targets_.clear();
    while (std::getline(input, line)) {
      if (line.empty()) {
        continue;
      }
      const auto fields = split_csv_row(line);
      if (fields.size() < header.size()) {
        continue;
      }
      KeyframeTargetRecord record;
      record.id = static_cast<std::uint32_t>(std::stoul(fields[column.at("id")]));
      record.pcd_path = fields[column.at("pcd_path")];
      geometry_msgs::msg::Pose pose;
      pose.position.x = std::stod(fields[column.at("ros_x")]);
      pose.position.y = std::stod(fields[column.at("ros_y")]);
      pose.position.z = std::stod(fields[column.at("ros_z")]);
      pose.orientation.x = std::stod(fields[column.at("ros_qx")]);
      pose.orientation.y = std::stod(fields[column.at("ros_qy")]);
      pose.orientation.z = std::stod(fields[column.at("ros_qz")]);
      pose.orientation.w = std::stod(fields[column.at("ros_qw")]);
      record.map_t_lidar = transform_from_pose(pose);
      keyframe_targets_.emplace(record.id, std::move(record));
    }
    if (keyframe_targets_.empty()) {
      throw std::runtime_error("no keyframe target loaded from: " + manifest_path.string());
    }
    RCLCPP_INFO(
      get_logger(), "Loaded %zu BEVPlace keyframe targets from %s",
      keyframe_targets_.size(), manifest_path.string().c_str());
  }

  Cloud::Ptr load_prepared_keyframe_target(const std::uint32_t id)
  {
    const auto cached = keyframe_target_cache_.find(id);
    if (cached != keyframe_target_cache_.end()) {
      return cached->second;
    }
    const auto record_it = keyframe_targets_.find(id);
    if (record_it == keyframe_targets_.end()) {
      return std::make_shared<Cloud>();
    }
    const auto & record = record_it->second;
    auto local = transform_cloud(load_cloud(resolve_path(session_dir_, record.pcd_path)), raw_fastlio_to_ros_);
    local = filter_source_cloud(
      local,
      enable_registration_range_filter_,
      registration_min_range_m_,
      registration_max_range_m_,
      enable_registration_z_filter_,
      registration_min_z_m_,
      registration_max_z_m_);
    local = voxel_downsample(local, registration_voxel_leaf_size_);
    auto target = transform_cloud(local, record.map_t_lidar);
    keyframe_target_cache_.emplace(id, target);
    return target;
  }

  void source_callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    auto cloud = std::make_shared<Cloud>();
    pcl::fromROSMsg(*msg, *cloud);
    std::vector<int> finite_indices;
    pcl::removeNaNFromPointCloud(*cloud, *cloud, finite_indices);
    cloud->is_dense = false;
    {
      std::lock_guard<std::mutex> lock(source_mutex_);
      latest_source_ = cloud;
      latest_source_stamp_ = rclcpp::Time(msg->header.stamp);
      latest_source_frame_ = msg->header.frame_id.empty() ? lidar_frame_ : msg->header.frame_id;
    }
    // 记一笔 odom 轨迹供「静止豁免」用。查不到 TF 就退化成最新帧，不影响主流程。
    if (stationary_bypass_enable_) {
      const std::string frame =
        msg->header.frame_id.empty() ? lidar_frame_ : msg->header.frame_id;
      try {
        auto tf = tf_buffer_.lookupTransform(
          odom_frame_, frame, rclcpp::Time(msg->header.stamp),
          rclcpp::Duration::from_seconds(0.02));
        record_odom_sample(rclcpp::Time(msg->header.stamp), transform_from_tf(tf));
      } catch (const tf2::TransformException &) {
        try {
          auto tf = tf_buffer_.lookupTransform(
            odom_frame_, frame, rclcpp::Time(0, 0, RCL_ROS_TIME),
            rclcpp::Duration::from_seconds(0.02));
          record_odom_sample(now(), transform_from_tf(tf));
        } catch (const tf2::TransformException &) {
        }
      }
    }

    // 大点云与小候选消息属于不同 topic，到达顺序不固定。若候选先到，
    // 在收到同时间戳源点云后自动恢复验证，而不是直接报 no_source_cloud。
    geometry_msgs::msg::PoseArray::SharedPtr pending;
    const auto source_stamp_ns = rclcpp::Time(msg->header.stamp).nanoseconds();
    {
      std::lock_guard<std::mutex> lock(candidate_metadata_mutex_);
      if (pending_candidates_ &&
        rclcpp::Time(pending_candidates_->header.stamp).nanoseconds() == source_stamp_ns &&
        latest_candidate_ids_stamp_ns_ == source_stamp_ns &&
        latest_candidate_ids_.size() >= pending_candidates_->poses.size())
      {
        pending = pending_candidates_;
        pending_candidates_.reset();
        pending_candidates_started_ns_ = 0;
      }
    }
    if (pending) {
      candidates_callback(pending);
    }
  }

  void manual_initial_pose_callback(
    const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg)
  {
    if (!msg->header.frame_id.empty() && msg->header.frame_id != map_frame_) {
      publish_status(
        "人工初值定位失败：坐标系不正确；bevplace_verifier reject manual_initialpose frame=" + msg->header.frame_id +
        " expected=" + map_frame_);
      return;
    }

    geometry_msgs::msg::TransformStamped odom_to_base;
    const rclcpp::Time requested_stamp(msg->header.stamp);
    try {
      odom_to_base = tf_buffer_.lookupTransform(
        odom_frame_, base_frame_, requested_stamp,
        rclcpp::Duration::from_seconds(tf_lookup_timeout_sec_));
    } catch (const tf2::TransformException &) {
      try {
        // RViz 初值时间戳可能稍早于 TF 缓存，失败时使用最新 odom 位姿接管。
        odom_to_base = tf_buffer_.lookupTransform(
          odom_frame_, base_frame_, rclcpp::Time(0, 0, RCL_ROS_TIME),
          rclcpp::Duration::from_seconds(tf_lookup_timeout_sec_));
      } catch (const tf2::TransformException & error) {
        publish_status(
          "人工初值定位失败：等待 odom TF；bevplace_verifier reject manual_initialpose waiting_tf " +
          std::string(error.what()));
        return;
      }
    }

    const Eigen::Affine3f map_t_base = transform_from_pose(msg->pose.pose);
    const Eigen::Affine3f odom_t_base = transform_from_tf(odom_to_base);
    const Eigen::Affine3f raw_map_t_odom = map_t_base * odom_t_base.inverse();
    if (!raw_map_t_odom.matrix().allFinite()) return;
    std::lock_guard<std::mutex> lock(anchor_mutex_);
    latest_map_t_odom_ = publish_planar_map_to_odom_ ?
      planarize_map_to_odom(raw_map_t_odom) : raw_map_t_odom;
    latest_map_odom_stamp_ = now();
    last_accept_time_ = now();
    has_localization_ = true;
    // 手动初值重新锚定：之前的黄线横向 offset 作废，用新的准确位姿。
    reset_yellow_lat_offset();
    publish_prior_anchor();
    // 手动初值是人为重新锚定，直接生效：让发布线程下一拍 snap，不做平滑缓动。
    smooth_map_t_odom_initialized_.store(false, std::memory_order_release);
    // 重新锚定后清空一致性历史，避免旧位置的缓存污染后续判定。
    consistency_history_.clear();
    // 中位数聚合窗口同理：人工初值是新的锚点，旧窗口里的样本不再属于「同一次停留」。
    reset_aggregate_window();
    // 人工初值后不带 odom 参照：后续 3 次要重新攒一致（与改动前行为一致），
    // 不能让「距上次采纳的 odom 位移」把人工初值后的第一次结果直接放行。
    has_consistency_odom_ref_ = false;

    const auto rpy = rotation_to_rpy(latest_map_t_odom_.rotation());
    std::ostringstream status;
    status << "BEVPlace++人工初值定位成功：已建立 map->odom；"
           << "bevplace_verifier accept manual_initialpose map_odom_xyzyaw=["
           << latest_map_t_odom_.translation().x() << ','
           << latest_map_t_odom_.translation().y() << ','
           << latest_map_t_odom_.translation().z() << ',' << rpy.yaw_deg << ']'
           << " published=" << (publish_map_to_odom_ ? "true" : "false");
    publish_status(status.str());
  }

  void candidate_ids_callback(const std_msgs::msg::Int64MultiArray::SharedPtr msg)
  {
    if (msg->data.size() < 2) {
      publish_status("BEVPlace++候选元数据无效：candidate_ids 至少需要时间戳和一个关键帧 ID");
      return;
    }
    geometry_msgs::msg::PoseArray::SharedPtr pending;
    {
      std::lock_guard<std::mutex> lock(candidate_metadata_mutex_);
      if (anchor_pub_ && !latest_attempt_.read(msg->data)) {
        publish_status("bevplace_verifier reject invalid_prior_metadata");
        return;
      }
      latest_candidate_ids_stamp_ns_ = msg->data.front();
      latest_candidate_ids_.clear();
      latest_candidate_ids_.reserve(msg->data.size() - 1);
      // data[1] 之后夹一个负数哨兵 -(attempt_seq+1)：客户端用它给每次尝试编号，让回执能
      // 「对号入座」（避免超时后重试时，上一次尝试的迟到回执被当成这一次的结论）。
      // 负数在下面的 ID 解析里本来就被跳过，所以老客户端（不带哨兵）照样能用；
      // 老验证器（不认识哨兵）也只是把它当无关负数忽略，ID 仍然按 rank 对齐。
      latest_candidate_ids_seq_ = 0;
      latest_candidate_ids_yaw_only_ = false;
      for (std::size_t i = anchor_pub_ ? 5U : 1U; i < msg->data.size(); ++i) {
        if (msg->data[i] < 0) {
          // 两个哨兵按量级区分：序号是 -(seq+1)（个位数~千位数），yaw_only 是
          // -1_000_000_001（客户端 running_correction_mode == yaw_only 时带）。
          if (msg->data[i] <= -1000000000LL) {
            latest_candidate_ids_yaw_only_ = true;
          } else {
            latest_candidate_ids_seq_ = static_cast<std::uint64_t>(-(msg->data[i] + 1));
          }
          continue;
        }
        latest_candidate_ids_.push_back(static_cast<std::uint32_t>(msg->data[i]));
      }
      if (pending_candidates_ &&
        rclcpp::Time(pending_candidates_->header.stamp).nanoseconds() == latest_candidate_ids_stamp_ns_)
      {
        pending = pending_candidates_;
        pending_candidates_.reset();
        pending_candidates_started_ns_ = 0;
      }
    }
    if (pending) {
      candidates_callback(pending);
    }
  }

  void candidates_callback(const geometry_msgs::msg::PoseArray::SharedPtr msg)
  {
    std::vector<std::uint32_t> candidate_ids;
    // 本次尝试序号（0 = 老客户端没带）。只用来给回执打标签，让客户端能把「属于哪一次
    // 尝试」对上号，不参与任何门控。
    std::uint64_t attempt_seq = 0;
    // 本次尝试是否只准落地旋转（客户端 running_correction_mode == yaw_only 且这是
    // 行进中纠偏）。不改变任何门控，只改变「采纳后怎么落到 map->odom」。
    prior_localization::Attempt attempt_info;
    bool attempt_yaw_only = false;
    if (use_candidate_keyframe_target_) {
      const auto stamp_ns = rclcpp::Time(msg->header.stamp).nanoseconds();
      std::lock_guard<std::mutex> lock(candidate_metadata_mutex_);
      if (latest_candidate_ids_stamp_ns_ != stamp_ns || latest_candidate_ids_.size() < msg->poses.size()) {
        // 两个 topic 的 DDS 到达顺序不固定，先暂存 PoseArray，等同时间戳 ID 到达后再验证。
        pending_candidates_ = msg;
        pending_candidates_started_ns_ = now().nanoseconds();
        return;
      }
      candidate_ids = latest_candidate_ids_;
      attempt_info = latest_attempt_;
      attempt_seq = latest_candidate_ids_seq_;
      attempt_yaw_only = latest_candidate_ids_yaw_only_;
    } else {
      std::lock_guard<std::mutex> lock(candidate_metadata_mutex_);
      attempt_seq = latest_candidate_ids_seq_;
      attempt_yaw_only = latest_candidate_ids_yaw_only_;
    }
    const std::string seq_tag = attempt_seq > 0 ?
      (" attempt_seq=" + std::to_string(attempt_seq)) : std::string();
    const auto cancelled = [&]() {
      if (!anchor_pub_) return false;
      if (attempt_info.expired(now().nanoseconds(), cancelled_through_.load())) {
        publish_status("bevplace_verifier reject expired_or_cancelled" + seq_tag);
        return true;
      }
      return false;
    };
    if (cancelled()) return;
    if (!attempt_info.allowed(prior_mode_ == "fixed", has_localization_.load())) {
      publish_status("bevplace_verifier reject fixed_prior_locked" + seq_tag);
      return;
    }

    if (attempt_info.manual_session && attempt_info.manual_session != last_manual_session_) {
      // A new click at the same stop must not reuse an already frozen median.
      last_manual_session_ = attempt_info.manual_session;
      reset_aggregate_window();
      consistency_history_.clear();
      large_jump_samples_.clear();
      has_consistency_odom_ref_ = false;
    }

    Cloud::Ptr source;
    rclcpp::Time source_stamp;
    std::string source_frame;
    {
      std::lock_guard<std::mutex> lock(source_mutex_);
      source = latest_source_;
      source_stamp = latest_source_stamp_;
      source_frame = latest_source_frame_;
    }
    const rclcpp::Time candidate_stamp(msg->header.stamp);
    if (!source || source->empty() || source_stamp.nanoseconds() != candidate_stamp.nanoseconds()) {
      {
        std::lock_guard<std::mutex> lock(candidate_metadata_mutex_);
        pending_candidates_ = msg;
        pending_candidates_started_ns_ = now().nanoseconds();
      }
      publish_status(
        "BEVPlace++候选已到达，等待同时间戳源点云；bevplace_verifier waiting_source_cloud "
        "candidate_stamp=" + std::to_string(candidate_stamp.nanoseconds()) +
        " source_stamp=" + std::to_string(source_stamp.nanoseconds()));
      return;
    }

    Eigen::Affine3f odom_t_lidar;
    if (!lookup_odom_to_lidar(source_frame, source_stamp, odom_t_lidar)) {
      return;
    }

    auto source_prepared = prepare_source(source);
    if (source_prepared->size() < static_cast<std::size_t>(min_source_points_)) {
      publish_status(
        "BEVPlace++匹配失败：源点云过少；bevplace_verifier reject sparse_source points=" +
        std::to_string(source_prepared->size()) + seq_tag);
      return;
    }

    RegistrationAttempt best;
    // 次优（同样通过了全部门控）。冷启动歧义门要靠它判断「两个地点分不开」：
    // 只要冠军和它不相邻、fitness 又拉不开差距，就说明检索本身分不清，不该发布。
    RegistrationAttempt runner_up;
    std::vector<std::string> reject_logs;
    const int count = std::min<int>(static_cast<int>(msg->poses.size()), std::max(1, max_candidates_to_verify_));
    for (int rank = 0; rank < count; ++rank) {
      const auto initial = transform_from_pose(msg->poses[static_cast<std::size_t>(rank)]);
      const std::uint32_t candidate_id = use_candidate_keyframe_target_ ?
        candidate_ids[static_cast<std::size_t>(rank)] : 0U;
      Cloud::Ptr target;
      try {
        target = use_candidate_keyframe_target_ ?
          load_prepared_keyframe_target(candidate_id) :
          crop_global_map(initial.translation(), target_submap_radius_m_);
      } catch (const std::exception & error) {
        reject_logs.push_back(
          "rank=" + std::to_string(rank + 1) + " id=" + std::to_string(candidate_id) +
          " keyframe_load=" + error.what());
        continue;
      }
      if (target->size() < static_cast<std::size_t>(min_target_points_)) {
        reject_logs.push_back(
          "rank=" + std::to_string(rank + 1) + " id=" + std::to_string(candidate_id) +
          " sparse_target=" + std::to_string(target->size()));
        continue;
      }
      auto target_prepared = use_candidate_keyframe_target_ ?
        target : voxel_downsample(target, registration_voxel_leaf_size_);
      auto attempt = run_registration_with_yaw_search(
        rank + 1, candidate_id, initial, source_prepared, target_prepared, odom_t_lidar,
        attempt_yaw_only);
      attempt.target = target;
      double jump_xy_m = 0.0;
      double jump_yaw_deg = 0.0;
      auto reasons = evaluate_attempt(
        attempt, jump_xy_m, jump_yaw_deg, attempt_yaw_only);
      // 大平移品质门的多票一致放行（2026-11-30）：位姿有固定偏移时，跳变大但多次
      // 独立匹配彼此一致的结果不该被品质门永久挡住。
      if (cancelled()) return;
      try_large_jump_consensus(attempt, candidate_stamp, reasons);
      if (!reasons.empty()) {
        reject_logs.push_back(
          "rank=" + std::to_string(rank + 1) +
          " id=" + std::to_string(candidate_id) +
          " reason=" + join_reasons(reasons) +
          " fitness=" + format_double(attempt.fitness) +
          " overlap=" + format_double(attempt.overlap) +
          " jump_xy_m=" + format_double(jump_xy_m) +
          " jump_yaw_deg=" + format_double(jump_yaw_deg) +
          " z_fix=" + format_double(attempt.scoring_z_offset_m) +
          " age_sec=" + format_double(attempt_data_age_sec()));
        continue;
      }
      const double quality = attempt_quality(attempt);
      if (quality > attempt_quality(best)) {
        runner_up = best;
        best = std::move(attempt);
      } else if (quality > attempt_quality(runner_up)) {
        runner_up = std::move(attempt);
      }
    }

    if (!best.converged) {
      publish_status(
        "BEVPlace++匹配失败：small_gicp 验证未通过；bevplace_verifier reject no_verified_candidate " +
        join_reasons(reject_logs) + seq_tag);
      return;
    }

    // 已被取代的裁决（见 drop_superseded_verdicts 参数注释）：这份候选的点云/初值是在
    // 上一次采纳落地之前形成的，它的 initial_map_t_lidar 用的是旧 map->odom，收敛结果只会
    // 围着错的初值打转。必须在这里丢掉——再往后走就会污染聚合窗口/一致性窗口，并最终
    // 覆盖掉已经发布出去的正确 map->odom。
    if (drop_superseded_verdicts_ && last_accept_time_.nanoseconds() > 0) {
      const double stale_by_sec = static_cast<double>(
        last_accept_time_.nanoseconds() - candidate_stamp.nanoseconds()) * 1e-9;
      if (stale_by_sec > superseded_verdict_margin_sec_) {
        publish_status(
          "BEVPlace++匹配失败：这次尝试已被取代（它的点云/初值形成于上一次采纳之前）；"
          "bevplace_verifier reject superseded_verdict" +
          std::string(" id=") + std::to_string(best.candidate_id) +
          " fitness=" + format_double(best.fitness) +
          " overlap=" + format_double(best.overlap) +
          " yaw_corr=" + format_double(best.yaw_correction_deg) +
          " attempt_stamp=" + std::to_string(candidate_stamp.nanoseconds()) +
          " stale_by=" + format_double(stale_by_sec) + "s" +
          " margin=" + format_double(superseded_verdict_margin_sec_) + "s" + seq_tag +
          "：上一次采纳之后才形成的尝试会重新做匹配");
        return;
      }
    }

    // 冷启动歧义门：同一份子图里有两个**位置不相邻**的候选都通过了门控，且冠军的 fitness
    // 没能明显领先（默认要求至少好 30%），说明描述子+配准都分不清这两个地方。此时发布哪一个
    // 都是赌运气 —— 实测同一地点 16 次尝试里，正确地点 fitness 0.35~0.97、错地点 1.42~1.81，
    // 但候选列表里经常同时装着两簇（id 561/562/564 与 2328/2329/2331，descriptor 只差 0.013）。
    // 宁可这一轮不发布，等车动一下换个视点再来；错定位的代价远大于晚几秒出车。
    if (!has_localization_ && enable_cold_start_ambiguity_gate_ && runner_up.converged) {
      const double separation_m =
        static_cast<double>(
        (best.map_t_lidar.translation() - runner_up.map_t_lidar.translation()).head<2>().norm());
      if (separation_m > cold_start_ambiguity_distance_m_) {
        const double best_fit = std::max(best.fitness, 1e-6);
        const double runner_fit = std::max(runner_up.fitness, 1e-6);
        if (best_fit > cold_start_ambiguity_fitness_ratio_ * runner_fit) {
          publish_status(
            "BEVPlace++匹配失败：两个不相邻的候选地点分不开；bevplace_verifier reject ambiguous "
            "best_id=" + std::to_string(best.candidate_id) +
            " best_fitness=" + format_double(best.fitness) +
            " runner_id=" + std::to_string(runner_up.candidate_id) +
            " runner_fitness=" + format_double(runner_up.fitness) +
            " separation=" + format_double(separation_m) + "m" +
            " required_ratio=" + format_double(cold_start_ambiguity_fitness_ratio_) + seq_tag);
          return;
        }
      }
    }

    // 距上次采纳定位时的 odom 位移。同时喂给两个判定：
    // ①中位数聚合窗口是否还是「同一次停留」；②一致性窗口是否已失效（运动前的旧解）。
    double odom_moved_since_accept_m = 0.0;
    if (has_localization_ && has_consistency_odom_ref_) {
      const Eigen::Vector2f odom_xy = odom_t_lidar.translation().head<2>();
      odom_moved_since_accept_m =
        static_cast<double>((odom_xy - last_consistency_odom_xy_).norm());
    }

    // 本次匹配相对「当前锚点」的航向修正量。yaw_only 和停靠/全局纠偏共用同一个量，
    // 后面两道（按里程的合理性门、yaw_only 的落地）都用它。
    double attempt_dyaw_deg = 0.0;
    if (has_localization_) {
      const double old_yaw_rad = rotation_to_rpy(latest_map_t_odom_.rotation()).yaw_deg * kPi / 180.0;
      const double new_yaw_rad = rotation_to_rpy(best.map_t_odom.rotation()).yaw_deg * kPi / 180.0;
      attempt_dyaw_deg = rad_to_deg(std::remainder(new_yaw_rad - old_yaw_rad, 2.0 * kPi));
    }

    // ---- 修正量合理性门（按里程，yaw_only 与停靠/全局都生效）----
    // 一次纠偏能修多少度，和「距上次采纳走了多远」是挂钩的：实测本机 FAST-LIO 的真实
    // 漂移是 0.03~0.08 °/m，所以 12m 最多 1°、20m 最多 2°。超出太多的一律是错匹配。
    // 实测 2026-11-16 16:47 轮：12.7m 要拧 3.21°（0.25 °/m）、6.5m 要拧 2.82°（0.44 °/m），
    // 是真实速率的 5~15 倍，落地后把车头累计拧左约 4°，看起来就是"直线越走越歪"。
    // 对照组 15:43 轮的 4 次纠偏是 0.008~0.073 °/m，全部在限内，不受影响。
    if (has_localization_ && running_correction_dyaw_rate_max_per_m_ > 0.0) {
      double dyaw_limit = std::max(
        running_correction_dyaw_rate_min_deg_,
        running_correction_dyaw_rate_max_per_m_ * odom_moved_since_accept_m);
      if (running_correction_max_dyaw_deg_ > 0.0) {
        dyaw_limit = std::min(dyaw_limit, running_correction_max_dyaw_deg_);
      }
      // 高置信匹配（fitness 足够小）可以越过这条门：被搬动/长时间丢失后重新锚定会
      // 出现"合法的大修正"，那种情况匹配质量通常很好。
      const bool high_confidence = best.fitness <= running_correction_dyaw_rate_override_fitness_;
      // 锚点过期（丢失恢复模式）时也放行，和跳变门的 stale_recovery 口径一致。
      const bool stale_anchor = enable_stale_recovery_ &&
        (now() - last_accept_time_) > rclcpp::Duration::from_seconds(stale_recovery_timeout_sec_);

      // ---- 静止豁免 ----
      // 车真的停着时，里程不增长，速率门会把一个固定偏差永远拒掉（2026-11-18 15:57 轮）。
      // 改成：质量门够好，或连续两次同向且幅度接近 → 放行；仍有绝对上限。
      double stat_disp = 0.0;
      double stat_dyaw = 0.0;
      const bool stationary = stationary_bypass_enable_ && is_stationary(stat_disp, stat_dyaw);
      bool static_ok = false;
      bool static_agree = false;
      if (stationary) {
        if (last_stationary_valid_ &&
          (now() - last_stationary_time_) <
          rclcpp::Duration::from_seconds(stationary_agree_window_sec_) &&
          last_stationary_dyaw_deg_ * attempt_dyaw_deg > 0.0 &&
          std::abs(attempt_dyaw_deg - last_stationary_dyaw_deg_) <= stationary_agree_tol_deg_)
        {
          static_agree = true;
        }
        const bool quality_ok = best.fitness <= stationary_good_fitness_ &&
          best.overlap >= stationary_good_overlap_;
        static_ok = (static_agree || quality_ok) &&
          std::abs(attempt_dyaw_deg) <= stationary_max_dyaw_deg_;
        last_stationary_valid_ = true;
        last_stationary_dyaw_deg_ = attempt_dyaw_deg;
        last_stationary_time_ = now();
        if (static_ok) {
          RCLCPP_INFO(
            get_logger(),
            "静止豁免放行：dyaw=%.2f°（速率门只允许 %.2f°；静止 %.3fm/%.2f°；agree=%d fitness=%.2f overlap=%.2f）",
            attempt_dyaw_deg, dyaw_limit, stat_disp, stat_dyaw,
            static_agree ? 1 : 0, best.fitness, best.overlap);
        }
      } else {
        last_stationary_valid_ = false;
      }

      if (!high_confidence && !stale_anchor && !static_ok &&
        std::abs(attempt_dyaw_deg) > dyaw_limit) {
        publish_status(
          "BEVPlace++本次修正量与实际漂移速率不符；bevplace_verifier reject dyaw_rate_outlier"
          " id=" + std::to_string(best.candidate_id) +
          " dyaw=" + format_double(attempt_dyaw_deg) + "deg" +
          " limit=" + format_double(dyaw_limit) + "deg" +
          " travel_since_accept=" + format_double(odom_moved_since_accept_m) + "m" +
          " rate=" + format_double(running_correction_dyaw_rate_max_per_m_) + "deg/m" +
          " fitness=" + format_double(best.fitness) +
          " overlap=" + format_double(best.overlap) +
          " stationary=" + (stationary ? "1" : "0") +
          " stat_disp=" + format_double(stat_disp) +
          " stat_dyaw=" + format_double(stat_dyaw) +
          "：按实测漂移速率算不出这么大的偏差，判为错匹配，保持旧锚点" + seq_tag);
        return;
      }
    }

    // 行进中纠偏的「只落地旋转」模式（客户端 running_correction_mode == yaw_only）：
    // 候选已经过了全部原有门控，但只把它的**朝向**落到 map->odom 上，平移一律不落地。
    //
    // 为什么必须「绕机器人当前位置转」而不是「只改旋转分量」：map->odom 是刚性变换，
    // 光改旋转、保留原平移会让离 odom 原点 L 米的车移动 L·Δθ（本机 L 常到 90m，
    // 1° 就是 1.6m），那等于换个方式搬位置。所以新的平移由「机器人 map 坐标不变」
    // 反解出来：t_new = p_map − R(θ_new)·p_odom。
    //
    // 这样单票匹配再也搬不动车的位置（run1 那两次 1.48m/1.88m 直接归零），而直线段
    // 的航向兜底还在；平移要等停靠点静止、三票中位定稿时才落地。
    bool yaw_only_applied = false;
    std::string yaw_only_note;
    if (attempt_yaw_only && has_localization_) {
      const double old_yaw_rad = rotation_to_rpy(latest_map_t_odom_.rotation()).yaw_deg * kPi / 180.0;
      const double raw_dyaw_deg = attempt_dyaw_deg;
      const double max_dyaw_deg = std::max(0.0, running_correction_max_yaw_deg_);
      const double applied_dyaw_deg = std::clamp(raw_dyaw_deg, -max_dyaw_deg, max_dyaw_deg);

      // ---- 行进中专用质量门 ----
      // 原有的 max_fitness_score(2.0)/min_overlap_ratio(0.15) 是给停靠/全局用的宽阈值；
      // 行进中搬的是车头朝向，必须更严。实测 2026-11-14 两轮：被采纳的两条坏结果都是
      // fitness 全轮最差（1.56 / 1.51，其余 0.47~1.06）、overlap 最低（0.410 / 0.453，
      // 其余 0.535~0.740），各自把车头拧了 −1.70° / +0.52°。
      if (best.fitness > running_correction_max_fitness_ ||
        best.overlap < running_correction_min_overlap_)
      {
        publish_status(
          "BEVPlace++匹配未通过行进中质量门；bevplace_verifier reject running_quality "
          "id=" + std::to_string(best.candidate_id) +
          " fitness=" + format_double(best.fitness) +
          " max_fitness=" + format_double(running_correction_max_fitness_) +
          " overlap=" + format_double(best.overlap) +
          " min_overlap=" + format_double(running_correction_min_overlap_) +
          " dyaw_raw=" + format_double(raw_dyaw_deg) + "deg" +
          "：行进中是单票、移动中匹配，低重叠结果不落地" + seq_tag);
        return;
      }

      // ---- 符号一致性门 ----
      double yaw_prev_dyaw_deg = 0.0;
      bool yaw_confirmed = false;
      // 真实系统性漂移在相邻两次纠正之间应该同号、量级接近；实测同一轮里出现的
      // −0.16 / −1.70 / +0.25 / −0.37 这种来回翻的序列就是匹配噪声。要求上一份
      // 「过了质量门」的行进结果与本份一致才落地；第一份只记录、不落地（等下一票确认）。
      if (running_correction_require_consistent_yaw_ &&
        std::abs(applied_dyaw_deg) >= running_correction_yaw_consistency_min_deg_)
      {
        const std::int64_t now_ns = now().nanoseconds();
        const bool has_ref = has_last_running_dyaw_ &&
          (now_ns - last_running_dyaw_stamp_ns_) <=
          static_cast<std::int64_t>(running_correction_yaw_consistency_window_sec_ * 1e9);
        const bool same_sign = has_ref && (applied_dyaw_deg * last_running_dyaw_deg_ > 0.0);
        const bool close_enough = has_ref &&
          std::abs(applied_dyaw_deg - last_running_dyaw_deg_) <=
          running_correction_yaw_consistency_tol_deg_;
        // 无论是否落地，这份「过了质量门」的结果都作为下一次的参照。
        const double prev_dyaw = last_running_dyaw_deg_;
        yaw_prev_dyaw_deg = prev_dyaw;
        yaw_confirmed = same_sign && close_enough;
        last_running_dyaw_deg_ = applied_dyaw_deg;
        last_running_dyaw_stamp_ns_ = now_ns;
        has_last_running_dyaw_ = true;
        if (!same_sign || !close_enough) {
          std::ostringstream reason;
          reason << "BEVPlace++行进中角度修正缺少二次确认；"
                 << "bevplace_verifier reject running_yaw_no_consensus"
                 << " id=" << best.candidate_id
                 << " dyaw=" << format_double(applied_dyaw_deg) << "deg"
                 << " prev_dyaw=" << (has_ref ? format_double(prev_dyaw) + "deg" : "none")
                 << " tol=" << format_double(running_correction_yaw_consistency_tol_deg_) << "deg"
                 << " window=" << format_double(running_correction_yaw_consistency_window_sec_) << "s"
                 << "：单次匹配的 dyaw 不可信，等下一次同向且量级接近的确认再落地"
                 << seq_tag;
          publish_status(reason.str());
          return;
        }
      }

      const double new_yaw_rad = old_yaw_rad + applied_dyaw_deg * kPi / 180.0;

      // 机器人当前的 map 坐标（旧锚下）与 odom 坐标。
      const Eigen::Vector3f p_map = (latest_map_t_odom_ * odom_t_lidar).translation();
      const Eigen::Vector3f p_odom = odom_t_lidar.translation();
      const double c = std::cos(new_yaw_rad);
      const double s = std::sin(new_yaw_rad);
      const Eigen::Vector3f t_new(
        p_map.x() - static_cast<float>(c * p_odom.x() - s * p_odom.y()),
        p_map.y() - static_cast<float>(s * p_odom.x() + c * p_odom.y()),
        planar_map_odom_z_);

      Eigen::Affine3f yaw_only_tf = Eigen::Affine3f::Identity();
      yaw_only_tf.translation() = t_new;
      yaw_only_tf.linear() =
        Eigen::AngleAxisf(static_cast<float>(new_yaw_rad), Eigen::Vector3f::UnitZ()).toRotationMatrix();

      const Eigen::Vector2f withheld_xy =
        Eigen::Vector2f(
        (best.map_t_odom * odom_t_lidar).translation().head<2>() - p_map.head<2>());
      // 用本次结果替代原始匹配结果，后续发布全部按它走（口径统一）。
      best.map_t_odom = yaw_only_tf;
      best.map_t_lidar = best.map_t_odom * odom_t_lidar;
      best.yaw_correction_deg = raw_dyaw_deg;
      yaw_only_applied = true;
      yaw_only_note =
        " yaw_only=on dyaw_raw=" + format_double(raw_dyaw_deg) + "deg" +
        " dyaw_applied=" + format_double(applied_dyaw_deg) + "deg" +
        " xy_withheld=" + format_double(static_cast<double>(withheld_xy.norm())) + "m" +
        " yaw_confirmed=" + (yaw_confirmed ?
        ("prev=" + format_double(yaw_prev_dyaw_deg) + "deg") : "single");
    }

    if (cancelled()) return;
    // 结果中位数聚合（只改「取哪个值」，不动任何门限）。
    // 逐次采纳单样本时，「最终发出去的值」取决于这次凑巧过了几次门、最后过的是哪个，
    // 实测同一停靠点两次运行分别落在 +0.23° 和 +2.12°。这里换成：同一次停留内把前
    // result_median_window_ 个过门结果攒起来取分量中位（与到达顺序无关），攒满即冻结；
    // 车动过（odom 位移 > consistency_reset_odom_dist_m_）或人工重定位后开新窗口。
    // 注意累积放在一致性判定之前：consistency_pending 是「再等一次」不是拒绝，它的结果
    // 同样过了 fitness/overlap/跳变门，应该进窗口；否则一次停靠的重试预算（4 次）扣掉
    // 两次 pending 后攒不满 3 个样本，冻结永远不触发。
    std::string aggregate_note;
    bool high_confidence_first_vote_applied = false;
    // yaw_only 的单样本平移是「绕车反解」出来的，不同样本的平移分量天然不可比
    // （同样的 p_map 配不同 θ 会给出相差 L·Δθ 的平移），取中位没有意义，直接跳过；
    // 反正行进中 odom 一动窗口就会被重置，本来也攒不满。
    if (!yaw_only_applied && enable_result_median_filter_ && result_median_window_ > 1) {
      const bool aggregate_new_stop =
        !has_localization_ ||
        (consistency_reset_odom_dist_m_ > 0.0 &&
        odom_moved_since_accept_m > consistency_reset_odom_dist_m_);
      if (aggregate_new_stop) {
        reset_aggregate_window();
      }
      if (!aggregate_finalized_) {
        const auto best_rpy = rotation_to_rpy(best.map_t_odom.rotation());
        aggregate_window_.emplace_back(
          best.map_t_odom.translation().x(),
          best.map_t_odom.translation().y(),
          static_cast<float>(best_rpy.yaw_deg * kPi / 180.0));
        // 未定稿时窗口按「最近 K 个」滑动：某一次候选偏了，后面的样本能把它挤出去；
        // 否则 1|1|1 互相分不开的窗口永远等不到定稿。
        while (static_cast<int>(aggregate_window_.size()) > result_median_window_) {
          aggregate_window_.erase(aggregate_window_.begin());
        }
        aggregate_frozen_ = static_cast<int>(aggregate_window_.size()) >= result_median_window_;
        if (enable_result_consensus_ && result_consensus_min_samples_ > 1) {
          select_aggregate_cluster();
        } else {
          aggregate_cluster_.clear();
          aggregate_finalized_ = aggregate_frozen_;
        }
        // 高置信首票直接定稿：仅第 1 个样本，且 fitness/overlap 均达到阈值时生效；
        // 门控（跳变/重叠/fitness/一致性）在此前都已通过，这里只跳过“凑第二票”。
        if (!aggregate_finalized_ &&
          enable_high_confidence_first_vote_finalize_ &&
          aggregate_window_.size() == 1 &&
          std::isfinite(best.fitness) &&
          best.fitness <= high_confidence_first_vote_max_fitness_ &&
          best.overlap >= high_confidence_first_vote_min_overlap_)
        {
          aggregate_finalized_ = true;
          high_confidence_first_vote_applied = true;
        }
      }
      aggregate_note = " agg=" + std::to_string(aggregate_window_.size()) + "/" +
        std::to_string(result_median_window_) +
        ((aggregate_frozen_ || aggregate_finalized_) ? " agg_frozen" : " agg_filling") +
        " agg_inliers=" + std::to_string(aggregate_cluster_.size()) +
        (aggregate_finalized_ ? " agg_finalized" : " agg_pending") +
        (high_confidence_first_vote_applied ? " agg_high_confidence_single" : "");
    }

    // 一致性过滤：连续 consistency_min_samples_ 次通过门控、且 map_t_odom 平移散布
    // <= consistency_max_spread_m_ 才算稳定，才更新发布值。首次定位(has_localization_ 为假)
    // 直接通过，保证冷启动立即出车；之后用一致性门槛抑制静止时逐次抖动。
    // 窗口失效判定：一致性窗口是「同一次停留」里连攒 N 次结果的散布。车一旦动起来
    // （reloc 节点在运动期直接跳过尝试），窗口就不再刷新，里面全是运动前的旧解；等车
    // 停下再匹配，即使结果是准的，也会因为和旧解差一米被判 consistency_reject——
    // 实测运动后连续 4 次被拒、第 5 次才接受。这里用 odom 位移兜底：位移超过阈值就
    // 说明窗口已失效，清空并按新结果重新锚定（等同冷启动），跳变门/overlap 门仍生效。
    bool reset_consistency_by_odom = false;
    if (!yaw_only_applied && enable_consistency_filter_ && has_localization_ &&
      consistency_reset_odom_dist_m_ > 0.0 && has_consistency_odom_ref_)
    {
      if (odom_moved_since_accept_m > consistency_reset_odom_dist_m_) {
        reset_consistency_by_odom = true;
        consistency_history_.clear();
        publish_status(
          "bevplace_verifier consistency_reset_odom_moved odom_delta=" +
          format_double(odom_moved_since_accept_m) +
          "m limit=" + format_double(consistency_reset_odom_dist_m_) +
          "m：窗口里是运动前的旧解，已清空；本次结果作为新窗口第 1 票，先锚定发布");
      }
    }
    // 高置信首票已经跳过中位/一致性多票等待；这里也把它作为新一致性窗口的第 1 票
    // 直接允许发布（否则若距上次采纳 odom 位移未超过 0.5m，会被 consistency_pending
    // 卡住、所谓“首票直接定稿”实际不生效）。后续样本仍从它开始重新累积。
    if (high_confidence_first_vote_applied) {
      reset_consistency_by_odom = true;
      consistency_history_.clear();
      publish_status(
        "bevplace_verifier high_confidence_first_vote_finalized fitness=" +
        format_double(best.fitness) + " overlap=" + format_double(best.overlap) +
        "：高置信首票直接定稿，跳过第二票/一致性等待" + seq_tag);
    }

    // yaw_only 窗口同样不可比（平移是绕车反解的），直接跳过；不 skip 会让它卡在
    // consistency_pending 上永远等不到 3 个样本。
    if (!yaw_only_applied && enable_consistency_filter_ && has_localization_)
    {
      consistency_history_.emplace_back(
        best.map_t_odom.translation().x(), best.map_t_odom.translation().y());
      if (static_cast<int>(consistency_history_.size()) > consistency_min_samples_) {
        consistency_history_.erase(consistency_history_.begin());
      }
      if (static_cast<int>(consistency_history_.size()) < consistency_min_samples_) {
        if (!reset_consistency_by_odom) {
          publish_status(
            "BEVPlace++匹配成功：small_gicp 验证通过；bevplace_verifier consistency_pending "
            "samples=" + std::to_string(consistency_history_.size()) + "/" +
            std::to_string(consistency_min_samples_) + "，暂保持旧定位" + seq_tag);
          return;
        }
        // reset 这一次也计票：本次结果已经作为新窗口第 1 票，允许先发布锚点，
        // 后续样本继续往窗口里攒；否则每次大位移重置都会白丢一票。
      }
      Eigen::Vector2f centroid = Eigen::Vector2f::Zero();
      for (const auto & p : consistency_history_) {
        centroid += p;
      }
      centroid /= static_cast<float>(consistency_history_.size());
      double max_spread = 0.0;
      for (const auto & p : consistency_history_) {
        max_spread = std::max(max_spread, static_cast<double>((p - centroid).norm()));
      }
      if (max_spread > consistency_max_spread_m_) {
        publish_status(
          "BEVPlace++匹配失败：连续结果不一致；bevplace_verifier consistency_reject "
          "spread=" + format_double(max_spread) + " limit=" +
          format_double(consistency_max_spread_m_) + "，保持旧定位" + seq_tag);
        return;
      }
    }

    // 发布值是本次停留内已过门结果的中位（窗口在上面的聚合块里已累积并冻结）。
    // yaw_only 走单样本（上面没往窗口里放样本，取中位只会把旧窗口的平移拿回来）。
    const auto accepted_anchor =
      (!yaw_only_applied && enable_result_median_filter_ && result_median_window_ > 1) ?
      aggregate_median_pose(best.map_t_odom) : best.map_t_odom;
    if (!accepted_anchor.matrix().allFinite()) {
      publish_status("bevplace_verifier reject invalid_anchor" + seq_tag);
      return;
    }
    std::unique_lock<std::mutex> anchor_lock(anchor_mutex_);
    if (cancelled()) return;
    latest_map_t_odom_ = accepted_anchor;
    latest_map_odom_stamp_ = candidate_stamp;
    last_accept_time_ = now();
    has_localization_ = true;
    // 完整修正（停靠纠偏 accept 等）后位姿已准确：之前累积的黄线横向 offset 直接清零，
    // 不回放、不还给定位。yaw-only 的行进中纠偏不动横向 offset。
    if (!yaw_only_applied) {
      reset_yellow_lat_offset();
    }
    publish_prior_anchor();
    anchor_lock.unlock();
    // 记下本次采纳时的 odom 位置，作为「一致性窗口是否还是同一次停留」的参照。
    last_consistency_odom_xy_ = odom_t_lidar.translation().head<2>();
    has_consistency_odom_ref_ = true;

    log_drift_diagnostic(odom_t_lidar.translation().head<2>());

    // BEVPlace/small_gicp 只给出一次全局种子；后续 map->odom 由 LOCAL_TRACKING 单独维护。
    Eigen::Affine3f odom_t_base;
    if (publish_localization_seed_) {
      if (!lookup_odom_to_lidar(base_frame_, source_stamp, odom_t_base)) {
        publish_status(
          "BEVPlace++匹配失败：无法生成局部跟踪种子；bevplace_verifier reject seed_missing_odom_base" +
          seq_tag);
        has_localization_ = false;
        return;
      }
      publish_localization_seed(best.map_t_odom * odom_t_base, source_stamp);
    }
    if (publish_debug_clouds_) {
      publish_cloud(local_submap_pub_, source, lidar_frame_, source_stamp);
      publish_cloud(target_submap_pub_, best.target, map_frame_, candidate_stamp);
      publish_cloud(aligned_submap_pub_, best.aligned, map_frame_, candidate_stamp);
    }

    std::ostringstream status;
    status << "BEVPlace++匹配成功：small_gicp 验证通过；"
           << "bevplace_verifier accept rank=" << best.rank
           << " candidate_id=" << best.candidate_id
           << " backend=" << registration_backend_
           << " fitness=" << best.fitness
           << " overlap=" << best.overlap
           << " overlap_st=" << best.overlap_source_to_target
           << " overlap_ts=" << best.overlap_target_to_source
           << " yaw_corr=" << best.yaw_correction_deg
           // 评分离散掉的 z 差（发布位姿 z − 候选关键帧 z）。值很大而 fitness 仍很好，
           // 说明这次是"x/y/yaw 对上了、库里的高度对不上"的正常情况。
           << " z_fix=" << best.scoring_z_offset_m
           // 次优候选的 id/fitness/相距多少米：用于事后判断「这次是靠实力赢的，还是候选
           // 分不开只是运气好」。冠军明显领先（fitness 低得多）时这个数会很大。
           << " runner_id=" << (runner_up.converged ? runner_up.candidate_id : 0U)
           << " runner_fitness=" << (runner_up.converged ? runner_up.fitness : -1.0)
           << " runner_sep=" << (runner_up.converged ?
      static_cast<double>(
        (best.map_t_lidar.translation() - runner_up.map_t_lidar.translation()).head<2>().norm()) :
      -1.0)
           << " map_odom_xyzyaw=[" << best.map_t_odom.translation().x() << ','
           << best.map_t_odom.translation().y() << ','
           << best.map_t_odom.translation().z() << ','
           << rotation_to_rpy(best.map_t_odom.rotation()).yaw_deg << ']'
           << " published=" << (publish_map_to_odom_ ? "true" : "false");
    // 本次采纳后真正发布出去的锚点，与上面的 map_odom_xyzyaw（最新单样本）可能不同：
    // 中位数聚合窗口未满或已冻结时，发布值取窗口分量中位。
    status << " pub_xyzyaw=[" << latest_map_t_odom_.translation().x() << ','
           << latest_map_t_odom_.translation().y() << ','
           << latest_map_t_odom_.translation().z() << ','
           << rotation_to_rpy(latest_map_t_odom_.rotation()).yaw_deg << ']'
           << aggregate_note
           << yaw_only_note;
    status << " seed_published=" << (publish_localization_seed_ ? "true" : "false");
    // 回执带上「这是第几次尝试」，客户端据此判断回执是否还属于它在等的那一次。
    status << seq_tag;
    publish_status(status.str());
  }

  // 方案4：每次 accept 打一行漂移诊断（只记日志，不参与任何门控、不影响发布）。
  // 读法示例：
  //   bevplace_verifier drift since_last=9.4m dyaw_last=+0.42deg rate_last=+0.045deg/m
  //     since_first=42.1m dyaw_first=+2.16deg rate_first=+0.051deg/m
  //   - rate_last 每段都近似同一个数、同号 → 系统性陀螺零偏（→ 方案1 直接减零偏）。
  //   - rate_last 只在某几段突然变大、或随距离越来越大 → scan matching 自己漂（→ 方案2/3）。
  //   - dyaw_last≈0 且 rate≈0 → 这段定位是稳的，越走越歪不是定位造成的。
  void log_drift_diagnostic(const Eigen::Vector2f & odom_xy)
  {
    const double yaw_rad =
      rotation_to_rpy(latest_map_t_odom_.rotation()).yaw_deg * kPi / 180.0;
    std::ostringstream out;
    out << "bevplace_verifier drift";
    if (has_last_drift_ref_) {
      const double since_m = static_cast<double>((odom_xy - last_drift_odom_xy_).norm());
      const double dyaw_last =
        std::remainder(yaw_rad - last_drift_yaw_rad_, 2.0 * kPi);
      out << " since_last=" << format_double(since_m) << "m"
          << " dyaw_last=" << format_double(rad_to_deg(dyaw_last)) << "deg";
      if (since_m > 0.5) {
        out << " rate_last=" << format_double(rad_to_deg(dyaw_last) / since_m) << "deg/m";
      } else {
        out << " rate_last=na";
      }
    } else {
      out << " since_last=0.0m dyaw_last=0.0deg rate_last=na";
    }
    if (has_first_drift_ref_) {
      const double since_first_m =
        static_cast<double>((odom_xy - first_drift_odom_xy_).norm());
      const double dyaw_first =
        std::remainder(yaw_rad - first_drift_yaw_rad_, 2.0 * kPi);
      out << " since_first=" << format_double(since_first_m) << "m"
          << " dyaw_first=" << format_double(rad_to_deg(dyaw_first)) << "deg";
      if (since_first_m > 0.5) {
        out << " rate_first=" << format_double(rad_to_deg(dyaw_first) / since_first_m) << "deg/m";
      } else {
        out << " rate_first=na";
      }
    } else {
      out << " since_first=0.0m dyaw_first=0.0deg rate_first=na(baseline)";
    }
    // 同时把最近一次 accept 的 map->odom 的 yaw 绝对值打出来，方便横向对比多次运行。
    out << " map_odom_yaw=" << format_double(rad_to_deg(yaw_rad)) << "deg";

    first_drift_odom_xy_ = has_first_drift_ref_ ? first_drift_odom_xy_ : odom_xy;
    first_drift_yaw_rad_ = has_first_drift_ref_ ? first_drift_yaw_rad_ : yaw_rad;
    has_first_drift_ref_ = true;
    last_drift_odom_xy_ = odom_xy;
    last_drift_yaw_rad_ = yaw_rad;
    has_last_drift_ref_ = true;

    RCLCPP_INFO(get_logger(), "%s", out.str().c_str());
  }

  void check_candidate_sync_timeout()
  {
    std::int64_t candidate_stamp_ns = 0;
    bool timed_out = false;
    {
      std::lock_guard<std::mutex> lock(candidate_metadata_mutex_);
      if (pending_candidates_ && pending_candidates_started_ns_ > 0) {
        const double wait_sec = static_cast<double>(
          now().nanoseconds() - pending_candidates_started_ns_) / 1e9;
        if (wait_sec >= candidate_sync_timeout_sec_) {
          candidate_stamp_ns = rclcpp::Time(pending_candidates_->header.stamp).nanoseconds();
          pending_candidates_.reset();
          pending_candidates_started_ns_ = 0;
          timed_out = true;
        }
      }
    }
    if (timed_out) {
      publish_status(
        "BEVPlace++匹配失败：等待同时间戳源点云或候选 ID 超时；"
        "bevplace_verifier reject source_candidate_sync_timeout stamp=" +
        std::to_string(candidate_stamp_ns));
    }
  }

  // odom 轨迹小历史：只用于「车是不是真的停着」。点云 10Hz，记最近 10s。
  void record_odom_sample(const rclcpp::Time & stamp, const Eigen::Affine3f & odom_t_lidar)
  {
    if (!stationary_bypass_enable_) {
      return;
    }
    const Eigen::Vector3f t = odom_t_lidar.translation();
    OdomSample s;
    s.stamp = stamp;
    s.xy = t.head<2>();
    s.yaw_deg = rotation_to_rpy(odom_t_lidar.rotation()).yaw_deg;
    std::lock_guard<std::mutex> lock(odom_history_mutex_);
    if (!odom_history_.empty() && s.stamp < odom_history_.back().stamp) {
      return;                              // 乱序/重复戳，丢掉
    }
    odom_history_.push_back(s);
    while (!odom_history_.empty() &&
      (s.stamp - odom_history_.front().stamp).seconds() > 10.0)
    {
      odom_history_.pop_front();
    }
  }

  // 最近 stationary_window_sec 内 odom 平移和转角都很小 = 真的停着。
  // 必须同时看转角：原地转向时平移≈0，只看平移会把它误判成静止。
  bool is_stationary(double & disp_m, double & dyaw_deg)
  {
    disp_m = 0.0;
    dyaw_deg = 0.0;
    std::lock_guard<std::mutex> lock(odom_history_mutex_);
    if (odom_history_.size() < 5) {
      return false;
    }
    const OdomSample & nw = odom_history_.back();
    for (auto it = odom_history_.rbegin(); it != odom_history_.rend(); ++it) {
      if ((nw.stamp - it->stamp).seconds() < stationary_window_sec_) {
        continue;
      }
      disp_m = static_cast<double>((nw.xy - it->xy).norm());
      dyaw_deg = std::abs(std::remainder(nw.yaw_deg - it->yaw_deg, 360.0));
      return disp_m <= stationary_max_disp_m_ && dyaw_deg <= stationary_max_yaw_deg_;
    }
    return false;                          // 历史还不够长，不敢判静止
  }

  bool lookup_odom_to_lidar(
    const std::string & source_frame,
    const rclcpp::Time & stamp,
    Eigen::Affine3f & odom_t_lidar)
  {
    try {
      auto tf = tf_buffer_.lookupTransform(
        odom_frame_, source_frame, stamp,
        rclcpp::Duration::from_seconds(tf_lookup_timeout_sec_));
      odom_t_lidar = transform_from_tf(tf);
      return true;
    } catch (const tf2::TransformException & first_error) {
      if (!use_latest_tf_on_extrapolation_) {
        publish_status("bevplace_verifier reject waiting_tf " + std::string(first_error.what()));
        return false;
      }
      try {
        auto tf = tf_buffer_.lookupTransform(
          odom_frame_, source_frame, rclcpp::Time(0, 0, RCL_ROS_TIME),
          rclcpp::Duration::from_seconds(tf_lookup_timeout_sec_));
        odom_t_lidar = transform_from_tf(tf);
        // 「最新 TF」配的不是这次点云对应的时刻：点云内容与 odom 时刻错位，跳变门和
        // map->odom 都会被打偏。修好点云 stamp 域（raw_rslidar_to_ros_cloud 的 restamp）
        // 之后这条路不该再走；真走了就明确报出来，不要静默降级。
        ++latest_tf_fallback_count_;
        if (latest_tf_fallback_count_ == 1 || latest_tf_fallback_count_ % 20 == 0) {
          publish_status(
            "warn bevplace_verifier 源点云按 stamp 查不到 odom TF，已回退用最新 TF"
            "（本次 odom 与点云时刻错位，精度不可保证）：" + std::string(first_error.what()) +
            "；累计回退=" + std::to_string(latest_tf_fallback_count_));
        }
        return true;
      } catch (const tf2::TransformException & second_error) {
        publish_status("bevplace_verifier reject waiting_tf " + std::string(second_error.what()));
        return false;
      }
    }
  }

  Cloud::Ptr crop_global_map(const Eigen::Vector3f & center, const double radius) const
  {
    auto output = std::make_shared<Cloud>();
    Point search;
    search.x = center.x();
    search.y = center.y();
    search.z = center.z();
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

  Cloud::Ptr prepare_source(const Cloud::Ptr & source) const
  {
    // Python 发布前已按下列同一组参数完成过滤和 VoxelGrid，避免网络前后重复体素化。
    if (source_cloud_preprocessed_) {
      return source;
    }
    auto filtered = filter_source_cloud(
      source,
      enable_registration_range_filter_,
      registration_min_range_m_,
      registration_max_range_m_,
      enable_registration_z_filter_,
      registration_min_z_m_,
      registration_max_z_m_);
    return voxel_downsample(filtered, registration_voxel_leaf_size_);
  }

  RegistrationAttempt run_registration_with_yaw_search(
    const int rank,
    const std::uint32_t candidate_id,
    const Eigen::Affine3f & initial_map_t_lidar,
    const Cloud::Ptr & source,
    const Cloud::Ptr & target,
    const Eigen::Affine3f & odom_t_lidar,
    const bool yaw_only = false) const
  {
    std::vector<double> yaw_offsets{0.0};
    if (use_candidate_keyframe_target_ && enable_keyframe_yaw_search_) {
      for (int step = 1; step <= keyframe_yaw_search_steps_; ++step) {
        const double offset = keyframe_yaw_search_step_deg_ * static_cast<double>(step);
        if (offset >= 180.0 - 1e-6) {
          yaw_offsets.push_back(180.0);
          break;
        }
        yaw_offsets.push_back(offset);
        yaw_offsets.push_back(-offset);
      }
    }

    // 平移搜索：在候选(RANSAC 修正后)位姿周围 x/y 各 ±range 内按 step 铺网格。
    // 走廊退化时 GICP 沿走廊方向无约束、容易滑到错误局部极小，加粗网格能跳出该极小；
    // 但代价是乘法级放大(网格数 × yaw 数 × 候选数)，默认用小网格(±0.5m@0.5m = 3×3)。
    std::vector<Eigen::Vector2f> translation_offsets;
    translation_offsets.emplace_back(0.0f, 0.0f);
    if (use_candidate_keyframe_target_ && enable_keyframe_translation_search_) {
      const int steps_per_side = static_cast<int>(
        std::round(keyframe_translation_search_range_m_ / keyframe_translation_search_step_m_));
      for (int ix = -steps_per_side; ix <= steps_per_side; ++ix) {
        for (int iy = -steps_per_side; iy <= steps_per_side; ++iy) {
          if (ix == 0 && iy == 0) {
            continue;
          }
          translation_offsets.emplace_back(
            static_cast<float>(ix * keyframe_translation_search_step_m_),
            static_cast<float>(iy * keyframe_translation_search_step_m_));
        }
      }
    }

    RegistrationAttempt best_valid;
    RegistrationAttempt best_failed;
    bool has_valid = false;
    bool has_failed = false;
    for (const auto & translation_offset : translation_offsets) {
      for (const double yaw_offset_deg : yaw_offsets) {
        Eigen::Affine3f hypothesis = initial_map_t_lidar;
        // 平移偏移加在 map 系 x/y（候选位姿所在平面），yaw 旋转仍绕该点，保持与纯 yaw 搜索一致。
        hypothesis.translation().x() += translation_offset.x();
        hypothesis.translation().y() += translation_offset.y();
        const Eigen::Matrix3f yaw_delta = Eigen::AngleAxisf(
          static_cast<float>(yaw_offset_deg * kPi / 180.0), Eigen::Vector3f::UnitZ()).toRotationMatrix();
        hypothesis.linear() = yaw_delta * initial_map_t_lidar.linear();

        auto attempt = run_registration(rank, hypothesis, source, target, odom_t_lidar, yaw_only);
        attempt.candidate_id = candidate_id;
        double jump_xy_m = 0.0;
        double jump_yaw_deg = 0.0;
        const auto reasons = evaluate_attempt(attempt, jump_xy_m, jump_yaw_deg);
        if (reasons.empty()) {
          if (!has_valid || attempt_quality(attempt) > attempt_quality(best_valid)) {
            best_valid = std::move(attempt);
            has_valid = true;
          }
        } else if (!has_failed || attempt_quality(attempt) > attempt_quality(best_failed)) {
          best_failed = std::move(attempt);
          has_failed = true;
        }
      }
    }
    return has_valid ? best_valid : best_failed;
  }

  RegistrationAttempt run_registration(
    const int rank,
    const Eigen::Affine3f & initial_map_t_lidar,
    const Cloud::Ptr & source,
    const Cloud::Ptr & target,
    const Eigen::Affine3f & odom_t_lidar,
    const bool yaw_only = false) const
  {
    (void)yaw_only;
    if (registration_backend_ == "ndt") {
      pcl::NormalDistributionsTransform<Point, Point> ndt;
      ndt.setInputSource(source);
      ndt.setInputTarget(target);
      ndt.setMaximumIterations(gicp_max_iterations_);
      ndt.setMaxCorrespondenceDistance(gicp_max_correspondence_distance_);
      ndt.setTransformationEpsilon(gicp_transformation_epsilon_);
      ndt.setResolution(ndt_resolution_);
      ndt.setStepSize(ndt_step_size_);
      return run_single_registration(rank, initial_map_t_lidar, source, target, odom_t_lidar, ndt);
    }

    small_gicp::RegistrationPCL<Point, Point> gicp;
    gicp.setInputSource(source);
    gicp.setInputTarget(target);
    gicp.setRegistrationType("GICP");
    gicp.setMaximumIterations(gicp_max_iterations_);
    gicp.setMaxCorrespondenceDistance(gicp_max_correspondence_distance_);
    gicp.setTransformationEpsilon(gicp_transformation_epsilon_);
    gicp.setEuclideanFitnessEpsilon(gicp_euclidean_fitness_epsilon_);
    gicp.setRotationEpsilon(small_gicp_rotation_epsilon_);
    gicp.setNumThreads(resolved_registration_threads());
    gicp.setCorrespondenceRandomness(small_gicp_correspondence_randomness_);
    gicp.setVerbosity(false);
    return run_single_registration(rank, initial_map_t_lidar, source, target, odom_t_lidar, gicp);
  }

  template<typename RegistrationT>
  RegistrationAttempt run_single_registration(
    const int rank,
    const Eigen::Affine3f & initial_map_t_lidar,
    const Cloud::Ptr & source,
    const Cloud::Ptr & target,
    const Eigen::Affine3f & odom_t_lidar,
    RegistrationT & registration) const
  {
    RegistrationAttempt attempt;
    attempt.rank = rank;
    attempt.initial_map_t_lidar = initial_map_t_lidar;
    attempt.odom_t_lidar = odom_t_lidar;
    attempt.aligned.reset(new Cloud);
    registration.align(*attempt.aligned, initial_map_t_lidar.matrix());
    attempt.converged = registration.hasConverged();
    attempt.map_t_lidar.matrix() = registration.getFinalTransformation();

    if (constrain_registration_to_ground_vehicle_) {
      const auto raw_map_t_odom = attempt.map_t_lidar * odom_t_lidar.inverse();
      const auto planar_map_t_odom = planarize_map_to_odom(raw_map_t_odom);
      attempt.map_t_lidar = planar_map_t_odom * odom_t_lidar;
    }

    // 评分点云：x/y/yaw 用配准结果，z 用候选关键帧的 z。
    // 不改这一步的话，aligned 点云的 z 来自「平面 map->odom × 当前 odom」（即 odom 的绝对
    // 高度），而 target 用 manifest 里关键帧的高度。库里的关键帧高度自带建图漂移（本 session
    // y 跨度 2.3 m），两者差 δ 会整块计进 fitness：min(d²,4) 恒等于 4、overlap 直接掉到 0，
    // 于是 x/y/yaw 完全正确的候选也会被判死——这正是"同一地点、换个关键帧就找不到定位"的机制。
    // 而发布出去的 map->odom 本来就用 planar_map_odom_z_ 把 z 丢掉了，判定口径必须和发布口径
    // 一致（只看 x/y/yaw）。把 z 钉到候选的高度后，δ 在数学上根本不进 fitness，是结构性保证，
    // 不是靠门限调参碰运气。
    if (use_candidate_keyframe_target_) {
      attempt.scoring_z_offset_m =
        static_cast<double>(attempt.map_t_lidar.translation().z()) -
        static_cast<double>(initial_map_t_lidar.translation().z());
      auto scoring_map_t_lidar = attempt.map_t_lidar;
      scoring_map_t_lidar.translation().z() = initial_map_t_lidar.translation().z();
      attempt.aligned = transform_cloud(source, scoring_map_t_lidar);
    } else if (constrain_registration_to_ground_vehicle_) {
      attempt.aligned = transform_cloud(source, attempt.map_t_lidar);
    }

    attempt.map_t_odom = publish_planar_map_to_odom_ ?
      planarize_map_to_odom(attempt.map_t_lidar * odom_t_lidar.inverse()) :
      attempt.map_t_lidar * odom_t_lidar.inverse();
    attempt.fitness = nearest_mean_squared_distance(attempt.aligned, target, fitness_score_max_range_);
    attempt.overlap_source_to_target = nearest_overlap_ratio(attempt.aligned, target, overlap_distance_m_);
    attempt.overlap_target_to_source = nearest_overlap_ratio(target, attempt.aligned, overlap_distance_m_);
    attempt.overlap = std::min(attempt.overlap_source_to_target, attempt.overlap_target_to_source);
    attempt.yaw_correction_deg = normalize_degrees(
      rotation_to_rpy(attempt.map_t_lidar.rotation()).yaw_deg -
      rotation_to_rpy(initial_map_t_lidar.rotation()).yaw_deg);
    return attempt;
  }

  std::vector<std::string> evaluate_attempt(
    const RegistrationAttempt & attempt,
    double & jump_xy_m,
    double & jump_yaw_deg,
    bool yaw_only_attempt = false) const
  {
    std::vector<std::string> reasons;
    if (!attempt.converged) {
      reasons.push_back("not_converged");
    }
    // 冷启动时没有「当前定位」当参照，跳变门不参与判定，fitness 是唯一的质量证据，
    // 所以用更紧的 max_fitness_score_cold_start_（默认 1.0）；已定位后仍用
    // max_fitness_score_（默认 2.0），此时防错定位主要由跳变门 + 一致性过滤负责。
    const double fitness_limit =
      (!has_localization_ && max_fitness_score_cold_start_ > 0.0) ?
      max_fitness_score_cold_start_ : max_fitness_score_;
    if (!std::isfinite(attempt.fitness) || attempt.fitness > fitness_limit) {
      reasons.push_back("fitness>" + format_double(fitness_limit));
    }
    if (attempt.overlap < min_overlap_ratio_) {
      reasons.push_back("overlap");
    }
    if (std::abs(attempt.yaw_correction_deg) > max_yaw_correction_deg_) {
      reasons.push_back("yaw_correction");
    }
    const auto map_odom_rpy = rotation_to_rpy(attempt.map_t_odom.rotation());
    if (std::abs(map_odom_rpy.roll_deg) > max_map_odom_roll_pitch_deg_ ||
      std::abs(map_odom_rpy.pitch_deg) > max_map_odom_roll_pitch_deg_)
    {
      reasons.push_back("map_odom_roll_pitch");
    }
    if (has_localization_) {
      // 量机器人实际位置/朝向修正：候选把 lidar 放在 map_t_lidar，当前定位+odom 把 lidar
      // 放在 latest_map_t_odom_ * odom_t_lidar，两者差值才是机器人真实要跳的距离/角度。
      // 原量法 latest_map_t_odom_⁻¹ * map_t_odom 是在 odom 原点算 map→odom 变换差，
      // 有 yaw 修正时会被「到原点距离」的杠杆臂放大，报出的跳变远大于机器人真实位移。
      const Eigen::Affine3f predicted_map_t_lidar = latest_map_t_odom_ * attempt.odom_t_lidar;
      jump_xy_m =
        (attempt.map_t_lidar.translation() - predicted_map_t_lidar.translation()).head<2>().norm();
      jump_yaw_deg = rotation_to_rpy(
        attempt.map_t_lidar.rotation() * predicted_map_t_lidar.rotation().transpose()).yaw_deg;
      // 跳变门默认始终生效：参照是「当前 RViz 显示的机器人位置」= 当前发布的 latest_map_t_odom_
      // × 本次配准时的 odom_t_lidar（轮速实时桥接），候选与参照的差值超限即拒、不超即采纳。
      // enable_stale_recovery（默认 false）开启后，锚点超过 stale_recovery_timeout_sec 秒没刷新
      // 才跳过跳变门做丢失恢复；环境有多簇歧义时不要开，否则会在错误簇之间来回跳。
      const bool stale_recovery = enable_stale_recovery_ &&
        (now() - last_accept_time_) > rclcpp::Duration::from_seconds(stale_recovery_timeout_sec_);
      if (!stale_recovery) {
        // 超龄尝试贴不同标签：点云积压超过 stale_attempt_age_sec_ 秒时，跳变更可能是
        // 「odom 时刻与点云内容时刻错位」而不是匹配错了（现场实测：轮速 odom 本身准确，
        // 但按 stamp 查到的是过时 odom，跳变量恰好等于积压期间车走过的距离）。
        // 只换标签、不放宽门限：锚点该不该更新依旧由跳变门决定。
        const double age_sec = attempt_data_age_sec();
        const bool stale_attempt = enable_stale_attempt_label_ &&
          std::isfinite(age_sec) && age_sec > stale_attempt_age_sec_;
        // yaw_only 尝试的位置跳变不参与判定（见 running_correction_skip_position_jump_gate
        // 的说明）：它的落地方式本来就是「绕车当前位置转」，位置不会被搬走，而长力臂下
        // 几度的航向差就能把这张门撑爆。jump_xy_m 仍照常算出来、照样打进 reject/日志里，
        // 只是不据此拒绝。
        const bool skip_xy_gate = yaw_only_attempt && running_correction_skip_position_jump_gate_;
        if (!skip_xy_gate && jump_xy_m > max_map_odom_jump_m_) {
          reasons.push_back(stale_attempt ? "stale_odom_tag" : "map_odom_jump");
        }
        if (std::abs(jump_yaw_deg) > max_map_odom_jump_yaw_deg_) {
          reasons.push_back(stale_attempt ? "stale_odom_tag_yaw" : "map_odom_yaw_jump");
        }
        // 大平移品质门（见 large_correction_gate_jump_m 的参数说明）：跳得越远，匹配质量
        // 要求越高。只对「全量落地」有效；yaw_only 的位置不落地、不据此拒绝。
        if (!yaw_only_attempt && large_correction_gate_jump_m_ > 0.0 &&
          jump_xy_m > large_correction_gate_jump_m_ &&
          (!std::isfinite(attempt.fitness) ||
           attempt.fitness > large_correction_max_fitness_ ||
           attempt.overlap < large_correction_min_overlap_))
        {
          std::ostringstream note;
          note << "large_jump_quality(jump=" << format_double(jump_xy_m) << "m"
               << " fitness=" << format_double(attempt.fitness)
               << "<=" << format_double(large_correction_max_fitness_)
               << " overlap=" << format_double(attempt.overlap)
               << ">=" << format_double(large_correction_min_overlap_) << ")";
          reasons.push_back(note.str());
        }
      }
    }
    return reasons;
  }

  // 大平移“多票一致”放行（见 large_jump_consensus_tol_m 的参数说明）。
  // 只在本次尝试“除 large_jump_quality 外全部通过”时参与：把匹配算出的机器人位置记进窗口，
  // 若窗口内**其它消息**（不同点云）里有 >= min_votes-1 个样本与本次位置相差 <= tol 且
  // 各自 fitness <= max_fitness，就删掉品质门原因、放行；后续一致性/中位定稿照常做多票确认。
  void try_large_jump_consensus(
    const RegistrationAttempt & attempt, const rclcpp::Time & msg_stamp,
    std::vector<std::string> & reasons)
  {
    if (large_jump_consensus_min_votes_ <= 1) return;
    auto it = std::find_if(reasons.begin(), reasons.end(), [](const std::string & r) {
        return r.rfind("large_jump_quality(", 0) == 0;
      });
    if (it == reasons.end()) return;
    if (reasons.size() != 1) return;   // 还有别的拒绝原因 → 不参与
    const Eigen::Vector2f pos = attempt.map_t_lidar.translation().head<2>();
    const auto now_t = now();
    while (!large_jump_samples_.empty() &&
      (now_t - large_jump_samples_.front().record_time).seconds() >
      large_jump_consensus_window_sec_)
    {
      large_jump_samples_.pop_front();
    }
    int votes = 1;   // 本次
    for (const auto & sample : large_jump_samples_) {
      if (std::abs((msg_stamp - sample.msg_stamp).seconds()) < 1e-3) continue;  // 同一条消息
      if (sample.fitness > large_jump_consensus_max_fitness_) continue;
      if ((sample.pos - pos).norm() <= static_cast<float>(large_jump_consensus_tol_m_)) ++votes;
    }
    bool recorded = false;
    for (const auto & sample : large_jump_samples_) {
      if (std::abs((msg_stamp - sample.msg_stamp).seconds()) < 1e-3) { recorded = true; break; }
    }
    if (!recorded) {
      large_jump_samples_.push_back({pos, attempt.fitness, now_t, msg_stamp});
    }
    if (votes < large_jump_consensus_min_votes_) return;
    RCLCPP_INFO(get_logger(),
      "大平移多票一致放行: votes=%d/%d tol=%.2fm pos=(%.2f,%.2f) fitness=%.2f",
      votes, large_jump_consensus_min_votes_, large_jump_consensus_tol_m_,
      pos.x(), pos.y(), attempt.fitness);
    reasons.erase(it);
  }

  // 本次尝试的点云数据「有多旧」：源点云 stamp（bevplace 侧用该帧自己的 stamp）到现在的秒数。
  // stamp 不在可信域（例如雷达原始时钟 -125s）时返回 NaN，避免把噪声当成积压判据。
  double attempt_data_age_sec() const
  {
    const double stamp_sec = static_cast<double>(latest_source_stamp_.nanoseconds()) * 1e-9;
    if (stamp_sec < 1e6) {
      return std::numeric_limits<double>::quiet_NaN();
    }
    const double age_sec = (now() - latest_source_stamp_).seconds();
    if (!std::isfinite(age_sec) || age_sec < -0.5 || age_sec > 600.0) {
      return std::numeric_limits<double>::quiet_NaN();
    }
    return age_sec;
  }

  static float median_of(std::vector<float> values)
  {
    const size_t n = values.size();
    if (n == 0U) {
      return 0.0f;
    }
    std::sort(values.begin(), values.end());
    if (n % 2U == 1U) {
      return values[n / 2U];
    }
    return 0.5f * (values[n / 2U - 1U] + values[n / 2U]);
  }

  void reset_aggregate_window()
  {
    aggregate_window_.clear();
    aggregate_cluster_.clear();
    aggregate_frozen_ = false;
    aggregate_finalized_ = false;
  }

  // 在两个样本「互相吻合」的图里取最大的一簇：两两 x/y 距 <= result_consensus_radius_m_、
  // yaw 圆周差 <= result_consensus_yaw_deg_。窗口最多 result_median_window_ 个样本，
  // 直接以每个样本为种子做一轮贪心即可；成员数相同时取「簇内最大偏差更小」的那簇，
  // 这样 2:1 分裂时发布值落在多数簇上，而不是落进两簇中间。
  // 簇大小 >= result_consensus_min_samples_ 即定稿（之后窗口不再变化，发布值随之冻结）。
  void select_aggregate_cluster()
  {
    aggregate_cluster_.clear();
    const int n = static_cast<int>(aggregate_window_.size());
    if (n <= 0) {
      return;
    }
    const float radius = static_cast<float>(result_consensus_radius_m_);
    const float yaw_tol = static_cast<float>(result_consensus_yaw_deg_ * kPi / 180.0);
    std::vector<size_t> best;
    float best_spread = 1e9f;
    for (int seed = 0; seed < n; ++seed) {
      std::vector<size_t> cluster{static_cast<size_t>(seed)};
      for (int j = 0; j < n; ++j) {
        if (j == seed) {
          continue;
        }
        const Eigen::Vector3f d = aggregate_window_[j] - aggregate_window_[seed];
        const float dyaw = static_cast<float>(
          std::remainder(static_cast<double>(d.z()), 2.0 * kPi));
        if (d.head<2>().norm() <= radius && std::abs(dyaw) <= yaw_tol) {
          cluster.push_back(static_cast<size_t>(j));
        }
      }
      float spread = 0.0f;
      for (const size_t idx : cluster) {
        spread = std::max(spread, static_cast<float>(
            (aggregate_window_[idx] - aggregate_window_[seed]).head<2>().norm()));
      }
      if (cluster.size() > best.size() ||
        (cluster.size() == best.size() && spread < best_spread))
      {
        best = cluster;
        best_spread = spread;
      }
    }
    aggregate_cluster_ = best;
    if (static_cast<int>(best.size()) >= result_consensus_min_samples_) {
      aggregate_finalized_ = true;
    }
  }

  // 由聚合窗口算中位位姿。只聚合 x/y/yaw；z 与 roll/pitch 沿用最新样本
  // （地面车的 roll/pitch 本来就是被约束掉的，z 由平面化参数决定）。
  // yaw 是圆周量：先相对最新样本展开到 [-pi, pi) 再取标量中位，最后折回。
  // 只聚合「定稿选中的那一簇」（aggregate_cluster_ 为空时退化为整个窗口）。
  Eigen::Affine3f aggregate_median_pose(const Eigen::Affine3f & latest) const
  {
    if (aggregate_window_.empty()) {
      return latest;
    }
    std::vector<size_t> indices = aggregate_cluster_;
    if (indices.empty()) {
      indices.resize(aggregate_window_.size());
      for (size_t i = 0; i < indices.size(); ++i) {
        indices[i] = i;
      }
    }
    const float latest_yaw = static_cast<float>(
      rotation_to_rpy(latest.rotation()).yaw_deg * kPi / 180.0);
    std::vector<float> xs;
    std::vector<float> ys;
    std::vector<float> yaws;
    xs.reserve(indices.size());
    ys.reserve(indices.size());
    yaws.reserve(indices.size());
    for (const size_t idx : indices) {
      const auto & sample = aggregate_window_[idx];
      xs.push_back(sample.x());
      ys.push_back(sample.y());
      yaws.push_back(latest_yaw + static_cast<float>(
        std::remainder(static_cast<double>(sample.z() - latest_yaw), 2.0 * kPi)));
    }
    const float med_x = median_of(xs);
    const float med_y = median_of(ys);
    const double med_yaw =
      std::remainder(static_cast<double>(median_of(yaws)), 2.0 * kPi);
    // R = Rz(latest_yaw) * tilt，把 yaw 换成中位后 tilt（roll/pitch）保持不变。
    const Eigen::Matrix3f tilt =
      Eigen::AngleAxisf(-latest_yaw, Eigen::Vector3f::UnitZ()).toRotationMatrix() *
      latest.rotation();
    Eigen::Affine3f aggregated = latest;
    aggregated.linear() =
      Eigen::AngleAxisf(static_cast<float>(med_yaw), Eigen::Vector3f::UnitZ())
      .toRotationMatrix() * tilt;
    aggregated.translation().x() = med_x;
    aggregated.translation().y() = med_y;
    return aggregated;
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

  int resolved_registration_threads() const
  {
    if (small_gicp_num_threads_ > 0) {
      return small_gicp_num_threads_;
    }
    const auto hardware_threads = std::thread::hardware_concurrency();
    return hardware_threads > 0 ? static_cast<int>(hardware_threads) : 4;
  }

  // 定位被完整修正（停靠纠偏 accept / 手动初值）后，修正后的位姿已经是准确位置：
  // 之前的黄线横向 offset 直接丢弃，不回放、不还给定位；下一次避让重新冻结。
  void reset_yellow_lat_offset()
  {
    yellow_lat_offset_.setZero();
    yellow_lat_base_offset_.setZero();
    yellow_lat_frozen_ = false;
    yellow_lat_active_prev_ = false;
  }

  // Only commit paths call this under anchor_mutex_. Neither TF smoothing
  // nor controller-specific yellow-line offsets can enter scan matching.
  void publish_prior_anchor()
  {
    if (anchor_pub_) {
      anchor_pub_->publish(transform_to_msg(latest_map_t_odom_, map_frame_, odom_frame_, now()));
    }
  }

  void publish_latest_map_to_odom()
  {
    std::lock_guard<std::mutex> lock(anchor_mutex_);
    if (!publish_map_to_odom_ || local_tracking_took_over_.load(std::memory_order_acquire) ||
      !has_localization_ || !tf_broadcaster_)
    {
      return;
    }

    Eigen::Affine3f to_publish = latest_map_t_odom_;
    if (enable_map_odom_smoothing_) {
      const rclcpp::Time t_now = now();
      if (!smooth_map_t_odom_initialized_.load(std::memory_order_acquire)) {
        // 首次锚定 / 手动初值 / 丢失重锚后：直接 snap 到锚点，不做平滑。
        smooth_map_t_odom_ = latest_map_t_odom_;
        last_smooth_update_ = t_now;
        smooth_map_t_odom_initialized_.store(true, std::memory_order_release);
      } else {
        const double dt = static_cast<double>(
          (t_now - last_smooth_update_).nanoseconds()) / 1e9;
        last_smooth_update_ = t_now;
        // 一阶低通：alpha = 1 - exp(-dt/τ)，让 map->odom 按时间常数指数逼近锚点，
        // 而不是一步硬跳。跳变门仍以 latest_map_t_odom_(锚点) 为参照，不受影响。
        double alpha = (dt > 0.0)
          ? 1.0 - std::exp(-dt / std::max(map_odom_smooth_time_constant_sec_, 1e-3))
          : 0.0;
        if (alpha < 0.0) alpha = 0.0;
        if (alpha > 1.0) alpha = 1.0;
        const float a = static_cast<float>(alpha);
        const Eigen::Vector3f t_cur = smooth_map_t_odom_.translation();
        const Eigen::Vector3f t_new =
          t_cur + a * (latest_map_t_odom_.translation() - t_cur);
        Eigen::Quaternionf q_cur(smooth_map_t_odom_.rotation());
        Eigen::Quaternionf q_tgt(latest_map_t_odom_.rotation());
        Eigen::Quaternionf q_new = q_cur.slerp(a, q_tgt).normalized();
        smooth_map_t_odom_ = Eigen::Translation3f(t_new) * q_new.toRotationMatrix();
      }
      to_publish = smooth_map_t_odom_;
    }

    // 黄线避让已知位移：只加在“发布出去”的 map->odom 上，内部 latest_map_t_odom_ 保持真实。
    if (yellow_offset_enable_) {
      const rclcpp::Time t_now = now();
      double dt = (t_now - yellow_offset_last_update_).seconds();
      yellow_offset_last_update_ = t_now;
      if (!std::isfinite(dt) || dt <= 0.0 || dt > 1.0) {
        dt = 0.0;
      }
      const double target = yellow_armed_.load(std::memory_order_relaxed) ? 1.0 : 0.0;
      const double ramp = (target > yellow_offset_scale_)
        ? yellow_offset_ramp_in_sec_ : yellow_offset_ramp_out_sec_;
      if (ramp <= 1e-3) {
        yellow_offset_scale_ = target;
      } else {
        const double step = dt / ramp;
        if (yellow_offset_scale_ < target) {
          yellow_offset_scale_ = std::min(target, yellow_offset_scale_ + step);
        } else {
          yellow_offset_scale_ = std::max(target, yellow_offset_scale_ - step);
        }
      }
      if (std::abs(yellow_offset_scale_) > 1e-6) {
        to_publish.translation() += Eigen::Vector3f(
          static_cast<float>(yellow_offset_scale_ * yellow_offset_x_),
          static_cast<float>(yellow_offset_scale_ * yellow_offset_y_), 0.0f);
      }
    }

    // 动态横向冻结（B）：用原始 map->base 测横向位移，冻结后持续从发布位姿中扣除。
    // 注意 latest_map_t_odom_ 是 verifier 内部原始估计，不是发布出去的 TF，所以没有反馈。
    if (yellow_lat_freeze_enable_ && has_localization_) {
      Eigen::Affine3f raw_map_t_base;
      bool have_raw = false;
      try {
        const auto tf = tf_buffer_.lookupTransform(
          odom_frame_, base_frame_, rclcpp::Time(0),
          rclcpp::Duration::from_seconds(0.03));
        const auto & t = tf.transform;
        Eigen::Affine3f odom_t_base = Eigen::Affine3f::Identity();
        odom_t_base.translate(Eigen::Vector3f(
          static_cast<float>(t.translation.x),
          static_cast<float>(t.translation.y),
          static_cast<float>(t.translation.z)));
        odom_t_base.rotate(Eigen::Quaternionf(
          t.rotation.w, t.rotation.x, t.rotation.y, t.rotation.z));
        raw_map_t_base = latest_map_t_odom_ * odom_t_base;
        have_raw = true;
      } catch (const std::exception &) {
        // TF 暂不可用：本 tick 保持上一拍的 offset，不清零。
      }
      if (have_raw) {
        const bool active = yellow_active_.load(std::memory_order_relaxed);
        // 一次避让结束：offset 保留（不回放、不还给定位），但下一次 active 要重新冻结基准。
        if (!active && yellow_lat_active_prev_) {
          yellow_lat_frozen_ = false;
        }
        if (active && !yellow_lat_frozen_) {
          const Eigen::Vector2f n(
            yellow_normal_x_.load(std::memory_order_relaxed),
            yellow_normal_y_.load(std::memory_order_relaxed));
          if (n.norm() > 1e-3) {
            yellow_lat_frozen_ = true;
            yellow_lat_frozen_pos_ = raw_map_t_base.translation();
            yellow_lat_frozen_normal_ = n.normalized();
            // 多次触发累加：新 episode 从当前 offset 继续，而不是覆盖上次的横移。
            yellow_lat_base_offset_ = yellow_lat_offset_;
          }
        }
        yellow_lat_active_prev_ = active;
        if (active && yellow_lat_frozen_) {
          const Eigen::Vector3f p = raw_map_t_base.translation();
          const Eigen::Vector2f d(
            p.x() - yellow_lat_frozen_pos_.x(),
            p.y() - yellow_lat_frozen_pos_.y());
          const double lat = std::clamp(
            static_cast<double>(d.dot(yellow_lat_frozen_normal_)),
            -yellow_lat_max_m_, yellow_lat_max_m_);
          yellow_lat_offset_ =
            yellow_lat_base_offset_ +
            (-static_cast<float>(lat) * yellow_lat_frozen_normal_);
        }
        if (yellow_lat_offset_.norm() > 1e-6) {
          to_publish.translation() += Eigen::Vector3f(
            yellow_lat_offset_.x(), yellow_lat_offset_.y(), 0.0f);
        }
      }
    }

    // map->odom 是持续有效的动态 TF，每次重发必须使用当前时间，不能沿用初值或候选的旧时间戳。
    tf_broadcaster_->sendTransform(
      transform_to_msg(to_publish, map_frame_, odom_frame_, now()));
  }

  // TEASER 局部跟踪接管信号：TEASER 收到种子/手动初值/局部跟踪 accept 后，verifier 停发
  // map->odom，把持续发布权交给 TEASER。一次性切换，之后不再恢复（丢失重定位属独立议题）。
  void yellow_normal_callback(const std_msgs::msg::Float32MultiArray::SharedPtr msg)
  {
    if (!msg || msg->data.size() < 2) {
      return;
    }
    yellow_normal_x_.store(static_cast<float>(msg->data[0]), std::memory_order_relaxed);
    yellow_normal_y_.store(static_cast<float>(msg->data[1]), std::memory_order_relaxed);
  }

  void local_tracking_status_callback(const std_msgs::msg::String::SharedPtr msg)
  {
    if (!msg || msg->data.empty()) {
      return;
    }
    const std::string & text = msg->data;
    const bool accepted =
      text.find("accepted mode=LOCAL_TRACKING") != std::string::npos ||
      text.find("accept source=local_tracking mode=LOCAL_TRACKING") != std::string::npos;
    if (accepted && !local_tracking_took_over_.load(std::memory_order_acquire)) {
      local_tracking_took_over_.store(true, std::memory_order_release);
      publish_status("bevplace_verifier handoff map->odom 已交给局部跟踪节点");
    }

    // 局部跟踪丢失进入 GLOBAL_RECOVERY 时，重置 verifier 自身定位状态。
    // 否则 latest_map_t_odom_ 停在丢失前的旧值，之后每次「正确」的全局候选都被
    // map_odom_jump / map_odom_yaw_jump 跳变门当成跳变拒绝，永远发不出新种子，
    // TEASER 也因收不到种子一直卡在全局候选歧义。
    const bool lost_local_tracking =
      text.find("switch_mode mode=GLOBAL_RECOVERY") != std::string::npos;
    if (lost_local_tracking) {
      has_localization_ = false;
      local_tracking_took_over_.store(false, std::memory_order_release);
      // 丢失后重锚时直接 snap，避免从丢失前的旧缓动值慢慢滑回来。
      smooth_map_t_odom_initialized_.store(false, std::memory_order_release);
      consistency_history_.clear();
      reset_aggregate_window();
      publish_status("bevplace_verifier reset_for_global_recovery local_tracking_lost");
    }
  }

  void publish_localization_seed(
    const Eigen::Affine3f & map_t_base, const rclcpp::Time & stamp)
  {
    if (!localization_seed_pub_) {
      return;
    }
    geometry_msgs::msg::PoseWithCovarianceStamped msg;
    msg.header.frame_id = map_frame_;
    msg.header.stamp = stamp;
    msg.pose.pose = pose_from_transform(map_t_base);
    // 仅作为局部跟踪先验；协方差表达平面位置和航向仍需后续 GICP 校正。
    msg.pose.covariance[0] = 0.25;
    msg.pose.covariance[7] = 0.25;
    msg.pose.covariance[14] = 0.25;
    msg.pose.covariance[35] = 0.12;
    localization_seed_pub_->publish(msg);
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

  std::string format_double(const double value) const
  {
    std::ostringstream out;
    out.setf(std::ios::fixed);
    out.precision(3);
    out << value;
    return out.str();
  }

  void publish_status(const std::string & text)
  {
    std_msgs::msg::String msg;
    msg.data = text;
    if (status_pub_) {
      status_pub_->publish(msg);
    }
    RCLCPP_INFO(get_logger(), "%s", text.c_str());
  }

  std::filesystem::path session_dir_;
  std::filesystem::path global_map_pcd_;
  std::filesystem::path bev_database_dir_;
  std::string source_cloud_topic_;
  std::string candidates_topic_;
  std::string candidate_ids_topic_;
  std::string status_topic_;
  std::string global_map_topic_;
  std::string local_submap_topic_;
  std::string target_submap_topic_;
  std::string aligned_submap_topic_;
  std::string map_frame_;
  std::string odom_frame_;
  std::string lidar_frame_;
  std::string base_frame_;
  bool enable_manual_initial_pose_{true};
  std::string manual_initial_pose_topic_{"/initialpose"};
  double tf_lookup_timeout_sec_{0.10};
  bool use_latest_tf_on_extrapolation_{true};
  Eigen::Affine3f raw_fastlio_to_ros_{Eigen::Affine3f::Identity()};
  double global_map_voxel_leaf_size_{0.20};
  double target_submap_radius_m_{12.0};
  bool use_candidate_keyframe_target_{true};
  bool enable_keyframe_yaw_search_{true};
  double keyframe_yaw_search_step_deg_{30.0};
  int keyframe_yaw_search_steps_{6};
  bool enable_keyframe_translation_search_{true};
  double keyframe_translation_search_range_m_{0.5};
  double keyframe_translation_search_step_m_{0.5};
  int max_candidates_to_verify_{5};
  int min_source_points_{80};
  int min_target_points_{120};
  double source_cloud_max_age_sec_{1.0};
  double candidate_sync_timeout_sec_{3.0};
  bool source_cloud_preprocessed_{true};
  double registration_voxel_leaf_size_{0.30};
  bool enable_registration_range_filter_{true};
  double registration_min_range_m_{1.0};
  double registration_max_range_m_{28.0};
  bool enable_registration_z_filter_{true};
  double registration_min_z_m_{-0.8};
  double registration_max_z_m_{2.4};
  std::string registration_backend_{"small_gicp"};
  int gicp_max_iterations_{48};
  double gicp_max_correspondence_distance_{2.0};
  double gicp_transformation_epsilon_{1e-4};
  double gicp_euclidean_fitness_epsilon_{1e-4};
  int small_gicp_num_threads_{6};
  int small_gicp_correspondence_randomness_{15};
  double small_gicp_rotation_epsilon_{1e-4};
  double ndt_resolution_{1.0};
  double ndt_step_size_{0.10};
  double fitness_score_max_range_{2.0};
  double max_fitness_score_{1.0};
  double max_fitness_score_cold_start_{1.0};
  bool enable_cold_start_ambiguity_gate_{true};
  double cold_start_ambiguity_distance_m_{1.0};
  double cold_start_ambiguity_fitness_ratio_{0.70};
  double overlap_distance_m_{0.65};
  double min_overlap_ratio_{0.18};
  double max_yaw_correction_deg_{90.0};
  double max_map_odom_roll_pitch_deg_{5.0};
  double max_map_odom_jump_m_{2.5};
  double max_map_odom_jump_yaw_deg_{25.0};
  double large_correction_gate_jump_m_{0.6};
  double large_correction_max_fitness_{0.8};
  double large_correction_min_overlap_{0.6};
  double large_jump_consensus_tol_m_{0.30};
  double large_jump_consensus_max_fitness_{1.00};
  int large_jump_consensus_min_votes_{3};
  double large_jump_consensus_window_sec_{120.0};
  struct LargeJumpSample {
    Eigen::Vector2f pos;
    double fitness{0.0};
    rclcpp::Time record_time;
    rclcpp::Time msg_stamp;
  };
  std::deque<LargeJumpSample> large_jump_samples_;
  bool enable_stale_attempt_label_{true};
  double stale_attempt_age_sec_{2.0};
  bool drop_superseded_verdicts_{true};
  double superseded_verdict_margin_sec_{0.20};
  double running_correction_max_yaw_deg_{3.0};
  // 行进中专用质量门 + 二次确认（见构造函数里的参数说明）
  double running_correction_max_fitness_{2.0};
  double running_correction_min_overlap_{0.15};
  double running_correction_max_dyaw_deg_{0.0};
  double running_correction_dyaw_rate_max_per_m_{0.15};
  double running_correction_dyaw_rate_min_deg_{1.0};
  double running_correction_dyaw_rate_override_fitness_{0.5};
  // 静止豁免（见构造函数里的参数说明）
  bool stationary_bypass_enable_{true};
  double stationary_window_sec_{2.0};
  double stationary_max_disp_m_{0.06};
  double stationary_max_yaw_deg_{3.0};
  double stationary_max_dyaw_deg_{10.0};
  double stationary_agree_tol_deg_{0.8};
  double stationary_agree_window_sec_{120.0};
  double stationary_good_fitness_{0.7};
  double stationary_good_overlap_{0.60};
  struct OdomSample {
    rclcpp::Time stamp;
    Eigen::Vector2f xy;
    double yaw_deg;
  };
  std::deque<OdomSample> odom_history_;
  std::mutex odom_history_mutex_;
  bool last_stationary_valid_{false};
  double last_stationary_dyaw_deg_{0.0};
  rclcpp::Time last_stationary_time_{0, 0, RCL_ROS_TIME};
  bool running_correction_skip_position_jump_gate_{true};
  bool running_correction_require_consistent_yaw_{true};
  double running_correction_yaw_consistency_tol_deg_{0.5};
  double running_correction_yaw_consistency_window_sec_{120.0};
  double running_correction_yaw_consistency_min_deg_{0.1};
  // 上一份「过了质量门」的行进中 dyaw（无论当时是否落地），用于二次确认。
  bool has_last_running_dyaw_{false};
  double last_running_dyaw_deg_{0.0};
  std::int64_t last_running_dyaw_stamp_ns_{0};
  bool enable_consistency_filter_{true};
  int consistency_min_samples_{3};
  double consistency_max_spread_m_{0.5};
  double consistency_reset_odom_dist_m_{0.5};
  // 中位数聚合：窗口存 (x, y, yaw_rad)，攒满 result_median_window_ 个即「满」；
  // 再有 enable_result_consensus_ 时还要「最大一致簇 >= min_samples」才算定稿。
  bool enable_result_median_filter_{true};
  int result_median_window_{3};
  bool enable_result_consensus_{true};
  double result_consensus_radius_m_{0.25};
  double result_consensus_yaw_deg_{1.5};
  int result_consensus_min_samples_{2};
  bool enable_high_confidence_first_vote_finalize_{false};
  double high_confidence_first_vote_max_fitness_{0.9};
  double high_confidence_first_vote_min_overlap_{0.55};
  std::vector<Eigen::Vector3f> aggregate_window_;
  std::vector<size_t> aggregate_cluster_;
  bool aggregate_frozen_{false};
  bool aggregate_finalized_{false};
  bool enable_stale_recovery_{false};
  double stale_recovery_timeout_sec_{60.0};
  bool publish_planar_map_to_odom_{true};
  bool constrain_registration_to_ground_vehicle_{true};
  double planar_map_odom_z_{0.0};
  bool publish_map_to_odom_{false};
  // 黄线避让已知横向位移（只影响发布的 map->odom）。
  bool yellow_offset_enable_{false};
  double yellow_offset_x_{0.0};
  double yellow_offset_y_{0.0};
  std::set<int> yellow_offset_segments_;
  std::string yellow_offset_segment_topic_;
  std::string yellow_offset_active_topic_;
  bool yellow_offset_arm_on_active_{true};
  double yellow_offset_ramp_in_sec_{60.0};
  double yellow_offset_ramp_out_sec_{2.0};
  std::atomic<int> yellow_segment_{0};
  std::atomic<bool> yellow_active_{false};
  std::atomic<bool> yellow_armed_{false};
  double yellow_offset_scale_{0.0};
  rclcpp::Time yellow_offset_last_update_;
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr yellow_segment_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr yellow_active_sub_;
  // 动态横向冻结：用原始 map->base 测横向位移，冻结期后持续扣 offset，按直道刷新。
  bool yellow_lat_freeze_enable_{false};
  std::string yellow_lat_normal_topic_;
  double yellow_lat_max_m_{4.0};
  std::atomic<float> yellow_normal_x_{0.0f};
  std::atomic<float> yellow_normal_y_{0.0f};
  bool yellow_lat_frozen_{false};
  Eigen::Vector3f yellow_lat_frozen_pos_{Eigen::Vector3f::Zero()};
  Eigen::Vector2f yellow_lat_frozen_normal_{Eigen::Vector2f::Zero()};
  Eigen::Vector2f yellow_lat_offset_{Eigen::Vector2f::Zero()};
  Eigen::Vector2f yellow_lat_base_offset_{Eigen::Vector2f::Zero()};
  bool yellow_lat_active_prev_{false};
  int yellow_lat_segment_{0};
  rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr yellow_normal_sub_;
  bool publish_localization_seed_{false};
  std::string localization_seed_topic_{"/fastlio_nav2/bevplace/local_tracking_seed"};
  std::string local_tracking_status_topic_;
  double map_odom_publish_period_sec_{0.05};
  bool publish_debug_clouds_{true};

  // 漂移诊断（方案4）。每次 accept 都记下「本次发布的 map->odom 的 yaw」和「当时的 odom
  // 位置」，下一次 accept 就能算出「走了多少米，map->odom 被纠正了多少度」。这是唯一能
  // 区分两种漂移的手段：
  //   - 相对上一次：yaw 几乎不变、位置几乎不变 → 定位稳定；
  //   - 相对第一次（本轮冷启动）：一路同向累计，且 rate 近似常数 → 系统性陀螺零偏（方案1）；
  //   - rate 随距离增大或集中在某几段 → scan matching 自己漂了（方案2/3）。
  // 只打日志，不参与任何门控。
  Eigen::Vector2f last_drift_odom_xy_{Eigen::Vector2f::Zero()};
  double last_drift_yaw_rad_{0.0};
  bool has_last_drift_ref_{false};
  Eigen::Vector2f first_drift_odom_xy_{Eigen::Vector2f::Zero()};
  double first_drift_yaw_rad_{0.0};
  bool has_first_drift_ref_{false};

  std::mutex source_mutex_;
  Cloud::Ptr latest_source_{new Cloud};
  rclcpp::Time latest_source_stamp_{0, 0, RCL_ROS_TIME};
  std::string latest_source_frame_{"imu_link"};
  // 源点云按 stamp 查不到 odom TF、退化成「最新 TF」的累计次数（修好 stamp 域后应为 0）。
  std::size_t latest_tf_fallback_count_{0};
  Cloud::Ptr global_map_{new Cloud};
  pcl::KdTreeFLANN<Point> global_map_tree_;
  std::unordered_map<std::uint32_t, KeyframeTargetRecord> keyframe_targets_;
  std::unordered_map<std::uint32_t, Cloud::Ptr> keyframe_target_cache_;
  std::mutex candidate_metadata_mutex_;
  std::int64_t latest_candidate_ids_stamp_ns_{-1};
  std::vector<std::uint32_t> latest_candidate_ids_;
  // 与 latest_candidate_ids_ 同一条 metadata 消息里的尝试序号（0 = 老客户端没带）。
  std::uint64_t latest_candidate_ids_seq_{0};
  // 同一条 metadata 里的「本轮只准落地旋转」标记（老客户端不带 → false = full）。
  bool latest_candidate_ids_yaw_only_{false};
  geometry_msgs::msg::PoseArray::SharedPtr pending_candidates_;
  std::int64_t pending_candidates_started_ns_{0};
  std::string prior_mode_;
  std::mutex anchor_mutex_;
  rclcpp::Publisher<geometry_msgs::msg::TransformStamped>::SharedPtr anchor_pub_;
  rclcpp::CallbackGroup::SharedPtr cancel_group_;
  rclcpp::Subscription<std_msgs::msg::Int64>::SharedPtr cancel_sub_;
  std::atomic<std::int64_t> cancelled_through_{0};
  prior_localization::Attempt latest_attempt_;
  std::int64_t last_manual_session_{0};
  std::atomic<bool> has_localization_{false};
  Eigen::Affine3f latest_map_t_odom_{Eigen::Affine3f::Identity()};
  rclcpp::Time latest_map_odom_stamp_{0, 0, RCL_ROS_TIME};
  // 最近一次 accept（BEVPlace 或人工初值）的时刻，用于陈旧恢复判定。
  rclcpp::Time last_accept_time_{0, 0, RCL_ROS_TIME};
  // 一致性过滤：缓存最近若干次通过门控的 map_t_odom 平移(x,y)，用于静止抖动抑制。
  // 只有连续 consistency_min_samples_ 次结果的散布 <= consistency_max_spread_m_ 才更新发布值。
  std::vector<Eigen::Vector2f> consistency_history_;
  // 上次采纳定位时的 odom 位置 (x,y)：判断窗口里攒的是不是「同一次停留」的结果。
  // 车一动、且中途没有 attempt 过门（运动中会被 reloc 节点跳过），窗口里就只剩旧解，
  // 此时新结果无论多准都会被判不一致；位移够大就清空窗口重新锚定。
  Eigen::Vector2f last_consistency_odom_xy_{Eigen::Vector2f::Zero()};
  bool has_consistency_odom_ref_{false};
  // map->odom 平滑发布：latest_map_t_odom_ 是「锚点」(跳变门参照 + 平滑目标)，
  // smooth_map_t_odom_ 是实际发布给 TF 的缓动值，由发布线程按一阶低通逼近锚点。
  bool enable_map_odom_smoothing_{true};
  double map_odom_smooth_time_constant_sec_{3.0};
  Eigen::Affine3f smooth_map_t_odom_{Eigen::Affine3f::Identity()};
  // 执行线程(手动初值/丢失重置)置 false，发布线程 snap 后置 true，避免跨线程写同一矩阵。
  std::atomic<bool> smooth_map_t_odom_initialized_{false};
  rclcpp::Time last_smooth_update_{0, 0, RCL_ROS_TIME};

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr source_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseArray>::SharedPtr candidates_sub_;
  rclcpp::Subscription<std_msgs::msg::Int64MultiArray>::SharedPtr candidate_ids_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial_pose_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr local_tracking_status_sub_;
  std::atomic<bool> local_tracking_took_over_{false};
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr localization_seed_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr global_map_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr local_submap_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr target_submap_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr aligned_submap_pub_;
  std::atomic<bool> map_odom_thread_running_{false};
  std::thread map_odom_thread_;
  rclcpp::TimerBase::SharedPtr candidate_sync_timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<BevplaceRegistrationVerifierNode>();
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
