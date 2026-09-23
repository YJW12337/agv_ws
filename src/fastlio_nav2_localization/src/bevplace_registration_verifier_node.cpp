#include <atomic>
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
#include <std_msgs/msg/int64_multi_array.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2/exceptions.h>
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
#include <sstream>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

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

class BevplaceRegistrationVerifierNode : public rclcpp::Node
{
public:
  BevplaceRegistrationVerifierNode()
  : Node("bevplace_registration_verifier_node"),
    tf_buffer_(get_clock()),
    tf_listener_(tf_buffer_)
  {
    declare_parameters();
    load_parameters();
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
    declare_parameter<double>("overlap_distance_m", 0.65);
    declare_parameter<double>("min_overlap_ratio", 0.18);
    declare_parameter<double>("max_yaw_correction_deg", 90.0);
    declare_parameter<double>("max_map_odom_roll_pitch_deg", 5.0);
    declare_parameter<double>("max_map_odom_jump_m", 2.5);
    declare_parameter<double>("max_map_odom_jump_yaw_deg", 25.0);
    // 丢失恢复开关，默认关闭：跳变门始终生效（始终以实时 RViz 位置为参照，超限拒/不超采纳）。
    declare_parameter<bool>("enable_stale_recovery", false);
    declare_parameter<double>("stale_recovery_timeout_sec", 60.0);
    declare_parameter<bool>("publish_planar_map_to_odom", true);
    declare_parameter<bool>("constrain_registration_to_ground_vehicle", true);
    declare_parameter<double>("planar_map_odom_z", 0.0);
    declare_parameter<bool>("publish_map_to_odom", false);
    declare_parameter<bool>("publish_localization_seed", false);
    declare_parameter<std::string>(
      "localization_seed_topic", "/fastlio_nav2/bevplace/local_tracking_seed");
    // TEASER 局部跟踪的 status 主题；非空时 verifier 监听它，收到 TEASER accept 后把
    // map->odom 的持续发布权交出去（第一次定位由 verifier 直接发，后续由 TEASER 接管）。
    declare_parameter<std::string>("local_tracking_status_topic", "");
    declare_parameter<double>("map_odom_publish_period_sec", 0.05);
    declare_parameter<bool>("publish_debug_clouds", true);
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
    overlap_distance_m_ = get_parameter("overlap_distance_m").as_double();
    min_overlap_ratio_ = get_parameter("min_overlap_ratio").as_double();
    max_yaw_correction_deg_ = get_parameter("max_yaw_correction_deg").as_double();
    max_map_odom_roll_pitch_deg_ = get_parameter("max_map_odom_roll_pitch_deg").as_double();
    max_map_odom_jump_m_ = get_parameter("max_map_odom_jump_m").as_double();
    max_map_odom_jump_yaw_deg_ = get_parameter("max_map_odom_jump_yaw_deg").as_double();
    enable_stale_recovery_ = get_parameter("enable_stale_recovery").as_bool();
    stale_recovery_timeout_sec_ = get_parameter("stale_recovery_timeout_sec").as_double();
    publish_planar_map_to_odom_ = get_parameter("publish_planar_map_to_odom").as_bool();
    constrain_registration_to_ground_vehicle_ = get_parameter("constrain_registration_to_ground_vehicle").as_bool();
    planar_map_odom_z_ = get_parameter("planar_map_odom_z").as_double();
    publish_map_to_odom_ = get_parameter("publish_map_to_odom").as_bool();
    publish_localization_seed_ = get_parameter("publish_localization_seed").as_bool();
    localization_seed_topic_ = get_parameter("localization_seed_topic").as_string();
    local_tracking_status_topic_ = get_parameter("local_tracking_status_topic").as_string();
    map_odom_publish_period_sec_ = get_parameter("map_odom_publish_period_sec").as_double();
    publish_debug_clouds_ = get_parameter("publish_debug_clouds").as_bool();

    if (registration_backend_ != "small_gicp" && registration_backend_ != "ndt") {
      throw std::runtime_error("registration_backend must be small_gicp or ndt");
    }
    if (keyframe_yaw_search_step_deg_ <= 0.0 || keyframe_yaw_search_steps_ < 0) {
      throw std::runtime_error("keyframe yaw search parameters must be non-negative");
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
    latest_map_t_odom_ = publish_planar_map_to_odom_ ?
      planarize_map_to_odom(raw_map_t_odom) : raw_map_t_odom;
    latest_map_odom_stamp_ = now();
    last_accept_time_ = now();
    has_localization_ = true;

    const auto rpy = rotation_to_rpy(latest_map_t_odom_.rotation());
    std::ostringstream status;
    status << "BEVPlace++人工初值定位成功：已建立 map->odom；"
           << "bevplace_verifier accept manual_initialpose map_odom_xyzyaw=["
           << latest_map_t_odom_.translation().x() << ','
           << latest_map_t_odom_.translation().y() << ','
           << latest_map_t_odom_.translation().z() << ',' << rpy.yaw_deg << ']'
           << " published=" << (publish_map_to_odom_ ? "true" : "false");
    publish_status(status.str());
    publish_latest_map_to_odom();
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
      latest_candidate_ids_stamp_ns_ = msg->data.front();
      latest_candidate_ids_.clear();
      latest_candidate_ids_.reserve(msg->data.size() - 1);
      for (std::size_t i = 1; i < msg->data.size(); ++i) {
        if (msg->data[i] < 0) {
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
        std::to_string(source_prepared->size()));
      return;
    }

    RegistrationAttempt best;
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
        rank + 1, candidate_id, initial, source_prepared, target_prepared, odom_t_lidar);
      attempt.target = target;
      double jump_xy_m = 0.0;
      double jump_yaw_deg = 0.0;
      const auto reasons = evaluate_attempt(attempt, jump_xy_m, jump_yaw_deg);
      if (!reasons.empty()) {
        reject_logs.push_back(
          "rank=" + std::to_string(rank + 1) +
          " id=" + std::to_string(candidate_id) +
          " reason=" + join_reasons(reasons) +
          " fitness=" + format_double(attempt.fitness) +
          " overlap=" + format_double(attempt.overlap) +
          " jump_xy_m=" + format_double(jump_xy_m) +
          " jump_yaw_deg=" + format_double(jump_yaw_deg));
        continue;
      }
      if (attempt_quality(attempt) > attempt_quality(best)) {
        best = std::move(attempt);
      }
    }

    if (!best.converged) {
      publish_status(
        "BEVPlace++匹配失败：small_gicp 验证未通过；bevplace_verifier reject no_verified_candidate " +
        join_reasons(reject_logs));
      return;
    }

    latest_map_t_odom_ = best.map_t_odom;
    latest_map_odom_stamp_ = candidate_stamp;
    last_accept_time_ = now();
    has_localization_ = true;

    // BEVPlace/small_gicp 只给出一次全局种子；后续 map->odom 由 LOCAL_TRACKING 单独维护。
    Eigen::Affine3f odom_t_base;
    if (publish_localization_seed_) {
      if (!lookup_odom_to_lidar(base_frame_, source_stamp, odom_t_base)) {
        publish_status(
          "BEVPlace++匹配失败：无法生成局部跟踪种子；bevplace_verifier reject seed_missing_odom_base");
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
           << " map_odom_xyzyaw=[" << best.map_t_odom.translation().x() << ','
           << best.map_t_odom.translation().y() << ','
           << best.map_t_odom.translation().z() << ','
           << rotation_to_rpy(best.map_t_odom.rotation()).yaw_deg << ']'
           << " published=" << (publish_map_to_odom_ ? "true" : "false");
    status << " seed_published=" << (publish_localization_seed_ ? "true" : "false");
    publish_status(status.str());
    publish_latest_map_to_odom();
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
    const Eigen::Affine3f & odom_t_lidar) const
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

    RegistrationAttempt best_valid;
    RegistrationAttempt best_failed;
    bool has_valid = false;
    bool has_failed = false;
    for (const double yaw_offset_deg : yaw_offsets) {
      Eigen::Affine3f hypothesis = initial_map_t_lidar;
      const Eigen::Matrix3f yaw_delta = Eigen::AngleAxisf(
        static_cast<float>(yaw_offset_deg * kPi / 180.0), Eigen::Vector3f::UnitZ()).toRotationMatrix();
      hypothesis.linear() = yaw_delta * initial_map_t_lidar.linear();

      auto attempt = run_registration(rank, hypothesis, source, target, odom_t_lidar);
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
    return has_valid ? best_valid : best_failed;
  }

  RegistrationAttempt run_registration(
    const int rank,
    const Eigen::Affine3f & initial_map_t_lidar,
    const Cloud::Ptr & source,
    const Cloud::Ptr & target,
    const Eigen::Affine3f & odom_t_lidar) const
  {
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
    double & jump_yaw_deg) const
  {
    std::vector<std::string> reasons;
    if (!attempt.converged) {
      reasons.push_back("not_converged");
    }
    if (!std::isfinite(attempt.fitness) || attempt.fitness > max_fitness_score_) {
      reasons.push_back("fitness");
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
        if (jump_xy_m > max_map_odom_jump_m_) {
          reasons.push_back("map_odom_jump");
        }
        if (std::abs(jump_yaw_deg) > max_map_odom_jump_yaw_deg_) {
          reasons.push_back("map_odom_yaw_jump");
        }
      }
    }
    return reasons;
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

  void publish_latest_map_to_odom()
  {
    if (!publish_map_to_odom_ || local_tracking_took_over_.load(std::memory_order_acquire) ||
      !has_localization_ || !tf_broadcaster_)
    {
      return;
    }
    // map->odom 是持续有效的动态 TF，每次重发必须使用当前时间，不能沿用初值或候选的旧时间戳。
    tf_broadcaster_->sendTransform(
      transform_to_msg(latest_map_t_odom_, map_frame_, odom_frame_, now()));
  }

  // TEASER 局部跟踪接管信号：TEASER 收到种子/手动初值/局部跟踪 accept 后，verifier 停发
  // map->odom，把持续发布权交给 TEASER。一次性切换，之后不再恢复（丢失重定位属独立议题）。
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
  double overlap_distance_m_{0.65};
  double min_overlap_ratio_{0.18};
  double max_yaw_correction_deg_{90.0};
  double max_map_odom_roll_pitch_deg_{5.0};
  double max_map_odom_jump_m_{2.5};
  double max_map_odom_jump_yaw_deg_{25.0};
  bool enable_stale_recovery_{false};
  double stale_recovery_timeout_sec_{60.0};
  bool publish_planar_map_to_odom_{true};
  bool constrain_registration_to_ground_vehicle_{true};
  double planar_map_odom_z_{0.0};
  bool publish_map_to_odom_{false};
  bool publish_localization_seed_{false};
  std::string localization_seed_topic_{"/fastlio_nav2/bevplace/local_tracking_seed"};
  std::string local_tracking_status_topic_;
  double map_odom_publish_period_sec_{0.05};
  bool publish_debug_clouds_{true};

  std::mutex source_mutex_;
  Cloud::Ptr latest_source_{new Cloud};
  rclcpp::Time latest_source_stamp_{0, 0, RCL_ROS_TIME};
  std::string latest_source_frame_{"imu_link"};
  Cloud::Ptr global_map_{new Cloud};
  pcl::KdTreeFLANN<Point> global_map_tree_;
  std::unordered_map<std::uint32_t, KeyframeTargetRecord> keyframe_targets_;
  std::unordered_map<std::uint32_t, Cloud::Ptr> keyframe_target_cache_;
  std::mutex candidate_metadata_mutex_;
  std::int64_t latest_candidate_ids_stamp_ns_{-1};
  std::vector<std::uint32_t> latest_candidate_ids_;
  geometry_msgs::msg::PoseArray::SharedPtr pending_candidates_;
  std::int64_t pending_candidates_started_ns_{0};
  std::atomic<bool> has_localization_{false};
  Eigen::Affine3f latest_map_t_odom_{Eigen::Affine3f::Identity()};
  rclcpp::Time latest_map_odom_stamp_{0, 0, RCL_ROS_TIME};
  // 最近一次 accept（BEVPlace 或人工初值）的时刻，用于陈旧恢复判定。
  rclcpp::Time last_accept_time_{0, 0, RCL_ROS_TIME};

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
  rclcpp::spin(std::make_shared<BevplaceRegistrationVerifierNode>());
  rclcpp::shutdown();
  return 0;
}
