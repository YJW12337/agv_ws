#include <fast_gicp/gicp/fast_gicp.hpp>
#include <fast_gicp/gicp/fast_vgicp.hpp>

#include <pcl/common/transforms.h>
#include <pcl/filters/filter.h>
#include <pcl/filters/radius_outlier_removal.h>
#include <pcl/filters/statistical_outlier_removal.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <small_gicp/pcl/pcl_registration.hpp>

#include <Eigen/Geometry>

#include <fastlio_loop_backend/msg/loop_candidate.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <rclcpp/rclcpp.hpp>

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
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <tuple>
#include <unordered_map>
#include <utility>
#include <vector>

namespace
{
using Point = pcl::PointXYZINormal;
using Cloud = pcl::PointCloud<Point>;
using RegistrationPoint = pcl::PointXYZI;
using RegistrationCloud = pcl::PointCloud<RegistrationPoint>;

constexpr double kPi = 3.14159265358979323846;

struct PoseRecord
{
  std::uint32_t id{0};
  double stamp{0.0};
  std::filesystem::path pcd_path;
  Eigen::Vector3d translation{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond rotation{Eigen::Quaterniond::Identity()};
};

struct LoopCandidate
{
  std::uint32_t current_id{0};
  std::uint32_t candidate_id{0};
  double yaw_diff_deg{0.0};
  double sc_distance{0.0};
  std::string current_pcd;
  std::string candidate_pcd;
  std::string source{"scan_context"};
  double descriptor_score{0.0};
  bool has_initial_guess{false};
  Eigen::Affine3f initial_guess{Eigen::Affine3f::Identity()};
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
  double initial_yaw_deg{0.0};
  double raw_residual_translation_m{std::numeric_limits<double>::quiet_NaN()};
  double raw_residual_rotation_deg{std::numeric_limits<double>::quiet_NaN()};
  double btc_initial_correction_translation_m{std::numeric_limits<double>::quiet_NaN()};
  double btc_initial_correction_rotation_deg{std::numeric_limits<double>::quiet_NaN()};
  double sc_initial_correction_translation_m{std::numeric_limits<double>::quiet_NaN()};
  double sc_initial_correction_rotation_deg{std::numeric_limits<double>::quiet_NaN()};
  double registration_time_ms{0.0};
  std::size_t source_points{0};
  std::size_t target_points{0};
  std::string initial_guess_type{"none"};
  Eigen::Matrix4f transform{Eigen::Matrix4f::Identity()};
  RegistrationCloud::Ptr aligned{new RegistrationCloud};
};

struct InitialGuess
{
  std::string type;
  Eigen::Affine3f transform{Eigen::Affine3f::Identity()};
};

struct OverlapMetrics
{
  double source_to_target{0.0};
  double target_to_source{0.0};
  double min_overlap{0.0};
};

std::filesystem::path resolve_path(
  const std::filesystem::path & session_dir, const std::filesystem::path & raw_path)
{
  if (raw_path.is_absolute()) {
    return raw_path;
  }
  return session_dir / raw_path;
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

Eigen::Affine3f pose_to_affine(const geometry_msgs::msg::Pose & pose)
{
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

  Eigen::Affine3f transform = Eigen::Affine3f::Identity();
  transform.linear() = q.toRotationMatrix();
  transform.translation() = Eigen::Vector3f{
    static_cast<float>(pose.position.x),
    static_cast<float>(pose.position.y),
    static_cast<float>(pose.position.z)};
  return transform;
}

Eigen::Affine3f yaw_transform(const double yaw_deg)
{
  Eigen::Affine3f transform = Eigen::Affine3f::Identity();
  transform.linear() =
    Eigen::AngleAxisf(static_cast<float>(yaw_deg * kPi / 180.0), Eigen::Vector3f::UnitZ()).toRotationMatrix();
  return transform;
}

bool is_scan_context_source(const std::string & source)
{
  return source.empty() || source == "scan_context" || source == "scan_context_file";
}

bool is_btc_source(const std::string & source)
{
  // 融合候选仍携带 BTC 的完整粗位姿，因此必须沿用 BTC 的初值保护和时序确认。
  return source == "btc" || source == "btc_reverse_confirmed" || source == "btc_sc_fused";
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

std::unordered_map<std::uint32_t, PoseRecord> load_poses(
  const std::filesystem::path & session_dir, const std::string & poses_file)
{
  const auto poses_path = resolve_path(session_dir, poses_file);
  std::ifstream in(poses_path);
  if (!in) {
    throw std::runtime_error("failed to open poses file: " + poses_path.string());
  }

  std::unordered_map<std::uint32_t, PoseRecord> poses;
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
    poses[pose.id] = std::move(pose);
  }

  return poses;
}

std::vector<LoopCandidate> load_loop_candidates(
  const std::filesystem::path & session_dir, const std::string & loop_candidates_file)
{
  const auto candidates_path = resolve_path(session_dir, loop_candidates_file);
  std::ifstream in(candidates_path);
  if (!in) {
    throw std::runtime_error("failed to open loop candidates file: " + candidates_path.string());
  }

  std::vector<LoopCandidate> candidates;
  std::string line;
  std::size_t line_number = 0;
  while (std::getline(in, line)) {
    ++line_number;
    if (line.empty() || line.front() == '#') {
      continue;
    }

    std::istringstream ss(line);
    LoopCandidate candidate;
    if (!(ss >> candidate.current_id >> candidate.candidate_id >> candidate.yaw_diff_deg >>
      candidate.sc_distance >> candidate.current_pcd >> candidate.candidate_pcd))
    {
      throw std::runtime_error(
        "invalid loop candidate line " + std::to_string(line_number) + " in " + candidates_path.string());
    }
    candidate.source = "scan_context";
    candidate.descriptor_score = candidate.sc_distance;

    std::string source;
    double descriptor_score = 0.0;
    int has_initial_guess = 0;
    if (ss >> source >> descriptor_score >> has_initial_guess) {
      candidate.source = source.empty() ? "unknown" : source;
      candidate.descriptor_score = descriptor_score;
      candidate.has_initial_guess = has_initial_guess != 0;
      if (candidate.has_initial_guess) {
        geometry_msgs::msg::Pose pose;
        if (!(ss >> pose.position.x >> pose.position.y >> pose.position.z >>
          pose.orientation.x >> pose.orientation.y >> pose.orientation.z >> pose.orientation.w))
        {
          throw std::runtime_error(
            "invalid initial guess in loop candidate line " + std::to_string(line_number) +
            " in " + candidates_path.string());
        }
        candidate.initial_guess = pose_to_affine(pose);
      }
    }
    candidates.push_back(std::move(candidate));
  }
  return candidates;
}

Cloud::Ptr load_keyframe_cloud(const PoseRecord & pose)
{
  auto cloud = std::make_shared<Cloud>();
  if (pcl::io::loadPCDFile<Point>(pose.pcd_path.string(), *cloud) != 0) {
    throw std::runtime_error("failed to load valid keyframe PCD: " + pose.pcd_path.string());
  }
  std::vector<int> finite_indices;
  pcl::removeNaNFromPointCloud(*cloud, *cloud, finite_indices);
  return cloud;
}

Cloud::Ptr voxel_downsample(const Cloud::Ptr & input, const double leaf_size)
{
  if (leaf_size <= 0.0 || input->empty()) {
    return input;
  }

  pcl::VoxelGrid<Point> voxel;
  voxel.setInputCloud(input);
  voxel.setLeafSize(
    static_cast<float>(leaf_size), static_cast<float>(leaf_size), static_cast<float>(leaf_size));
  auto output = std::make_shared<Cloud>();
  voxel.filter(*output);
  return output;
}

Cloud::Ptr crop_registration_cloud(
  const Cloud::Ptr & input,
  const bool enable_range_filter,
  const double min_range,
  const double max_range,
  const bool enable_z_filter,
  const double min_z,
  const double max_z)
{
  if (input->empty() || (!enable_range_filter && !enable_z_filter)) {
    return input;
  }

  auto output = std::make_shared<Cloud>();
  output->reserve(input->size());
  const double min_range_sq = min_range * min_range;
  const double max_range_sq = max_range * max_range;

  for (const auto & point : input->points) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
      continue;
    }
    if (enable_range_filter) {
      const double range_sq =
        static_cast<double>(point.x) * static_cast<double>(point.x) +
        static_cast<double>(point.y) * static_cast<double>(point.y);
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

Cloud::Ptr radius_outlier_filter(
  const Cloud::Ptr & input, const double radius, const int min_neighbors)
{
  if (input->empty()) {
    return input;
  }
  pcl::RadiusOutlierRemoval<Point> filter;
  filter.setInputCloud(input);
  filter.setRadiusSearch(radius);
  filter.setMinNeighborsInRadius(min_neighbors);
  auto output = std::make_shared<Cloud>();
  filter.filter(*output);
  return output;
}

Cloud::Ptr statistical_outlier_filter(
  const Cloud::Ptr & input, const int mean_k, const double stddev_mul_thresh)
{
  if (input->empty()) {
    return input;
  }
  pcl::StatisticalOutlierRemoval<Point> filter;
  filter.setInputCloud(input);
  filter.setMeanK(mean_k);
  filter.setStddevMulThresh(stddev_mul_thresh);
  auto output = std::make_shared<Cloud>();
  filter.filter(*output);
  return output;
}

double nearest_overlap_ratio(
  const RegistrationCloud::Ptr & source,
  const RegistrationCloud::Ptr & target,
  const double max_distance)
{
  if (source->empty() || target->empty()) {
    return 0.0;
  }

  pcl::KdTreeFLANN<RegistrationPoint> tree;
  tree.setInputCloud(target);
  std::vector<int> indices(1);
  std::vector<float> distances(1);
  const float max_distance_sq = static_cast<float>(max_distance * max_distance);

  std::size_t inliers = 0;
  for (const auto & point : source->points) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
      continue;
    }
    if (tree.nearestKSearch(point, 1, indices, distances) > 0 && distances.front() <= max_distance_sq) {
      ++inliers;
    }
  }

  return static_cast<double>(inliers) / static_cast<double>(source->size());
}

double bidirectional_overlap(
  const RegistrationCloud::Ptr & aligned_source, const RegistrationCloud::Ptr & target, const double max_distance)
{
  const double source_to_target = nearest_overlap_ratio(aligned_source, target, max_distance);
  const double target_to_source = nearest_overlap_ratio(target, aligned_source, max_distance);
  return std::min(source_to_target, target_to_source);
}

OverlapMetrics bidirectional_overlap_metrics(
  const RegistrationCloud::Ptr & aligned_source, const RegistrationCloud::Ptr & target, const double max_distance)
{
  OverlapMetrics metrics;
  metrics.source_to_target = nearest_overlap_ratio(aligned_source, target, max_distance);
  metrics.target_to_source = nearest_overlap_ratio(target, aligned_source, max_distance);
  metrics.min_overlap = std::min(metrics.source_to_target, metrics.target_to_source);
  return metrics;
}

std::string join_reasons(const std::vector<std::string> & reasons)
{
  if (reasons.empty()) {
    return "accepted";
  }
  std::ostringstream out;
  for (std::size_t i = 0; i < reasons.size(); ++i) {
    if (i > 0) {
      out << ',';
    }
    out << reasons[i];
  }
  return out.str();
}

fast_gicp::RegularizationMethod parse_regularization_method(const std::string & method)
{
  if (method == "NONE") {
    return fast_gicp::RegularizationMethod::NONE;
  }
  if (method == "MIN_EIG") {
    return fast_gicp::RegularizationMethod::MIN_EIG;
  }
  if (method == "NORMALIZED_MIN_EIG") {
    return fast_gicp::RegularizationMethod::NORMALIZED_MIN_EIG;
  }
  if (method == "PLANE") {
    return fast_gicp::RegularizationMethod::PLANE;
  }
  if (method == "FROBENIUS") {
    return fast_gicp::RegularizationMethod::FROBENIUS;
  }
  throw std::runtime_error(
    "invalid fast_gicp_regularization_method: " + method +
    " (valid: NONE, MIN_EIG, NORMALIZED_MIN_EIG, PLANE, FROBENIUS)");
}

fast_gicp::NeighborSearchMethod parse_neighbor_search_method(const std::string & method)
{
  if (method == "DIRECT1") {
    return fast_gicp::NeighborSearchMethod::DIRECT1;
  }
  if (method == "DIRECT7") {
    return fast_gicp::NeighborSearchMethod::DIRECT7;
  }
  if (method == "DIRECT27") {
    return fast_gicp::NeighborSearchMethod::DIRECT27;
  }
  throw std::runtime_error(
    "invalid fast_vgicp_neighbor_search_method: " + method + " (valid: DIRECT1, DIRECT7, DIRECT27)");
}

RegistrationCloud::Ptr to_registration_cloud(const Cloud::Ptr & input)
{
  auto output = std::make_shared<RegistrationCloud>();
  output->reserve(input->size());
  for (const auto & src : input->points) {
    RegistrationPoint dst;
    dst.x = src.x;
    dst.y = src.y;
    dst.z = src.z;
    dst.intensity = src.intensity;
    output->push_back(dst);
  }
  output->width = static_cast<std::uint32_t>(output->size());
  output->height = 1;
  output->is_dense = input->is_dense;
  return output;
}

const char * default_node_name()
{
#ifdef FASTLIO_LOOP_BACKEND_ONLINE_DEFAULT
  return "online_loop_backend_node";
#else
  return "loop_geometric_verifier_node";
#endif
}

bool default_online_mode()
{
#ifdef FASTLIO_LOOP_BACKEND_ONLINE_DEFAULT
  return true;
#else
  return false;
#endif
}

}  // namespace

class LoopGeometricVerifierNode final : public rclcpp::Node
{
public:
  LoopGeometricVerifierNode()
  : Node(default_node_name())
  {
    online_mode_ = declare_parameter<bool>("online_mode", default_online_mode());
    loop_candidate_topic_ =
      declare_parameter<std::string>("loop_candidate_topic", "/fastlio_loop/loop_candidate");
    online_process_period_sec_ = declare_parameter<double>("online_process_period_sec", 0.20);
    max_pending_candidates_ = declare_parameter<int>("max_pending_candidates", 100);
    candidate_retry_limit_ = declare_parameter<int>("candidate_retry_limit", 100);
    online_wait_for_full_current_submap_ =
      declare_parameter<bool>("online_wait_for_full_current_submap", true);

    session_dir_ = declare_parameter<std::string>("session_dir", "mapping_sessions");
    poses_file_ = declare_parameter<std::string>("poses_file", "poses_raw.txt");
    loop_candidates_file_ = declare_parameter<std::string>("loop_candidates_file", "loop_edges.txt");
    verified_output_file_ = declare_parameter<std::string>("verified_output_file", "loop_edges_verified.txt");
    rejected_output_file_ = declare_parameter<std::string>("rejected_output_file", "loop_edges_rejected.txt");
    debug_output_file_ = declare_parameter<std::string>("debug_output_file", "loop_edges_debug.txt");
    source_forward_axis_ = declare_parameter<std::string>("source_forward_axis", "z");
    source_left_axis_ = declare_parameter<std::string>("source_left_axis", "x");
    source_up_axis_ = declare_parameter<std::string>("source_up_axis", "y");
    source_forward_sign_ = declare_parameter<double>("source_forward_sign", 1.0);
    source_left_sign_ = declare_parameter<double>("source_left_sign", 1.0);
    source_up_sign_ = declare_parameter<double>("source_up_sign", 1.0);
    // 兼容旧参数名；新版配置使用显式 forward/left/up 三轴。
    input_vertical_axis_ = declare_parameter<std::string>("input_vertical_axis", "z");
    input_lateral_axis_sign_ = declare_parameter<double>("input_lateral_axis_sign", -1.0);

    submap_half_window_ = declare_parameter<int>("submap_half_window", 5);
    voxel_leaf_size_ = declare_parameter<double>("voxel_leaf_size", 0.30);
    min_source_points_ = declare_parameter<int>("min_source_points", 1000);
    min_target_points_ = declare_parameter<int>("min_target_points", 1000);
    max_sc_distance_ = declare_parameter<double>("max_sc_distance", 0.25);
    enable_registration_range_filter_ = declare_parameter<bool>("enable_registration_range_filter", true);
    registration_min_range_m_ = declare_parameter<double>("registration_min_range_m", 1.0);
    registration_max_range_m_ = declare_parameter<double>("registration_max_range_m", 35.0);
    enable_registration_z_filter_ = declare_parameter<bool>("enable_registration_z_filter", true);
    registration_min_z_m_ = declare_parameter<double>("registration_min_z_m", -8.0);
    registration_max_z_m_ = declare_parameter<double>("registration_max_z_m", 5.0);
    outlier_filter_type_ = declare_parameter<std::string>("outlier_filter_type", "none");
    radius_outlier_radius_m_ = declare_parameter<double>("radius_outlier_radius_m", 0.80);
    radius_outlier_min_neighbors_ = declare_parameter<int>("radius_outlier_min_neighbors", 3);
    statistical_outlier_mean_k_ = declare_parameter<int>("statistical_outlier_mean_k", 20);
    statistical_outlier_stddev_mul_ = declare_parameter<double>("statistical_outlier_stddev_mul", 2.0);

    gicp_max_iterations_ = declare_parameter<int>("gicp_max_iterations", 64);
    gicp_max_correspondence_distance_ = declare_parameter<double>("gicp_max_correspondence_distance", 2.0);
    gicp_transformation_epsilon_ = declare_parameter<double>("gicp_transformation_epsilon", 1e-4);
    gicp_euclidean_fitness_epsilon_ = declare_parameter<double>("gicp_euclidean_fitness_epsilon", 1e-4);
    fitness_score_max_range_ = declare_parameter<double>("fitness_score_max_range", 2.0);
    registration_backend_ = declare_parameter<std::string>("registration_backend", "fast_gicp");
    fast_gicp_num_threads_ = declare_parameter<int>("fast_gicp_num_threads", 0);
    fast_gicp_correspondence_randomness_ = declare_parameter<int>("fast_gicp_correspondence_randomness", 15);
    fast_gicp_regularization_method_ =
      declare_parameter<std::string>("fast_gicp_regularization_method", "NORMALIZED_MIN_EIG");
    fast_vgicp_resolution_ = declare_parameter<double>("fast_vgicp_resolution", 0.50);
    fast_vgicp_neighbor_search_method_ =
      declare_parameter<std::string>("fast_vgicp_neighbor_search_method", "DIRECT7");
    small_gicp_num_threads_ = declare_parameter<int>("small_gicp_num_threads", 0);
    small_gicp_correspondence_randomness_ = declare_parameter<int>("small_gicp_correspondence_randomness", 15);
    small_gicp_rotation_epsilon_ = declare_parameter<double>("small_gicp_rotation_epsilon", 1e-4);
    small_vgicp_resolution_ = declare_parameter<double>("small_vgicp_resolution", 0.50);

    max_fitness_score_ = declare_parameter<double>("max_fitness_score", 0.50);
    overlap_distance_m_ = declare_parameter<double>("overlap_distance_m", 0.50);
    min_overlap_ratio_ = declare_parameter<double>("min_overlap_ratio", 0.35);
    max_translation_m_ = declare_parameter<double>("max_translation_m", 8.0);
    max_z_diff_m_ = declare_parameter<double>("max_z_diff_m", 1.0);
    max_roll_pitch_deg_ = declare_parameter<double>("max_roll_pitch_deg", 10.0);
    max_yaw_correction_deg_ = declare_parameter<double>("max_yaw_correction_deg", 45.0);

    // BTC 专用保护：只围绕完整 BTC 初值做小角度搜索，并限制 GICP 对粗位姿的改变量。
    btc_yaw_perturbation_deg_ = declare_parameter<double>("btc_yaw_perturbation_deg", 5.0);
    btc_yaw_perturbation_steps_ = declare_parameter<int>("btc_yaw_perturbation_steps", 1);
    btc_max_initial_correction_translation_m_ =
      declare_parameter<double>("btc_max_initial_correction_translation_m", 2.0);
    btc_max_initial_correction_rotation_deg_ =
      declare_parameter<double>("btc_max_initial_correction_rotation_deg", 20.0);
    btc_enable_raw_residual_gate_ =
      declare_parameter<bool>("btc_enable_raw_residual_gate", true);
    btc_max_raw_residual_translation_m_ =
      declare_parameter<double>("btc_max_raw_residual_translation_m", 2.0);
    btc_max_raw_residual_rotation_deg_ =
      declare_parameter<double>("btc_max_raw_residual_rotation_deg", 10.0);

    // 连续帧确认：相邻当前帧应指向同一历史区域，并给出一致的全局修正。
    btc_confirmation_count_ = declare_parameter<int>("btc_confirmation_count", 3);
    btc_confirmation_max_current_id_gap_ =
      declare_parameter<int>("btc_confirmation_max_current_id_gap", 2);
    btc_confirmation_candidate_radius_m_ =
      declare_parameter<double>("btc_confirmation_candidate_radius_m", 5.0);
    btc_confirmation_max_correction_translation_m_ =
      declare_parameter<double>("btc_confirmation_max_correction_translation_m", 1.0);
    btc_confirmation_max_correction_rotation_deg_ =
      declare_parameter<double>("btc_confirmation_max_correction_rotation_deg", 8.0);

    // SC 专用保护：平移沿用 raw odom，相对旋转使用 SC yaw，只在量化误差范围内微调。
    sc_yaw_perturbation_deg_ = declare_parameter<double>("sc_yaw_perturbation_deg", 3.0);
    sc_yaw_perturbation_steps_ = declare_parameter<int>("sc_yaw_perturbation_steps", 1);
    sc_max_initial_correction_translation_m_ =
      declare_parameter<double>("sc_max_initial_correction_translation_m", 2.0);
    sc_max_initial_correction_rotation_deg_ =
      declare_parameter<double>("sc_max_initial_correction_rotation_deg", 15.0);

    // SC 与 BTC 分别维护确认状态，避免一个检测器的候选打断另一个检测器的连续性。
    sc_confirmation_count_ = declare_parameter<int>("sc_confirmation_count", 3);
    sc_confirmation_max_current_id_gap_ =
      declare_parameter<int>("sc_confirmation_max_current_id_gap", 2);
    sc_confirmation_candidate_radius_m_ =
      declare_parameter<double>("sc_confirmation_candidate_radius_m", 3.0);
    sc_confirmation_max_correction_translation_m_ =
      declare_parameter<double>("sc_confirmation_max_correction_translation_m", 1.0);
    sc_confirmation_max_correction_rotation_deg_ =
      declare_parameter<double>("sc_confirmation_max_correction_rotation_deg", 8.0);
    sc_high_confidence_confirmation_count_ =
      declare_parameter<int>("sc_high_confidence_confirmation_count", 2);
    sc_high_confidence_max_fitness_ =
      declare_parameter<double>("sc_high_confidence_max_fitness", 0.08);
    sc_high_confidence_min_overlap_ =
      declare_parameter<double>("sc_high_confidence_min_overlap", 0.75);
    sc_high_confidence_max_raw_residual_translation_m_ =
      declare_parameter<double>("sc_high_confidence_max_raw_residual_translation_m", 0.35);
    sc_high_confidence_max_raw_residual_rotation_deg_ =
      declare_parameter<double>("sc_high_confidence_max_raw_residual_rotation_deg", 4.0);

    validate_parameters();
    if (online_mode_) {
      setup_online_mode();
    } else {
      verify_all();
    }
  }

  bool online_mode() const
  {
    return online_mode_;
  }

private:
  struct PendingCandidate
  {
    LoopCandidate candidate;
    int retries{0};
  };

  struct BtcConfirmationObservation
  {
    std::uint32_t current_id{0};
    std::uint32_t candidate_id{0};
    Eigen::Vector3d candidate_position{Eigen::Vector3d::Zero()};
    Eigen::Affine3f world_correction{Eigen::Affine3f::Identity()};
  };

  struct ScConfirmationObservation
  {
    std::uint32_t current_id{0};
    std::uint32_t candidate_id{0};
    Eigen::Vector3d candidate_position{Eigen::Vector3d::Zero()};
    Eigen::Affine3f world_correction{Eigen::Affine3f::Identity()};
    bool high_confidence{false};
  };

  struct ScConfirmationTrack
  {
    std::deque<ScConfirmationObservation> observations;
  };

  void validate_parameters() const
  {
    if (online_process_period_sec_ <= 0.0) {
      throw std::runtime_error("online_process_period_sec must be positive");
    }
    if (max_pending_candidates_ <= 0) {
      throw std::runtime_error("max_pending_candidates must be positive");
    }
    if (candidate_retry_limit_ < 0) {
      throw std::runtime_error("candidate_retry_limit must be non-negative");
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
    if (submap_half_window_ < 0) {
      throw std::runtime_error("submap_half_window must be non-negative");
    }
    if (voxel_leaf_size_ < 0.0) {
      throw std::runtime_error("voxel_leaf_size must be non-negative");
    }
    if (min_source_points_ <= 0 || min_target_points_ <= 0) {
      throw std::runtime_error("min_source_points and min_target_points must be positive");
    }
    if (registration_max_range_m_ <= registration_min_range_m_) {
      throw std::runtime_error("registration_max_range_m must be larger than registration_min_range_m");
    }
    if (registration_max_z_m_ <= registration_min_z_m_) {
      throw std::runtime_error("registration_max_z_m must be larger than registration_min_z_m");
    }
    if (outlier_filter_type_ != "none" && outlier_filter_type_ != "radius" &&
      outlier_filter_type_ != "statistical")
    {
      throw std::runtime_error("outlier_filter_type must be none, radius, or statistical");
    }
    if (radius_outlier_radius_m_ <= 0.0 || radius_outlier_min_neighbors_ <= 0 ||
      statistical_outlier_mean_k_ <= 0 || statistical_outlier_stddev_mul_ <= 0.0)
    {
      throw std::runtime_error("outlier filter parameters must be positive");
    }
    if (gicp_max_iterations_ <= 0) {
      throw std::runtime_error("gicp_max_iterations must be positive");
    }
    if (gicp_max_correspondence_distance_ <= 0.0 || overlap_distance_m_ <= 0.0) {
      throw std::runtime_error("correspondence and overlap distances must be positive");
    }
    if (fast_gicp_num_threads_ < 0) {
      throw std::runtime_error("fast_gicp_num_threads must be >= 0");
    }
    if (fast_gicp_correspondence_randomness_ <= 0) {
      throw std::runtime_error("fast_gicp_correspondence_randomness must be positive");
    }
    if (registration_backend_ != "fast_gicp" && registration_backend_ != "fast_vgicp" &&
      registration_backend_ != "small_gicp" && registration_backend_ != "small_vgicp")
    {
      throw std::runtime_error("registration_backend must be fast_gicp, fast_vgicp, small_gicp, or small_vgicp");
    }
    (void)parse_regularization_method(fast_gicp_regularization_method_);
    if (fast_vgicp_resolution_ <= 0.0) {
      throw std::runtime_error("fast_vgicp_resolution must be positive");
    }
    (void)parse_neighbor_search_method(fast_vgicp_neighbor_search_method_);
    if (small_gicp_num_threads_ < 0) {
      throw std::runtime_error("small_gicp_num_threads must be >= 0");
    }
    if (small_gicp_correspondence_randomness_ <= 0 || small_gicp_rotation_epsilon_ <= 0.0 ||
      small_vgicp_resolution_ <= 0.0)
    {
      throw std::runtime_error("small_gicp parameters must be positive");
    }
    if (btc_yaw_perturbation_deg_ < 0.0 || btc_yaw_perturbation_steps_ < 0 ||
      btc_max_initial_correction_translation_m_ <= 0.0 ||
      btc_max_initial_correction_rotation_deg_ <= 0.0)
    {
      throw std::runtime_error("BTC initial guess protection parameters are invalid");
    }
    if (btc_enable_raw_residual_gate_ &&
      (btc_max_raw_residual_translation_m_ <= 0.0 ||
      btc_max_raw_residual_rotation_deg_ <= 0.0))
    {
      throw std::runtime_error("BTC raw residual protection parameters are invalid");
    }
    if (btc_confirmation_count_ < 2 || btc_confirmation_max_current_id_gap_ <= 0 ||
      btc_confirmation_candidate_radius_m_ <= 0.0 ||
      btc_confirmation_max_correction_translation_m_ <= 0.0 ||
      btc_confirmation_max_correction_rotation_deg_ <= 0.0)
    {
      throw std::runtime_error("BTC confirmation parameters are invalid");
    }
    if (sc_yaw_perturbation_deg_ < 0.0 || sc_yaw_perturbation_steps_ < 0 ||
      sc_max_initial_correction_translation_m_ <= 0.0 ||
      sc_max_initial_correction_rotation_deg_ <= 0.0)
    {
      throw std::runtime_error("SC initial guess protection parameters are invalid");
    }
    if (sc_confirmation_count_ < 2 || sc_confirmation_max_current_id_gap_ <= 0 ||
      sc_confirmation_candidate_radius_m_ <= 0.0 ||
      sc_confirmation_max_correction_translation_m_ <= 0.0 ||
      sc_confirmation_max_correction_rotation_deg_ <= 0.0)
    {
      throw std::runtime_error("SC confirmation parameters are invalid");
    }
    if (sc_high_confidence_confirmation_count_ < 2 ||
      sc_high_confidence_confirmation_count_ > sc_confirmation_count_ ||
      sc_high_confidence_max_fitness_ <= 0.0 ||
      sc_high_confidence_min_overlap_ <= 0.0 || sc_high_confidence_min_overlap_ > 1.0 ||
      sc_high_confidence_max_raw_residual_translation_m_ <= 0.0 ||
      sc_high_confidence_max_raw_residual_rotation_deg_ <= 0.0)
    {
      throw std::runtime_error("SC high-confidence confirmation parameters are invalid");
    }
  }

  void verify_all()
  {
    btc_confirmation_history_.clear();
    sc_confirmation_tracks_.clear();
    const auto session_dir = std::filesystem::path(session_dir_);
    const auto poses = load_poses(session_dir, poses_file_);
    const auto candidates = load_loop_candidates(session_dir, loop_candidates_file_);
    if (poses.empty()) {
      throw std::runtime_error("poses file has no keyframes");
    }
    if (candidates.empty()) {
      RCLCPP_WARN(get_logger(), "No loop candidates found in %s", loop_candidates_file_.c_str());
      // 仍然写三个空表头文件：下游 pose_graph_optimizer 依赖 verified 文件存在。
      // 以前这里直接 return，文件不存在，optimizer 打开失败抛异常 → SIGABRT（exit -6）。
      const auto v_path = resolve_path(session_dir, verified_output_file_);
      const auto r_path = resolve_path(session_dir, rejected_output_file_);
      const auto d_path = resolve_path(session_dir, debug_output_file_);
      std::ofstream v_out(v_path, std::ios::trunc);
      std::ofstream r_out(r_path, std::ios::trunc);
      std::ofstream d_out(d_path, std::ios::trunc);
      if (v_out) { write_verified_header(v_out); }
      if (r_out) { write_rejected_header(r_out); }
      if (d_out) { write_debug_header(d_out); }
      return;
    }

    const auto verified_path = resolve_path(session_dir, verified_output_file_);
    const auto rejected_path = resolve_path(session_dir, rejected_output_file_);
    const auto debug_path = resolve_path(session_dir, debug_output_file_);
    std::ofstream verified_out(verified_path, std::ios::trunc);
    std::ofstream rejected_out(rejected_path, std::ios::trunc);
    std::ofstream debug_out(debug_path, std::ios::trunc);
    if (!verified_out || !rejected_out || !debug_out) {
      throw std::runtime_error("failed to open verifier output files");
    }

    write_verified_header(verified_out);
    write_rejected_header(rejected_out);
    write_debug_header(debug_out);

    std::size_t accepted = 0;
    std::size_t rejected = 0;
    RCLCPP_INFO(
      get_logger(), "Geometric verification: candidates=%zu session=%s backend=%s threads=%d",
      candidates.size(), session_dir.string().c_str(), registration_backend_.c_str(), resolved_registration_threads());
    RCLCPP_INFO(
      get_logger(), "Verifier internal frame axes: forward=%s left=%s up=%s",
      source_forward_axis_.c_str(), source_left_axis_.c_str(), source_up_axis_.c_str());

    for (const auto & candidate : candidates) {
      const auto result = verify_candidate(candidate, poses);
      const auto & attempt = result.first;
      auto reasons = result.second;
      std::string cluster_consistency =
        apply_btc_confirmation(candidate, attempt, poses, reasons);
      if (is_scan_context_source(candidate.source)) {
        cluster_consistency = apply_sc_confirmation(candidate, attempt, poses, reasons);
      }
      write_result(
        candidate, attempt, reasons, cluster_consistency, verified_out, rejected_out);
      write_debug_result(candidate, attempt, reasons, cluster_consistency, debug_out);
      if (reasons.empty()) {
        ++accepted;
      } else {
        ++rejected;
      }
    }

    RCLCPP_INFO(
      get_logger(), "Geometric verification done: accepted=%zu rejected=%zu output=%s",
      accepted, rejected, verified_path.string().c_str());
  }

  struct TransformMetrics
  {
    Rpy rpy;
    double translation_norm{0.0};
    double z{0.0};
    double yaw_correction_deg{0.0};
  };

  TransformMetrics transform_metrics(const Eigen::Matrix4f & transform, const double initial_yaw_deg) const
  {
    TransformMetrics metrics;
    metrics.rpy = rotation_to_rpy(transform.block<3, 3>(0, 0));
    metrics.translation_norm = transform.block<3, 1>(0, 3).norm();
    metrics.z = transform(2, 3);
    metrics.yaw_correction_deg = normalize_degrees(metrics.rpy.yaw_deg - initial_yaw_deg);
    return metrics;
  }

  void write_verified_header(std::ostream & out) const
  {
    out
      << "# current_id candidate_id tx ty tz qx qy qz qw fitness overlap sc_distance "
      << "yaw_diff_deg initial_yaw_deg yaw_correction_deg current_pcd candidate_pcd "
      << "source descriptor_score temporal_confirmation\n";
  }

  void write_rejected_header(std::ostream & out) const
  {
    out
      << "# current_id candidate_id source descriptor_score has_initial_guess reason "
      << "fitness overlap translation_m z_m roll_deg pitch_deg "
      << "yaw_correction_deg sc_distance yaw_diff_deg\n";
  }

  void write_debug_header(std::ostream & out) const
  {
    out
      << "# current_id candidate_id accepted reason source descriptor_score has_initial_guess "
      << "source_points target_points "
      << "fitness overlap overlap_source_to_target overlap_target_to_source "
      << "raw_residual_translation_m raw_residual_rotation_deg registration_time_ms initial_guess_type "
      << "translation_m z_m roll_deg pitch_deg yaw_correction_deg sc_distance yaw_diff_deg "
      << "cluster_consistency btc_initial_correction_translation_m "
      << "btc_initial_correction_rotation_deg sc_initial_correction_translation_m "
      << "sc_initial_correction_rotation_deg current_pcd candidate_pcd\n";
  }

  void write_result(
    const LoopCandidate & candidate,
    const RegistrationAttempt & attempt,
    const std::vector<std::string> & reasons,
    const std::string & temporal_confirmation,
    std::ostream & verified_out,
    std::ostream & rejected_out) const
  {
    const auto metrics = transform_metrics(attempt.transform, attempt.initial_yaw_deg);
    if (reasons.empty()) {
      // 配准和质量判断在内部 z-up 坐标完成；落盘时转回 FAST-LIO 原始坐标，保持 GTSAM 输入兼容。
      const Eigen::Matrix4f output_transform = transform_to_output_frame(attempt.transform);
      const Eigen::Quaternionf q(output_transform.block<3, 3>(0, 0));
      verified_out << candidate.current_id << ' ' << candidate.candidate_id << ' '
                   << std::fixed << std::setprecision(9)
                   << output_transform(0, 3) << ' ' << output_transform(1, 3) << ' ' << output_transform(2, 3) << ' '
                   << q.x() << ' ' << q.y() << ' ' << q.z() << ' ' << q.w() << ' '
                   << std::setprecision(6)
                   << attempt.fitness << ' ' << attempt.overlap << ' ' << candidate.sc_distance << ' '
                   << candidate.yaw_diff_deg << ' ' << attempt.initial_yaw_deg << ' '
                   << metrics.yaw_correction_deg << ' ' << candidate.current_pcd << ' '
                   << candidate.candidate_pcd << ' ' << candidate.source << ' '
                   << candidate.descriptor_score << ' ' << temporal_confirmation << '\n';
    } else {
      rejected_out << candidate.current_id << ' ' << candidate.candidate_id << ' '
                   << candidate.source << ' ' << std::fixed << std::setprecision(6)
                   << candidate.descriptor_score << ' ' << (candidate.has_initial_guess ? 1 : 0) << ' '
                   << join_reasons(reasons) << ' '
                   << attempt.fitness << ' ' << attempt.overlap << ' ' << metrics.translation_norm << ' '
                   << metrics.z << ' ' << metrics.rpy.roll_deg << ' ' << metrics.rpy.pitch_deg << ' '
                   << metrics.yaw_correction_deg << ' ' << candidate.sc_distance << ' '
                   << candidate.yaw_diff_deg << '\n';
    }
  }

  void write_debug_result(
    const LoopCandidate & candidate,
    const RegistrationAttempt & attempt,
    const std::vector<std::string> & reasons,
    const std::string & cluster_consistency,
    std::ostream & debug_out) const
  {
    const auto metrics = transform_metrics(attempt.transform, attempt.initial_yaw_deg);
    debug_out << candidate.current_id << ' ' << candidate.candidate_id << ' '
              << (reasons.empty() ? 1 : 0) << ' ' << join_reasons(reasons) << ' '
              << candidate.source << ' ' << std::fixed << std::setprecision(6)
              << candidate.descriptor_score << ' ' << (candidate.has_initial_guess ? 1 : 0) << ' '
              << attempt.source_points << ' ' << attempt.target_points << ' '
              << attempt.fitness << ' ' << attempt.overlap << ' '
              << attempt.overlap_source_to_target << ' ' << attempt.overlap_target_to_source << ' '
              << attempt.raw_residual_translation_m << ' ' << attempt.raw_residual_rotation_deg << ' '
              << attempt.registration_time_ms << ' ' << attempt.initial_guess_type << ' '
              << metrics.translation_norm << ' ' << metrics.z << ' '
              << metrics.rpy.roll_deg << ' ' << metrics.rpy.pitch_deg << ' '
              << metrics.yaw_correction_deg << ' ' << candidate.sc_distance << ' '
              << candidate.yaw_diff_deg << ' ' << cluster_consistency << ' '
              << attempt.btc_initial_correction_translation_m << ' '
              << attempt.btc_initial_correction_rotation_deg << ' '
              << attempt.sc_initial_correction_translation_m << ' '
              << attempt.sc_initial_correction_rotation_deg << ' '
              << candidate.current_pcd << ' ' << candidate.candidate_pcd << '\n';
  }

  void setup_online_mode()
  {
    candidate_sub_ = create_subscription<fastlio_loop_backend::msg::LoopCandidate>(
      loop_candidate_topic_, rclcpp::QoS(100),
      std::bind(&LoopGeometricVerifierNode::candidate_callback, this, std::placeholders::_1));
    process_timer_ = create_wall_timer(
      std::chrono::duration<double>(online_process_period_sec_),
      std::bind(&LoopGeometricVerifierNode::process_one_pending_candidate, this));

    RCLCPP_INFO(
      get_logger(),
      "Online loop backend: candidates=%s backend=%s threads=%d outputs=(%s, %s, %s)",
      loop_candidate_topic_.c_str(), registration_backend_.c_str(), resolved_registration_threads(),
      verified_output_file_.c_str(), rejected_output_file_.c_str(), debug_output_file_.c_str());
    RCLCPP_INFO(
      get_logger(), "Verifier internal frame axes: forward=%s left=%s up=%s",
      source_forward_axis_.c_str(), source_left_axis_.c_str(), source_up_axis_.c_str());
  }

  void candidate_callback(const fastlio_loop_backend::msg::LoopCandidate::SharedPtr msg)
  {
    try {
      ensure_online_session(msg->session_dir);
    } catch (const std::exception & e) {
      RCLCPP_ERROR(get_logger(), "Failed to prepare online verifier session: %s", e.what());
      return;
    }

    LoopCandidate candidate;
    candidate.current_id = msg->current_id;
    candidate.candidate_id = msg->candidate_id;
    candidate.yaw_diff_deg = msg->yaw_diff_deg;
    candidate.sc_distance = msg->sc_distance;
    candidate.current_pcd = msg->current_pcd_path;
    candidate.candidate_pcd = msg->candidate_pcd_path;
    candidate.source = msg->source.empty() ? "scan_context" : msg->source;
    candidate.descriptor_score = msg->descriptor_score;
    if (candidate.source == "scan_context" && candidate.descriptor_score <= 0.0) {
      candidate.descriptor_score = candidate.sc_distance;
    }
    candidate.has_initial_guess = msg->has_initial_guess;
    if (candidate.has_initial_guess) {
      candidate.initial_guess = pose_to_affine(msg->initial_guess);
    }

    std::lock_guard<std::mutex> lock(online_mutex_);
    if (is_processed_candidate(candidate)) {
      RCLCPP_DEBUG(
        get_logger(), "Skip already processed loop candidate %u -> %u source=%s",
        candidate.current_id, candidate.candidate_id, candidate.source.c_str());
      return;
    }

    if (pending_candidates_.size() >= static_cast<std::size_t>(max_pending_candidates_)) {
      RCLCPP_WARN(
        get_logger(), "Drop loop candidate %u -> %u because pending queue is full (%zu)",
        candidate.current_id, candidate.candidate_id, pending_candidates_.size());
      return;
    }

    pending_candidates_.push_back(PendingCandidate{candidate, 0});
    ++received_online_candidates_;
    RCLCPP_INFO(
      get_logger(),
      "Queued loop candidate: current=%u candidate=%u source=%s yaw_diff=%.1f sc=%.3f score=%.3f init=%s pending=%zu",
      candidate.current_id, candidate.candidate_id, candidate.source.c_str(), candidate.yaw_diff_deg,
      candidate.sc_distance, candidate.descriptor_score, candidate.has_initial_guess ? "true" : "false",
      pending_candidates_.size());
  }

  void process_one_pending_candidate()
  {
    PendingCandidate pending;
    {
      std::lock_guard<std::mutex> lock(online_mutex_);
      if (pending_candidates_.empty() || processing_candidate_) {
        return;
      }
      pending = pending_candidates_.front();
      pending_candidates_.pop_front();
      processing_candidate_ = true;
    }

    const auto finish_processing = [this]() {
      std::lock_guard<std::mutex> lock(online_mutex_);
      processing_candidate_ = false;
    };

    try {
      process_candidate_now(pending);
    } catch (const std::exception & e) {
      retry_or_reject(std::move(pending), e.what());
    }

    finish_processing();
  }

  void process_candidate_now(const PendingCandidate & pending)
  {
    const auto key = candidate_key(pending.candidate);
    {
      std::lock_guard<std::mutex> lock(online_mutex_);
      if (is_processed_candidate(pending.candidate)) {
        return;
      }
    }

    const auto session_dir = std::filesystem::path(session_dir_);
    const auto poses = load_poses(session_dir, poses_file_);
    if (poses.find(pending.candidate.current_id) == poses.end() ||
      poses.find(pending.candidate.candidate_id) == poses.end())
    {
      throw std::runtime_error("candidate pose is not available yet");
    }
    if (online_wait_for_full_current_submap_) {
      const auto latest_id = latest_pose_id(poses);
      const auto required_id =
        pending.candidate.current_id + static_cast<std::uint32_t>(std::max(0, submap_half_window_));
      if (latest_id < required_id) {
        throw std::runtime_error(
          "current submap is not complete yet: latest_id=" + std::to_string(latest_id) +
          " required_id=" + std::to_string(required_id));
      }
    }

    const auto result = verify_candidate(pending.candidate, poses);
    const auto & attempt = result.first;
    auto reasons = result.second;
    std::string cluster_consistency =
      apply_btc_confirmation(pending.candidate, attempt, poses, reasons);
    if (is_scan_context_source(pending.candidate.source)) {
      cluster_consistency = apply_sc_confirmation(pending.candidate, attempt, poses, reasons);
    }

    {
      std::lock_guard<std::mutex> lock(online_mutex_);
      write_result(
        pending.candidate, attempt, reasons, cluster_consistency,
        verified_stream_, rejected_stream_);
      write_debug_result(pending.candidate, attempt, reasons, cluster_consistency, debug_stream_);
      verified_stream_.flush();
      rejected_stream_.flush();
      debug_stream_.flush();
      processed_pairs_.insert(key);
    }

    if (reasons.empty()) {
      ++accepted_online_candidates_;
      RCLCPP_INFO(
        get_logger(),
        "Verified loop accepted: current=%u candidate=%u source=%s fitness=%.3f overlap=%.3f sc=%.3f",
        pending.candidate.current_id, pending.candidate.candidate_id, pending.candidate.source.c_str(),
        attempt.fitness, attempt.overlap, pending.candidate.sc_distance);
    } else {
      ++rejected_online_candidates_;
      const auto metrics = transform_metrics(attempt.transform, attempt.initial_yaw_deg);
      RCLCPP_WARN(
        get_logger(),
        "Verified loop rejected: current=%u candidate=%u source=%s reason=%s fitness=%.3f overlap=%.3f trans=%.2f z=%.2f",
        pending.candidate.current_id, pending.candidate.candidate_id, pending.candidate.source.c_str(),
        join_reasons(reasons).c_str(), attempt.fitness, attempt.overlap, metrics.translation_norm, metrics.z);
    }
  }

  void retry_or_reject(PendingCandidate pending, const std::string & reason)
  {
    ++pending.retries;
    if (pending.retries <= candidate_retry_limit_) {
      std::lock_guard<std::mutex> lock(online_mutex_);
      pending_candidates_.push_back(std::move(pending));
      RCLCPP_DEBUG(get_logger(), "Retry online loop candidate later: %s", reason.c_str());
      return;
    }

    const std::vector<std::string> reasons{"online_retry_failed"};
    RegistrationAttempt attempt;
    {
      std::lock_guard<std::mutex> lock(online_mutex_);
      write_result(
        pending.candidate, attempt, reasons, "online_retry_failed",
        verified_stream_, rejected_stream_);
      write_debug_result(pending.candidate, attempt, reasons, "online_retry_failed", debug_stream_);
      rejected_stream_.flush();
      debug_stream_.flush();
      processed_pairs_.insert(candidate_key(pending.candidate));
    }
    ++rejected_online_candidates_;
    RCLCPP_WARN(
      get_logger(), "Drop loop candidate after retries: current=%u candidate=%u source=%s reason=%s",
      pending.candidate.current_id, pending.candidate.candidate_id, pending.candidate.source.c_str(),
      reason.c_str());
  }

  void ensure_online_session(const std::string & session_dir)
  {
    const auto resolved_session =
      session_dir.empty() ? std::filesystem::path(session_dir_) : std::filesystem::path(session_dir);
    if (resolved_session == active_online_session_dir_) {
      return;
    }

    std::lock_guard<std::mutex> lock(online_mutex_);
    active_online_session_dir_ = resolved_session;
    session_dir_ = active_online_session_dir_.string();
    pending_candidates_.clear();
    btc_confirmation_history_.clear();
    sc_confirmation_tracks_.clear();
    processed_pairs_.clear();
    keyframe_cloud_cache_.clear();
    downsampled_submap_cache_.clear();

    const auto verified_path = resolve_path(active_online_session_dir_, verified_output_file_);
    const auto rejected_path = resolve_path(active_online_session_dir_, rejected_output_file_);
    const auto debug_path = resolve_path(active_online_session_dir_, debug_output_file_);
    const bool verified_needs_header =
      !std::filesystem::exists(verified_path) || std::filesystem::file_size(verified_path) == 0;
    const bool rejected_needs_header =
      !std::filesystem::exists(rejected_path) || std::filesystem::file_size(rejected_path) == 0;
    const bool debug_needs_header =
      !std::filesystem::exists(debug_path) || std::filesystem::file_size(debug_path) == 0;

    load_processed_pairs(verified_path);
    load_processed_pairs(rejected_path);

    verified_stream_.close();
    rejected_stream_.close();
    debug_stream_.close();
    verified_stream_.open(verified_path, std::ios::app);
    rejected_stream_.open(rejected_path, std::ios::app);
    debug_stream_.open(debug_path, std::ios::app);
    if (!verified_stream_ || !rejected_stream_ || !debug_stream_) {
      throw std::runtime_error("failed to open online verifier output files");
    }
    if (verified_needs_header) {
      write_verified_header(verified_stream_);
    }
    if (rejected_needs_header) {
      write_rejected_header(rejected_stream_);
    }
    if (debug_needs_header) {
      write_debug_header(debug_stream_);
    }
    verified_stream_.flush();
    rejected_stream_.flush();
    debug_stream_.flush();

    RCLCPP_INFO(
      get_logger(), "Online loop backend session: %s processed_pairs=%zu",
      active_online_session_dir_.string().c_str(), processed_pairs_.size());
  }

  using CandidateKey = std::tuple<std::uint32_t, std::uint32_t, std::string>;

  CandidateKey candidate_key(const LoopCandidate & candidate) const
  {
    return {candidate.current_id, candidate.candidate_id, candidate.source};
  }

  CandidateKey generic_candidate_key(const LoopCandidate & candidate) const
  {
    return {candidate.current_id, candidate.candidate_id, ""};
  }

  bool is_processed_candidate(const LoopCandidate & candidate) const
  {
    return processed_pairs_.count(candidate_key(candidate)) > 0 ||
           processed_pairs_.count(generic_candidate_key(candidate)) > 0;
  }

  void load_processed_pairs(const std::filesystem::path & path)
  {
    std::ifstream in(path);
    if (!in) {
      return;
    }
    std::string line;
    while (std::getline(in, line)) {
      if (line.empty() || line.front() == '#') {
        continue;
      }
      std::istringstream ss(line);
      std::uint32_t current_id = 0;
      std::uint32_t candidate_id = 0;
      if (ss >> current_id >> candidate_id) {
        // 已有 verified/rejected 文件没有 source 字段，重启后用空 source 作为通配兜底。
        processed_pairs_.insert({current_id, candidate_id, ""});
      }
    }
  }

  std::uint32_t latest_pose_id(const std::unordered_map<std::uint32_t, PoseRecord> & poses) const
  {
    std::uint32_t latest = 0;
    for (const auto & item : poses) {
      latest = std::max(latest, item.first);
    }
    return latest;
  }

  std::pair<RegistrationAttempt, std::vector<std::string>> verify_candidate(
    const LoopCandidate & candidate,
    const std::unordered_map<std::uint32_t, PoseRecord> & poses)
  {
    std::vector<std::string> reasons;
    if (is_btc_source(candidate.source) && !candidate.has_initial_guess) {
      reasons.push_back("missing_btc_initial_guess");
      return {RegistrationAttempt{}, reasons};
    }
    const bool uses_scan_context_distance = is_scan_context_source(candidate.source);
    if (uses_scan_context_distance && candidate.sc_distance > max_sc_distance_) {
      reasons.push_back("sc_distance");
    }

    const auto current_pose_it = poses.find(candidate.current_id);
    const auto candidate_pose_it = poses.find(candidate.candidate_id);
    if (current_pose_it == poses.end() || candidate_pose_it == poses.end()) {
      reasons.push_back("missing_pose");
      return {RegistrationAttempt{}, reasons};
    }

    const auto current_down = downsampled_centered_submap(candidate.current_id, poses);
    const auto candidate_down = downsampled_centered_submap(candidate.candidate_id, poses);

    if (current_down->size() < static_cast<std::size_t>(min_source_points_)) {
      reasons.push_back("source_points");
    }
    if (candidate_down->size() < static_cast<std::size_t>(min_target_points_)) {
      reasons.push_back("target_points");
    }
    if (current_down->empty() || candidate_down->empty()) {
      RegistrationAttempt empty_attempt;
      empty_attempt.source_points = current_down->size();
      empty_attempt.target_points = candidate_down->size();
      return {empty_attempt, reasons};
    }

    const auto start_time = std::chrono::steady_clock::now();
    const auto best = run_best_gicp(candidate, current_down, candidate_down, current_pose_it->second, candidate_pose_it->second);
    auto annotated_best = best;
    annotated_best.registration_time_ms =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start_time).count();
    annotated_best.source_points = current_down->size();
    annotated_best.target_points = candidate_down->size();
    annotate_raw_residual(annotated_best, current_pose_it->second, candidate_pose_it->second);
    annotate_btc_initial_correction(annotated_best, candidate);
    annotate_sc_initial_correction(
      annotated_best, candidate, current_pose_it->second, candidate_pose_it->second);
    const auto metrics = transform_metrics(annotated_best.transform, annotated_best.initial_yaw_deg);

    if (!annotated_best.converged) {
      reasons.push_back("not_converged");
    }
    if (annotated_best.fitness > max_fitness_score_) {
      reasons.push_back("fitness");
    }
    if (annotated_best.overlap < min_overlap_ratio_) {
      reasons.push_back("overlap");
    }
    if (metrics.translation_norm > max_translation_m_) {
      reasons.push_back("translation");
    }
    if (std::abs(metrics.z) > max_z_diff_m_) {
      reasons.push_back("z");
    }
    if (std::abs(metrics.rpy.roll_deg) > max_roll_pitch_deg_ ||
      std::abs(metrics.rpy.pitch_deg) > max_roll_pitch_deg_)
    {
      reasons.push_back("roll_pitch");
    }
    if (std::abs(metrics.yaw_correction_deg) > max_yaw_correction_deg_) {
      reasons.push_back("yaw_correction");
    }
    if (is_btc_source(candidate.source)) {
      if (!std::isfinite(annotated_best.btc_initial_correction_translation_m) ||
        !std::isfinite(annotated_best.btc_initial_correction_rotation_deg))
      {
        reasons.push_back("btc_initial_correction_invalid");
      } else {
        if (annotated_best.btc_initial_correction_translation_m >
          btc_max_initial_correction_translation_m_)
        {
          reasons.push_back("btc_initial_translation_correction");
        }
        if (annotated_best.btc_initial_correction_rotation_deg >
          btc_max_initial_correction_rotation_deg_)
        {
          reasons.push_back("btc_initial_rotation_correction");
        }
      }

      // BTC 的连续帧确认只能证明错误匹配是否稳定，不能证明历史地点正确。
      // 因此先用 raw 轨迹作绝对安全门，失败候选不会进入时序缓存。
      if (btc_enable_raw_residual_gate_) {
        if (!std::isfinite(annotated_best.raw_residual_translation_m) ||
          !std::isfinite(annotated_best.raw_residual_rotation_deg))
        {
          reasons.push_back("btc_raw_residual_invalid");
        } else {
          if (annotated_best.raw_residual_translation_m >
            btc_max_raw_residual_translation_m_)
          {
            reasons.push_back("btc_raw_residual_translation");
          }
          if (annotated_best.raw_residual_rotation_deg >
            btc_max_raw_residual_rotation_deg_)
          {
            reasons.push_back("btc_raw_residual_rotation");
          }
        }
      }
    }
    if (is_scan_context_source(candidate.source)) {
      if (!std::isfinite(annotated_best.sc_initial_correction_translation_m) ||
        !std::isfinite(annotated_best.sc_initial_correction_rotation_deg))
      {
        reasons.push_back("sc_initial_correction_invalid");
      } else {
        if (annotated_best.sc_initial_correction_translation_m >
          sc_max_initial_correction_translation_m_)
        {
          reasons.push_back("sc_initial_translation_correction");
        }
        if (annotated_best.sc_initial_correction_rotation_deg >
          sc_max_initial_correction_rotation_deg_)
        {
          reasons.push_back("sc_initial_rotation_correction");
        }
      }
    }

    return {annotated_best, reasons};
  }

  void annotate_btc_initial_correction(
    RegistrationAttempt & attempt,
    const LoopCandidate & candidate) const
  {
    if (!is_btc_source(candidate.source) || !candidate.has_initial_guess) {
      return;
    }
    Eigen::Affine3f estimated = Eigen::Affine3f::Identity();
    estimated.matrix() = attempt.transform;
    const Eigen::Affine3f initial = transform_to_internal_frame(candidate.initial_guess);
    const Eigen::Affine3f delta = initial.inverse() * estimated;
    attempt.btc_initial_correction_translation_m = delta.translation().norm();
    attempt.btc_initial_correction_rotation_deg =
      rad_to_deg(Eigen::AngleAxisf(delta.rotation()).angle());
  }

  Eigen::Affine3f make_sc_initial_guess(
    const LoopCandidate & candidate,
    const PoseRecord & current_pose,
    const PoseRecord & candidate_pose) const
  {
    // 子图配准方向为 candidate_T_current。raw odom 提供平移；SC 将历史描述子右移
    // yaw_diff 后与当前描述子对齐，因此 current->candidate 的旋转应取 -yaw_diff。
    const Eigen::Affine3f raw_candidate_t_current_input =
      pose_to_affine(candidate_pose).inverse() * pose_to_affine(current_pose);
    Eigen::Affine3f initial = transform_to_internal_frame(raw_candidate_t_current_input);
    initial.linear() = yaw_transform(-candidate.yaw_diff_deg).linear();
    return initial;
  }

  void annotate_sc_initial_correction(
    RegistrationAttempt & attempt,
    const LoopCandidate & candidate,
    const PoseRecord & current_pose,
    const PoseRecord & candidate_pose) const
  {
    if (!is_scan_context_source(candidate.source)) {
      return;
    }
    Eigen::Affine3f estimated = Eigen::Affine3f::Identity();
    estimated.matrix() = attempt.transform;
    const Eigen::Affine3f initial =
      make_sc_initial_guess(candidate, current_pose, candidate_pose);
    const Eigen::Affine3f delta = initial.inverse() * estimated;
    attempt.sc_initial_correction_translation_m = delta.translation().norm();
    attempt.sc_initial_correction_rotation_deg =
      rad_to_deg(Eigen::AngleAxisf(delta.rotation()).angle());
  }

  void annotate_raw_residual(
    RegistrationAttempt & attempt,
    const PoseRecord & current_pose,
    const PoseRecord & candidate_pose) const
  {
    Eigen::Affine3f estimated = Eigen::Affine3f::Identity();
    estimated.matrix() = attempt.transform;
    const Eigen::Affine3f raw_candidate_t_current_input =
      pose_to_affine(candidate_pose).inverse() * pose_to_affine(current_pose);
    const Eigen::Affine3f raw_candidate_t_current =
      transform_to_internal_frame(raw_candidate_t_current_input);
    const Eigen::Affine3f delta = estimated.inverse() * raw_candidate_t_current;
    attempt.raw_residual_translation_m = delta.translation().norm();
    attempt.raw_residual_rotation_deg = rad_to_deg(Eigen::AngleAxisf(delta.rotation()).angle());
  }

  Eigen::Matrix4f input_to_internal_homogeneous() const
  {
    return homogeneous_remap(input_to_internal_matrix(
      source_forward_axis_, source_forward_sign_,
      source_left_axis_, source_left_sign_,
      source_up_axis_, source_up_sign_));
  }

  Eigen::Affine3f transform_to_internal_frame(const Eigen::Affine3f & transform) const
  {
    Eigen::Affine3f converted = Eigen::Affine3f::Identity();
    const Eigen::Matrix4f remap = input_to_internal_homogeneous();
    converted.matrix() = remap * transform.matrix() * remap.inverse();
    return converted;
  }

  Eigen::Matrix4f transform_to_output_frame(const Eigen::Matrix4f & transform) const
  {
    const Eigen::Matrix4f remap = input_to_internal_homogeneous();
    return remap.inverse() * transform * remap;
  }

  std::string apply_btc_confirmation(
    const LoopCandidate & candidate,
    const RegistrationAttempt & attempt,
    const std::unordered_map<std::uint32_t, PoseRecord> & poses,
    std::vector<std::string> & reasons)
  {
    if (!is_btc_source(candidate.source)) {
      return "not_required";
    }
    // 融合节点已经用累计路程和候选倒序完成至少 4 帧反向序列确认。
    // 这里只保留几何/raw 安全门，避免事件级代表边再次被 3 帧门重复拒绝。
    if (candidate.source == "btc_reverse_confirmed") {
      return reasons.empty() ? "btc_reverse_confirmed_by_fusion" : "geometry_failed";
    }
    if (!reasons.empty()) {
      btc_confirmation_history_.clear();
      return "geometry_failed";
    }

    const auto current_pose_it = poses.find(candidate.current_id);
    const auto candidate_pose_it = poses.find(candidate.candidate_id);
    if (current_pose_it == poses.end() || candidate_pose_it == poses.end()) {
      btc_confirmation_history_.clear();
      reasons.push_back("cluster_missing_pose");
      return "missing_pose";
    }

    Eigen::Affine3f candidate_t_current = Eigen::Affine3f::Identity();
    candidate_t_current.matrix() = transform_to_output_frame(attempt.transform);
    const Eigen::Affine3f world_t_current_from_loop =
      pose_to_affine(candidate_pose_it->second) * candidate_t_current;
    const Eigen::Affine3f world_correction =
      world_t_current_from_loop * pose_to_affine(current_pose_it->second).inverse();

    bool consistent = !btc_confirmation_history_.empty();
    if (consistent) {
      const auto & previous = btc_confirmation_history_.back();
      const bool current_is_consecutive =
        candidate.current_id > previous.current_id &&
        candidate.current_id - previous.current_id <=
        static_cast<std::uint32_t>(btc_confirmation_max_current_id_gap_);
      const double candidate_distance =
        (candidate_pose_it->second.translation - previous.candidate_position).norm();
      consistent = current_is_consecutive && candidate_distance <= btc_confirmation_candidate_radius_m_;
    }

    if (consistent) {
      for (const auto & observation : btc_confirmation_history_) {
        const Eigen::Affine3f delta = observation.world_correction.inverse() * world_correction;
        const double translation_delta = delta.translation().norm();
        const double rotation_delta_deg =
          rad_to_deg(Eigen::AngleAxisf(delta.rotation()).angle());
        if (translation_delta > btc_confirmation_max_correction_translation_m_ ||
          rotation_delta_deg > btc_confirmation_max_correction_rotation_deg_)
        {
          consistent = false;
          break;
        }
      }
    }

    if (!consistent) {
      btc_confirmation_history_.clear();
    }
    btc_confirmation_history_.push_back(BtcConfirmationObservation{
      candidate.current_id,
      candidate.candidate_id,
      candidate_pose_it->second.translation,
      world_correction});
    while (btc_confirmation_history_.size() > static_cast<std::size_t>(btc_confirmation_count_)) {
      btc_confirmation_history_.pop_front();
    }

    std::ostringstream status;
    if (btc_confirmation_history_.size() < static_cast<std::size_t>(btc_confirmation_count_)) {
      reasons.push_back("cluster_unconfirmed");
      status << (consistent ? "pending_" : "reset_pending_")
             << btc_confirmation_history_.size() << "_of_" << btc_confirmation_count_;
    } else {
      status << "confirmed_" << btc_confirmation_history_.size() << "_of_" << btc_confirmation_count_;
    }
    return status.str();
  }

  bool sc_track_is_consistent(
    const ScConfirmationTrack & track,
    const LoopCandidate & candidate,
    const Eigen::Vector3d & candidate_position,
    const Eigen::Affine3f & world_correction,
    double & score) const
  {
    if (track.observations.empty()) {
      return false;
    }
    const auto & previous = track.observations.back();
    const bool current_is_consecutive =
      candidate.current_id > previous.current_id &&
      candidate.current_id - previous.current_id <=
      static_cast<std::uint32_t>(sc_confirmation_max_current_id_gap_);
    const double candidate_distance =
      (candidate_position - previous.candidate_position).norm();
    if (!current_is_consecutive || candidate_distance > sc_confirmation_candidate_radius_m_) {
      return false;
    }

    double max_translation_delta = 0.0;
    double max_rotation_delta_deg = 0.0;
    for (const auto & observation : track.observations) {
      const Eigen::Affine3f delta = observation.world_correction.inverse() * world_correction;
      max_translation_delta = std::max(
        max_translation_delta, static_cast<double>(delta.translation().norm()));
      max_rotation_delta_deg = std::max(
        max_rotation_delta_deg,
        rad_to_deg(Eigen::AngleAxisf(delta.rotation()).angle()));
    }
    if (max_translation_delta > sc_confirmation_max_correction_translation_m_ ||
      max_rotation_delta_deg > sc_confirmation_max_correction_rotation_deg_)
    {
      return false;
    }

    // 多个 top-K 候选同时存在时，优先延续历史位置和全局修正最接近的轨迹。
    score = candidate_distance + max_translation_delta + 0.05 * max_rotation_delta_deg;
    return true;
  }

  bool is_sc_high_confidence_attempt(const RegistrationAttempt & attempt) const
  {
    return attempt.converged &&
           attempt.fitness <= sc_high_confidence_max_fitness_ &&
           attempt.overlap >= sc_high_confidence_min_overlap_ &&
           std::isfinite(attempt.raw_residual_translation_m) &&
           std::isfinite(attempt.raw_residual_rotation_deg) &&
           attempt.raw_residual_translation_m <=
           sc_high_confidence_max_raw_residual_translation_m_ &&
           attempt.raw_residual_rotation_deg <=
           sc_high_confidence_max_raw_residual_rotation_deg_;
  }

  std::string apply_sc_confirmation(
    const LoopCandidate & candidate,
    const RegistrationAttempt & attempt,
    const std::unordered_map<std::uint32_t, PoseRecord> & poses,
    std::vector<std::string> & reasons)
  {
    if (!is_scan_context_source(candidate.source)) {
      return "not_required";
    }

    // 只清理已经无法与当前帧连续的轨迹；某个 top-K 候选几何失败时，不能误删同帧其他候选的状态。
    sc_confirmation_tracks_.erase(
      std::remove_if(
        sc_confirmation_tracks_.begin(), sc_confirmation_tracks_.end(),
        [this, &candidate](const ScConfirmationTrack & track) {
          if (track.observations.empty()) {
            return true;
          }
          const auto previous_id = track.observations.back().current_id;
          return candidate.current_id > previous_id &&
                 candidate.current_id - previous_id >
                 static_cast<std::uint32_t>(sc_confirmation_max_current_id_gap_);
        }),
      sc_confirmation_tracks_.end());

    if (!reasons.empty()) {
      return "sc_geometry_failed";
    }

    const auto current_pose_it = poses.find(candidate.current_id);
    const auto candidate_pose_it = poses.find(candidate.candidate_id);
    if (current_pose_it == poses.end() || candidate_pose_it == poses.end()) {
      reasons.push_back("sc_cluster_missing_pose");
      return "sc_missing_pose";
    }

    Eigen::Affine3f candidate_t_current = Eigen::Affine3f::Identity();
    candidate_t_current.matrix() = transform_to_output_frame(attempt.transform);
    const Eigen::Affine3f world_t_current_from_loop =
      pose_to_affine(candidate_pose_it->second) * candidate_t_current;
    const Eigen::Affine3f world_correction =
      world_t_current_from_loop * pose_to_affine(current_pose_it->second).inverse();

    std::size_t best_track_index = sc_confirmation_tracks_.size();
    double best_track_score = std::numeric_limits<double>::infinity();
    for (std::size_t index = 0; index < sc_confirmation_tracks_.size(); ++index) {
      double track_score = std::numeric_limits<double>::infinity();
      if (sc_track_is_consistent(
          sc_confirmation_tracks_[index], candidate, candidate_pose_it->second.translation,
          world_correction, track_score) && track_score < best_track_score)
      {
        best_track_index = index;
        best_track_score = track_score;
      }
    }

    const bool extended_existing_track = best_track_index < sc_confirmation_tracks_.size();
    if (!extended_existing_track) {
      sc_confirmation_tracks_.push_back(ScConfirmationTrack{});
      best_track_index = sc_confirmation_tracks_.size() - 1;
    }

    auto & track = sc_confirmation_tracks_[best_track_index];
    track.observations.push_back(ScConfirmationObservation{
      candidate.current_id,
      candidate.candidate_id,
      candidate_pose_it->second.translation,
      world_correction,
      is_sc_high_confidence_attempt(attempt)});
    while (track.observations.size() > static_cast<std::size_t>(sc_confirmation_count_)) {
      track.observations.pop_front();
    }

    bool high_confidence_confirmed =
      track.observations.size() >=
      static_cast<std::size_t>(sc_high_confidence_confirmation_count_);
    if (high_confidence_confirmed) {
      int checked = 0;
      for (auto it = track.observations.rbegin();
        it != track.observations.rend() && checked < sc_high_confidence_confirmation_count_;
        ++it, ++checked)
      {
        if (!it->high_confidence) {
          high_confidence_confirmed = false;
          break;
        }
      }
    }
    const bool regular_confirmed =
      track.observations.size() >= static_cast<std::size_t>(sc_confirmation_count_);

    std::ostringstream status;
    if (!regular_confirmed && !high_confidence_confirmed) {
      reasons.push_back("sc_cluster_unconfirmed");
      status << (extended_existing_track ? "sc_pending_" : "sc_new_pending_")
             << track.observations.size() << "_of_" << sc_confirmation_count_
             << "_tracks_" << sc_confirmation_tracks_.size();
    } else if (high_confidence_confirmed && !regular_confirmed) {
      status << "sc_high_confidence_confirmed_"
             << sc_high_confidence_confirmation_count_ << "_of_"
             << sc_high_confidence_confirmation_count_
             << "_tracks_" << sc_confirmation_tracks_.size();
    } else {
      status << "sc_confirmed_" << track.observations.size() << "_of_"
             << sc_confirmation_count_ << "_tracks_" << sc_confirmation_tracks_.size();
    }
    return status.str();
  }

  Cloud::Ptr transform_cloud_to_internal_frame(const Cloud::Ptr & cloud) const
  {
    auto converted = std::make_shared<Cloud>();
    const Eigen::Matrix4f remap = input_to_internal_homogeneous();
    pcl::transformPointCloudWithNormals(*cloud, *converted, remap);
    return converted;
  }

  Cloud::Ptr build_centered_submap(
    const std::uint32_t center_id,
    const std::unordered_map<std::uint32_t, PoseRecord> & poses) const
  {
    const auto center_it = poses.find(center_id);
    if (center_it == poses.end()) {
      throw std::runtime_error("missing center pose: " + std::to_string(center_id));
    }

    const Eigen::Affine3f world_to_center = pose_to_affine(center_it->second).inverse();
    auto submap = std::make_shared<Cloud>();
    const int center = static_cast<int>(center_id);
    const int begin = std::max(0, center - submap_half_window_);
    const int end = center + submap_half_window_;

    for (int id = begin; id <= end; ++id) {
      const auto pose_it = poses.find(static_cast<std::uint32_t>(id));
      if (pose_it == poses.end()) {
        continue;
      }

      const auto cloud = cached_keyframe_cloud(pose_it->second);
      Cloud transformed;
      const Eigen::Affine3f keyframe_to_center = world_to_center * pose_to_affine(pose_it->second);
      pcl::transformPointCloudWithNormals(*cloud, transformed, keyframe_to_center);
      *submap += transformed;
    }

    return submap;
  }

  Cloud::Ptr cached_keyframe_cloud(const PoseRecord & pose) const
  {
    const auto cached = keyframe_cloud_cache_.find(pose.id);
    if (cached != keyframe_cloud_cache_.end()) {
      return cached->second;
    }

    auto cloud = load_keyframe_cloud(pose);
    keyframe_cloud_cache_.emplace(pose.id, cloud);
    return cloud;
  }

  Cloud::Ptr downsampled_centered_submap(
    const std::uint32_t center_id,
    const std::unordered_map<std::uint32_t, PoseRecord> & poses) const
  {
    const auto cached = downsampled_submap_cache_.find(center_id);
    if (cached != downsampled_submap_cache_.end()) {
      return cached->second;
    }

    auto submap = build_centered_submap(center_id, poses);
    auto preprocessed = preprocess_registration_submap(submap);
    downsampled_submap_cache_.emplace(center_id, preprocessed);
    return preprocessed;
  }

  Cloud::Ptr preprocess_registration_submap(const Cloud::Ptr & submap) const
  {
    auto internal_submap = transform_cloud_to_internal_frame(submap);
    auto filtered = crop_registration_cloud(
      internal_submap,
      enable_registration_range_filter_,
      registration_min_range_m_,
      registration_max_range_m_,
      enable_registration_z_filter_,
      registration_min_z_m_,
      registration_max_z_m_);

    filtered = voxel_downsample(filtered, voxel_leaf_size_);

    if (outlier_filter_type_ == "radius") {
      filtered = radius_outlier_filter(filtered, radius_outlier_radius_m_, radius_outlier_min_neighbors_);
    } else if (outlier_filter_type_ == "statistical") {
      filtered = statistical_outlier_filter(
        filtered, statistical_outlier_mean_k_, statistical_outlier_stddev_mul_);
    }
    return filtered;
  }

  RegistrationAttempt run_best_gicp(
    const LoopCandidate & candidate,
    const Cloud::Ptr & current_submap,
    const Cloud::Ptr & candidate_submap,
    const PoseRecord & current_pose,
    const PoseRecord & candidate_pose) const
  {
    std::vector<InitialGuess> initial_guesses;
    const auto add_initial_guess = [&initial_guesses](const std::string & type, const Eigen::Affine3f & guess) {
      for (const auto & existing : initial_guesses) {
        if ((existing.transform.matrix() - guess.matrix()).norm() < 1e-3f) {
          return;
        }
      }
      initial_guesses.push_back(InitialGuess{type, guess});
    };
    if (is_btc_source(candidate.source)) {
      // BTC 已经输出完整的粗配准位姿。这里只在该位姿附近做小范围 yaw 搜索，
      // 禁止 identity/raw_relative 把错误候选吸附到室内重复平面。
      const Eigen::Affine3f btc_initial = transform_to_internal_frame(candidate.initial_guess);
      add_initial_guess("btc_initial", btc_initial);
      for (int step = 1; step <= btc_yaw_perturbation_steps_; ++step) {
        const double delta_deg = btc_yaw_perturbation_deg_ * static_cast<double>(step);
        for (const double sign : {-1.0, 1.0}) {
          Eigen::Affine3f perturbed = btc_initial;
          const Eigen::Matrix3f yaw_delta =
            Eigen::AngleAxisf(
            static_cast<float>(sign * delta_deg * kPi / 180.0), Eigen::Vector3f::UnitZ()).toRotationMatrix();
          perturbed.linear() = yaw_delta * btc_initial.linear();
          std::ostringstream type;
          type << "btc_initial_yaw_" << (sign > 0.0 ? "plus_" : "minus_") << delta_deg;
          add_initial_guess(type.str(), perturbed);
        }
      }
    } else if (is_scan_context_source(candidate.source)) {
      // SC 只负责相对朝向，raw odom 只提供两帧原点之间的平移。禁止 identity、
      // 反号 SC yaw 和裸 raw_relative 在重复走廊中形成与描述子不一致的自由兜底。
      const Eigen::Affine3f sc_initial =
        make_sc_initial_guess(candidate, current_pose, candidate_pose);
      add_initial_guess("sc_raw_translation_yaw", sc_initial);
      for (int step = 1; step <= sc_yaw_perturbation_steps_; ++step) {
        const double delta_deg = sc_yaw_perturbation_deg_ * static_cast<double>(step);
        for (const double sign : {-1.0, 1.0}) {
          Eigen::Affine3f perturbed = sc_initial;
          const Eigen::Matrix3f yaw_delta =
            Eigen::AngleAxisf(
            static_cast<float>(sign * delta_deg * kPi / 180.0), Eigen::Vector3f::UnitZ()).toRotationMatrix();
          perturbed.linear() = yaw_delta * sc_initial.linear();
          std::ostringstream type;
          type << "sc_raw_translation_yaw_" << (sign > 0.0 ? "plus_" : "minus_") << delta_deg;
          add_initial_guess(type.str(), perturbed);
        }
      }
    } else {
      if (candidate.has_initial_guess) {
        add_initial_guess(candidate.source + "_initial", transform_to_internal_frame(candidate.initial_guess));
      }
      const std::string yaw_guess_prefix = candidate.source;
      add_initial_guess(yaw_guess_prefix + "_yaw", yaw_transform(candidate.yaw_diff_deg));
      add_initial_guess("neg_" + yaw_guess_prefix + "_yaw", yaw_transform(-candidate.yaw_diff_deg));
      add_initial_guess("identity", Eigen::Affine3f::Identity());
      add_initial_guess(
        "raw_relative",
        transform_to_internal_frame(pose_to_affine(candidate_pose).inverse() * pose_to_affine(current_pose)));
    }

    const auto current_registration = to_registration_cloud(current_submap);
    const auto candidate_registration = to_registration_cloud(candidate_submap);

    if (registration_backend_ == "fast_gicp") {
      fast_gicp::FastGICP<RegistrationPoint, RegistrationPoint> gicp;
      configure_fast_gicp(gicp, current_registration, candidate_registration);
      return run_initial_guesses(gicp, initial_guesses, candidate_registration);
    }

    if (registration_backend_ == "fast_vgicp") {
      fast_gicp::FastVGICP<RegistrationPoint, RegistrationPoint> vgicp;
      configure_fast_gicp(vgicp, current_registration, candidate_registration);
      vgicp.setResolution(fast_vgicp_resolution_);
      vgicp.setNeighborSearchMethod(parse_neighbor_search_method(fast_vgicp_neighbor_search_method_));
      return run_initial_guesses(vgicp, initial_guesses, candidate_registration);
    }

    small_gicp::RegistrationPCL<RegistrationPoint, RegistrationPoint> small_gicp;
    configure_small_gicp(small_gicp, current_registration, candidate_registration);
    small_gicp.setRegistrationType(registration_backend_ == "small_vgicp" ? "VGICP" : "GICP");
    if (registration_backend_ == "small_vgicp") {
      small_gicp.setVoxelResolution(small_vgicp_resolution_);
    }
    return run_initial_guesses(small_gicp, initial_guesses, candidate_registration);
  }

  template<typename RegistrationT>
  void configure_fast_gicp(
    RegistrationT & gicp,
    const RegistrationCloud::Ptr & source,
    const RegistrationCloud::Ptr & target) const
  {
    gicp.setInputSource(source);
    gicp.setInputTarget(target);
    gicp.setMaximumIterations(gicp_max_iterations_);
    gicp.setMaxCorrespondenceDistance(gicp_max_correspondence_distance_);
    gicp.setTransformationEpsilon(gicp_transformation_epsilon_);
    gicp.setEuclideanFitnessEpsilon(gicp_euclidean_fitness_epsilon_);
    gicp.setNumThreads(resolved_fast_gicp_threads());
    gicp.setCorrespondenceRandomness(fast_gicp_correspondence_randomness_);
    gicp.setRegularizationMethod(parse_regularization_method(fast_gicp_regularization_method_));
  }

  void configure_small_gicp(
    small_gicp::RegistrationPCL<RegistrationPoint, RegistrationPoint> & gicp,
    const RegistrationCloud::Ptr & source,
    const RegistrationCloud::Ptr & target) const
  {
    gicp.setInputSource(source);
    gicp.setInputTarget(target);
    gicp.setMaximumIterations(gicp_max_iterations_);
    gicp.setMaxCorrespondenceDistance(gicp_max_correspondence_distance_);
    gicp.setTransformationEpsilon(gicp_transformation_epsilon_);
    gicp.setEuclideanFitnessEpsilon(gicp_euclidean_fitness_epsilon_);
    gicp.setRotationEpsilon(small_gicp_rotation_epsilon_);
    gicp.setNumThreads(resolved_small_gicp_threads());
    gicp.setCorrespondenceRandomness(small_gicp_correspondence_randomness_);
    gicp.setVerbosity(false);
  }

  template<typename RegistrationT>
  RegistrationAttempt run_initial_guesses(
    RegistrationT & gicp,
    const std::vector<InitialGuess> & initial_guesses,
    const RegistrationCloud::Ptr & candidate_registration) const
  {
    RegistrationAttempt best;
    for (const auto & initial : initial_guesses) {
      auto attempt = run_gicp_once(gicp, initial.transform);
      attempt.initial_guess_type = initial.type;
      attempt.initial_yaw_deg = rotation_to_rpy(initial.transform.rotation()).yaw_deg;
      const auto overlap_metrics =
        bidirectional_overlap_metrics(attempt.aligned, candidate_registration, overlap_distance_m_);
      attempt.overlap_source_to_target = overlap_metrics.source_to_target;
      attempt.overlap_target_to_source = overlap_metrics.target_to_source;
      attempt.overlap = overlap_metrics.min_overlap;

      const bool better = attempt.converged && (!best.converged || attempt.fitness < best.fitness);
      const bool fallback_better = !best.converged && attempt.fitness < best.fitness;
      if (better || fallback_better) {
        best = std::move(attempt);
      }
    }
    return best;
  }

  template<typename RegistrationT>
  RegistrationAttempt run_gicp_once(
    RegistrationT & gicp,
    const Eigen::Affine3f & initial_guess) const
  {
    RegistrationAttempt attempt;
    attempt.aligned = std::make_shared<RegistrationCloud>();
    gicp.align(*attempt.aligned, initial_guess.matrix());
    attempt.converged = gicp.hasConverged();
    attempt.transform = gicp.getFinalTransformation();
    attempt.fitness = gicp.getFitnessScore(fitness_score_max_range_);
    return attempt;
  }

  int resolved_fast_gicp_threads() const
  {
    if (fast_gicp_num_threads_ > 0) {
      return fast_gicp_num_threads_;
    }
    const auto hardware_threads = std::thread::hardware_concurrency();
    return hardware_threads > 0 ? static_cast<int>(hardware_threads) : 4;
  }

  int resolved_small_gicp_threads() const
  {
    if (small_gicp_num_threads_ > 0) {
      return small_gicp_num_threads_;
    }
    return resolved_fast_gicp_threads();
  }

  int resolved_registration_threads() const
  {
    if (registration_backend_ == "small_gicp" || registration_backend_ == "small_vgicp") {
      return resolved_small_gicp_threads();
    }
    return resolved_fast_gicp_threads();
  }

  std::string session_dir_;
  bool online_mode_{false};
  std::string loop_candidate_topic_;
  double online_process_period_sec_{0.20};
  int max_pending_candidates_{100};
  int candidate_retry_limit_{100};
  bool online_wait_for_full_current_submap_{true};
  std::string poses_file_;
  std::string loop_candidates_file_;
  std::string verified_output_file_;
  std::string rejected_output_file_;
  std::string debug_output_file_;
  std::string source_forward_axis_{"z"};
  std::string source_left_axis_{"x"};
  std::string source_up_axis_{"y"};
  double source_forward_sign_{1.0};
  double source_left_sign_{1.0};
  double source_up_sign_{1.0};
  std::string input_vertical_axis_{"z"};
  double input_lateral_axis_sign_{-1.0};

  int submap_half_window_{5};
  double voxel_leaf_size_{0.30};
  int min_source_points_{1000};
  int min_target_points_{1000};
  double max_sc_distance_{0.25};
  bool enable_registration_range_filter_{true};
  double registration_min_range_m_{1.0};
  double registration_max_range_m_{35.0};
  bool enable_registration_z_filter_{true};
  double registration_min_z_m_{-8.0};
  double registration_max_z_m_{5.0};
  std::string outlier_filter_type_{"none"};
  double radius_outlier_radius_m_{0.80};
  int radius_outlier_min_neighbors_{3};
  int statistical_outlier_mean_k_{20};
  double statistical_outlier_stddev_mul_{2.0};

  int gicp_max_iterations_{64};
  double gicp_max_correspondence_distance_{2.0};
  double gicp_transformation_epsilon_{1e-4};
  double gicp_euclidean_fitness_epsilon_{1e-4};
  double fitness_score_max_range_{2.0};
  std::string registration_backend_{"fast_gicp"};
  int fast_gicp_num_threads_{0};
  int fast_gicp_correspondence_randomness_{15};
  std::string fast_gicp_regularization_method_{"NORMALIZED_MIN_EIG"};
  double fast_vgicp_resolution_{0.50};
  std::string fast_vgicp_neighbor_search_method_{"DIRECT7"};
  int small_gicp_num_threads_{0};
  int small_gicp_correspondence_randomness_{15};
  double small_gicp_rotation_epsilon_{1e-4};
  double small_vgicp_resolution_{0.50};

  double max_fitness_score_{0.50};
  double overlap_distance_m_{0.50};
  double min_overlap_ratio_{0.35};
  double max_translation_m_{8.0};
  double max_z_diff_m_{1.0};
  double max_roll_pitch_deg_{10.0};
  double max_yaw_correction_deg_{45.0};

  double btc_yaw_perturbation_deg_{5.0};
  int btc_yaw_perturbation_steps_{1};
  double btc_max_initial_correction_translation_m_{2.0};
  double btc_max_initial_correction_rotation_deg_{20.0};
  bool btc_enable_raw_residual_gate_{true};
  double btc_max_raw_residual_translation_m_{2.0};
  double btc_max_raw_residual_rotation_deg_{10.0};
  int btc_confirmation_count_{3};
  int btc_confirmation_max_current_id_gap_{2};
  double btc_confirmation_candidate_radius_m_{5.0};
  double btc_confirmation_max_correction_translation_m_{1.0};
  double btc_confirmation_max_correction_rotation_deg_{8.0};
  double sc_yaw_perturbation_deg_{3.0};
  int sc_yaw_perturbation_steps_{1};
  double sc_max_initial_correction_translation_m_{2.0};
  double sc_max_initial_correction_rotation_deg_{15.0};
  int sc_confirmation_count_{3};
  int sc_confirmation_max_current_id_gap_{2};
  double sc_confirmation_candidate_radius_m_{3.0};
  double sc_confirmation_max_correction_translation_m_{1.0};
  double sc_confirmation_max_correction_rotation_deg_{8.0};
  int sc_high_confidence_confirmation_count_{2};
  double sc_high_confidence_max_fitness_{0.08};
  double sc_high_confidence_min_overlap_{0.75};
  double sc_high_confidence_max_raw_residual_translation_m_{0.35};
  double sc_high_confidence_max_raw_residual_rotation_deg_{4.0};

  mutable std::unordered_map<std::uint32_t, Cloud::Ptr> keyframe_cloud_cache_;
  mutable std::unordered_map<std::uint32_t, Cloud::Ptr> downsampled_submap_cache_;

  std::mutex online_mutex_;
  std::filesystem::path active_online_session_dir_;
  std::ofstream verified_stream_;
  std::ofstream rejected_stream_;
  std::ofstream debug_stream_;
  std::deque<PendingCandidate> pending_candidates_;
  std::set<CandidateKey> processed_pairs_;
  std::deque<BtcConfirmationObservation> btc_confirmation_history_;
  std::vector<ScConfirmationTrack> sc_confirmation_tracks_;
  bool processing_candidate_{false};
  std::size_t received_online_candidates_{0};
  std::size_t accepted_online_candidates_{0};
  std::size_t rejected_online_candidates_{0};

  rclcpp::Subscription<fastlio_loop_backend::msg::LoopCandidate>::SharedPtr candidate_sub_;
  rclcpp::TimerBase::SharedPtr process_timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<LoopGeometricVerifierNode>();
  if (node->online_mode()) {
    rclcpp::spin(node);
  }
  rclcpp::shutdown();
  return 0;
}
