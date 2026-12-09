#include <pcl/common/transforms.h>
#include <pcl/features/fpfh_omp.h>
#include <pcl/features/normal_3d_omp.h>
#include <pcl/filters/filter.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/search/kdtree.h>
#include <pcl_conversions/pcl_conversions.h>

#include <small_gicp/pcl/pcl_registration.hpp>

#include <Scancontext/Scancontext.h>

#include <teaser/registration.h>

#include <Eigen/Geometry>

#include <array>
#include <atomic>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/executors/multi_threaded_executor.hpp>
#include <rclcpp/executors/single_threaded_executor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/string.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <tf2/time.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <mutex>
#include <numeric>
#include <random>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <unordered_set>
#include <utility>
#include <vector>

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
  Eigen::MatrixXd descriptor;
  std::size_t nonzero_bins{0};
  std::size_t pose_index{0};
};

struct MatchResult
{
  bool valid{false};
  std::uint32_t candidate_id{0};
  std::size_t descriptor_index{0};
  std::size_t pose_index{0};
  Eigen::Affine3f candidate_pose{Eigen::Affine3f::Identity()};
  bool has_candidate_pose{false};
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

struct MotionGateState
{
  bool has_odom{false};
  rclcpp::Time stamp{0, 0, RCL_ROS_TIME};
  double linear_mps{0.0};
  double angular_radps{0.0};
};

struct Rpy
{
  double roll_deg{0.0};
  double pitch_deg{0.0};
  double yaw_deg{0.0};
};

struct JumpGateLimits
{
  double max_xy_m{0.0};
  double max_yaw_deg{0.0};
};

struct DistanceMetrics
{
  std::size_t valid_points{0};
  double mean_error{std::numeric_limits<double>::infinity()};
  double mean_squared_error{std::numeric_limits<double>::infinity()};
  double rmse{std::numeric_limits<double>::infinity()};
  double p90_error{std::numeric_limits<double>::infinity()};
  double inlier_ratio{0.0};
};

struct PassableGrid
{
  bool loaded{false};
  int width{0};
  int height{0};
  double resolution{0.0};
  double origin_x{0.0};
  double origin_y{0.0};
  double origin_yaw{0.0};
  std::vector<int8_t> cells;
};

struct PassableAreaResult
{
  bool checked{false};
  bool ok{true};
  double free_ratio{1.0};
  double occupied_ratio{0.0};
  double unknown_ratio{0.0};
  double out_of_bounds_ratio{0.0};
};

struct FeatureCloud
{
  Cloud::Ptr cloud{new Cloud};
  teaser::PointCloud teaser_cloud;
  pcl::PointCloud<pcl::FPFHSignature33>::Ptr features{new pcl::PointCloud<pcl::FPFHSignature33>};
};

struct TeaserResult
{
  bool valid{false};
  std::size_t correspondences{0};
  double solve_ms{0.0};
  Eigen::Affine3f map_t_lidar{Eigen::Affine3f::Identity()};
  std::string reason{"not_run"};
};

struct RegistrationAttempt
{
  bool valid{false};
  bool converged{false};
  std::size_t correspondences{0};
  double teaser_ms{0.0};
  double fitness{std::numeric_limits<double>::infinity()};
  double mean_error_m{std::numeric_limits<double>::infinity()};
  double rmse_m{std::numeric_limits<double>::infinity()};
  double p90_error_m{std::numeric_limits<double>::infinity()};
  double inlier_ratio{0.0};
  double target_inlier_ratio{0.0};
  double overlap{0.0};
  double overlap_source_to_target{0.0};
  double overlap_target_to_source{0.0};
  double quality_score{-std::numeric_limits<double>::infinity()};
  bool passable_area_checked{false};
  bool passable_area_ok{true};
  double passable_free_ratio{1.0};
  double passable_occupied_ratio{0.0};
  double passable_unknown_ratio{0.0};
  double passable_out_of_bounds_ratio{0.0};
  double yaw_correction_deg{0.0};
  double candidate_translation_m{0.0};
  double z_diff_m{0.0};
  Eigen::Affine3f teaser_map_t_lidar{Eigen::Affine3f::Identity()};
  Eigen::Affine3f map_t_lidar{Eigen::Affine3f::Identity()};
  Eigen::Affine3f map_t_odom{Eigen::Affine3f::Identity()};
  Cloud::Ptr aligned{new Cloud};
};

struct VoteRecord
{
  Eigen::Affine3f map_t_odom{Eigen::Affine3f::Identity()};
};

struct LocalizationResult
{
  bool success{false};
  MatchResult match;
  RegistrationAttempt attempt;
  Cloud::Ptr target_raw{new Cloud};
  std::string failure_status;
};

enum class LocalizationMode
{
  WaitManualInitialPose,
  InitialGlobal,
  LocalTracking,
  GlobalRecovery
};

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

bool affine_is_finite(const Eigen::Affine3f & transform)
{
  return transform.matrix().allFinite();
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

Eigen::Affine3f pose_to_affine(const PoseRecord & pose)
{
  Eigen::Affine3f transform = Eigen::Affine3f::Identity();
  transform.linear() = pose.rotation.cast<float>().toRotationMatrix();
  transform.translation() = pose.translation.cast<float>();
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

float axis_sign(const double sign)
{
  return sign >= 0.0 ? 1.0f : -1.0f;
}

bool fpfh_is_finite(const pcl::FPFHSignature33 & feature)
{
  for (const float value : feature.histogram) {
    if (!std::isfinite(value)) {
      return false;
    }
  }
  return true;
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

Cloud::Ptr filter_cloud(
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

Cloud::Ptr stride_downsample(const Cloud::Ptr & input, const int point_filter_num)
{
  if (!input || input->empty() || point_filter_num <= 1) {
    return input;
  }

  auto output = std::make_shared<Cloud>();
  output->reserve((input->size() / static_cast<std::size_t>(point_filter_num)) + 1);
  for (std::size_t i = 0; i < input->size(); i += static_cast<std::size_t>(point_filter_num)) {
    output->push_back(input->points[i]);
  }
  output->width = static_cast<std::uint32_t>(output->size());
  output->height = 1;
  output->is_dense = false;
  return output;
}

Cloud::Ptr limit_points(const Cloud::Ptr & input, const int max_points)
{
  if (!input || input->empty() || max_points <= 0 ||
    input->size() <= static_cast<std::size_t>(max_points))
  {
    return input;
  }

  auto output = std::make_shared<Cloud>();
  output->reserve(static_cast<std::size_t>(max_points));
  const double step = static_cast<double>(input->size()) / static_cast<double>(max_points);
  for (int i = 0; i < max_points; ++i) {
    const auto index = static_cast<std::size_t>(std::floor(i * step));
    output->push_back(input->points[std::min(index, input->size() - 1)]);
  }
  output->width = static_cast<std::uint32_t>(output->size());
  output->height = 1;
  output->is_dense = false;
  return output;
}

std::string trim_copy(const std::string & text)
{
  const auto begin = std::find_if_not(
    text.begin(), text.end(), [](const unsigned char ch) {return std::isspace(ch) != 0;});
  const auto end = std::find_if_not(
    text.rbegin(), text.rend(), [](const unsigned char ch) {return std::isspace(ch) != 0;}).base();
  if (begin >= end) {
    return {};
  }
  return std::string(begin, end);
}

std::string strip_yaml_quotes(std::string value)
{
  value = trim_copy(value);
  if (value.size() >= 2 &&
    ((value.front() == '"' && value.back() == '"') ||
    (value.front() == '\'' && value.back() == '\'')))
  {
    return value.substr(1, value.size() - 2);
  }
  return value;
}

bool parse_yaml_bool(const std::string & value)
{
  std::string lowered = trim_copy(value);
  std::transform(
    lowered.begin(), lowered.end(), lowered.begin(),
    [](const unsigned char ch) {return static_cast<char>(std::tolower(ch));});
  return lowered == "1" || lowered == "true" || lowered == "yes" || lowered == "on";
}

std::vector<double> parse_yaml_number_list(std::string value)
{
  value = trim_copy(value);
  if (!value.empty() && value.front() == '[') {
    value.erase(value.begin());
  }
  if (!value.empty() && value.back() == ']') {
    value.pop_back();
  }

  std::vector<double> numbers;
  std::stringstream stream(value);
  std::string token;
  while (std::getline(stream, token, ',')) {
    token = trim_copy(token);
    if (!token.empty()) {
      numbers.push_back(std::stod(token));
    }
  }
  return numbers;
}

std::filesystem::path resolve_yaml_relative_path(
  const std::filesystem::path & yaml_path,
  const std::string & raw_path)
{
  const std::filesystem::path path = strip_yaml_quotes(raw_path);
  if (path.is_absolute()) {
    return path;
  }
  return yaml_path.parent_path() / path;
}

bool yaml_line_key_value(
  const std::string & line,
  std::string & key,
  std::string & value)
{
  const auto comment_pos = line.find('#');
  const auto clean_line = trim_copy(line.substr(0, comment_pos));
  if (clean_line.empty()) {
    return false;
  }
  const auto colon_pos = clean_line.find(':');
  if (colon_pos == std::string::npos) {
    return false;
  }
  key = trim_copy(clean_line.substr(0, colon_pos));
  value = trim_copy(clean_line.substr(colon_pos + 1));
  return !key.empty();
}

std::string read_pgm_token(std::istream & input)
{
  std::string token;
  while (input >> token) {
    if (!token.empty() && token.front() == '#') {
      std::string ignored;
      std::getline(input, ignored);
      continue;
    }
    return token;
  }
  return {};
}

std::vector<std::uint16_t> load_pgm_pixels(
  const std::filesystem::path & pgm_path,
  int & width,
  int & height,
  int & max_value)
{
  std::ifstream input(pgm_path, std::ios::binary);
  if (!input.is_open()) {
    throw std::runtime_error("cannot open passable map image: " + pgm_path.string());
  }

  const std::string magic = read_pgm_token(input);
  if (magic != "P5" && magic != "P2") {
    throw std::runtime_error("passable map image must be PGM P5/P2: " + pgm_path.string());
  }
  width = std::stoi(read_pgm_token(input));
  height = std::stoi(read_pgm_token(input));
  max_value = std::stoi(read_pgm_token(input));
  if (width <= 0 || height <= 0 || max_value <= 0) {
    throw std::runtime_error("invalid passable map image header: " + pgm_path.string());
  }

  std::vector<std::uint16_t> pixels(static_cast<std::size_t>(width) * static_cast<std::size_t>(height), 0);
  if (magic == "P2") {
    for (auto & pixel : pixels) {
      const auto token = read_pgm_token(input);
      if (token.empty()) {
        throw std::runtime_error("truncated passable map image: " + pgm_path.string());
      }
      pixel = static_cast<std::uint16_t>(std::stoi(token));
    }
    return pixels;
  }

  input.get();
  if (max_value <= 255) {
    std::vector<unsigned char> bytes(pixels.size(), 0);
    input.read(reinterpret_cast<char *>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
    if (input.gcount() != static_cast<std::streamsize>(bytes.size())) {
      throw std::runtime_error("truncated passable map image: " + pgm_path.string());
    }
    for (std::size_t i = 0; i < pixels.size(); ++i) {
      pixels[i] = bytes[i];
    }
  } else {
    for (auto & pixel : pixels) {
      const int hi = input.get();
      const int lo = input.get();
      if (hi == EOF || lo == EOF) {
        throw std::runtime_error("truncated passable map image: " + pgm_path.string());
      }
      pixel = static_cast<std::uint16_t>((hi << 8) | lo);
    }
  }
  return pixels;
}

PassableGrid load_passable_grid_from_yaml(const std::filesystem::path & yaml_path)
{
  std::ifstream yaml(yaml_path);
  if (!yaml.is_open()) {
    throw std::runtime_error("cannot open passable map yaml: " + yaml_path.string());
  }

  std::filesystem::path image_path;
  double resolution = 0.0;
  double origin_x = 0.0;
  double origin_y = 0.0;
  double origin_yaw = 0.0;
  bool negate = false;
  double occupied_thresh = 0.65;
  double free_thresh = 0.25;
  std::string mode{"trinary"};

  std::string line;
  while (std::getline(yaml, line)) {
    std::string key;
    std::string value;
    if (!yaml_line_key_value(line, key, value)) {
      continue;
    }
    if (key == "image") {
      image_path = resolve_yaml_relative_path(yaml_path, value);
    } else if (key == "resolution") {
      resolution = std::stod(value);
    } else if (key == "origin") {
      const auto numbers = parse_yaml_number_list(value);
      if (numbers.size() >= 2) {
        origin_x = numbers[0];
        origin_y = numbers[1];
      }
      if (numbers.size() >= 3) {
        origin_yaw = numbers[2];
      }
    } else if (key == "negate") {
      negate = parse_yaml_bool(value);
    } else if (key == "occupied_thresh") {
      occupied_thresh = std::stod(value);
    } else if (key == "free_thresh") {
      free_thresh = std::stod(value);
    } else if (key == "mode") {
      mode = strip_yaml_quotes(value);
      std::transform(
        mode.begin(), mode.end(), mode.begin(),
        [](const unsigned char ch) {return static_cast<char>(std::tolower(ch));});
    }
  }

  if (image_path.empty()) {
    throw std::runtime_error("passable map yaml has no image field: " + yaml_path.string());
  }
  if (resolution <= 0.0) {
    throw std::runtime_error("passable map resolution must be positive: " + yaml_path.string());
  }

  int width = 0;
  int height = 0;
  int max_value = 0;
  const auto pixels = load_pgm_pixels(image_path, width, height, max_value);

  PassableGrid grid;
  grid.loaded = true;
  grid.width = width;
  grid.height = height;
  grid.resolution = resolution;
  grid.origin_x = origin_x;
  grid.origin_y = origin_y;
  grid.origin_yaw = origin_yaw;
  grid.cells.reserve(pixels.size());

  for (const auto pixel : pixels) {
    const double color = static_cast<double>(pixel) / static_cast<double>(max_value);
    const double occupancy = negate ? color : 1.0 - color;
    const bool trinary_unknown =
      mode == "trinary" && std::abs(color - (205.0 / 255.0)) < 0.08;
    if (occupancy > occupied_thresh) {
      grid.cells.push_back(100);
    } else if (trinary_unknown) {
      grid.cells.push_back(-1);
    } else if (occupancy < free_thresh) {
      grid.cells.push_back(0);
    } else {
      grid.cells.push_back(-1);
    }
  }
  return grid;
}

bool lookup_passable_cell(
  const PassableGrid & grid,
  const double world_x,
  const double world_y,
  int8_t & cell)
{
  if (!grid.loaded || grid.width <= 0 || grid.height <= 0 || grid.resolution <= 0.0) {
    return false;
  }

  const double dx = world_x - grid.origin_x;
  const double dy = world_y - grid.origin_y;
  const double cos_yaw = std::cos(grid.origin_yaw);
  const double sin_yaw = std::sin(grid.origin_yaw);
  const double local_x = cos_yaw * dx + sin_yaw * dy;
  const double local_y = -sin_yaw * dx + cos_yaw * dy;
  const int mx = static_cast<int>(std::floor(local_x / grid.resolution));
  const int my = static_cast<int>(std::floor(local_y / grid.resolution));
  if (mx < 0 || my < 0 || mx >= grid.width || my >= grid.height) {
    return false;
  }

  const int image_row = grid.height - 1 - my;
  const std::size_t index =
    static_cast<std::size_t>(image_row) * static_cast<std::size_t>(grid.width) +
    static_cast<std::size_t>(mx);
  if (index >= grid.cells.size()) {
    return false;
  }
  cell = grid.cells[index];
  return true;
}

DistanceMetrics nearest_error_metrics(
  const Cloud::Ptr & source,
  const Cloud::Ptr & target,
  const double max_error,
  const double inlier_distance,
  const bool planar = false)
{
  DistanceMetrics metrics;
  if (!source || !target || source->empty() || target->empty()) {
    return metrics;
  }

  // 2D 平面度量：把 target/source 都投影到 z=0 再求最近邻，忽略 Z 偏移对门槛的干扰。
  Cloud::Ptr planar_target = target;
  if (planar) {
    planar_target = std::make_shared<Cloud>(*target);
    for (auto & p : planar_target->points) {
      p.z = 0.0f;
    }
  }

  pcl::KdTreeFLANN<Point> tree;
  tree.setInputCloud(planar_target);
  std::vector<int> indices(1);
  std::vector<float> distances(1);
  const double max_error_sq = max_error > 0.0 ?
    max_error * max_error :
    std::numeric_limits<double>::infinity();
  const double inlier_distance_sq = inlier_distance > 0.0 ?
    inlier_distance * inlier_distance :
    0.0;

  std::vector<double> errors;
  errors.reserve(source->size());
  double error_sum = 0.0;
  double squared_error_sum = 0.0;
  std::size_t inliers = 0;
  for (const auto & point : source->points) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
      continue;
    }
    ++metrics.valid_points;
    Point query = point;
    if (planar) {
      query.z = 0.0f;
    }
    double nearest_sq = max_error_sq;
    if (tree.nearestKSearch(query, 1, indices, distances) > 0) {
      nearest_sq = std::min(static_cast<double>(distances.front()), max_error_sq);
    }
    const double error = std::sqrt(nearest_sq);
    error_sum += error;
    squared_error_sum += nearest_sq;
    errors.push_back(error);
    if (nearest_sq <= inlier_distance_sq) {
      ++inliers;
    }
  }

  if (metrics.valid_points == 0) {
    return metrics;
  }

  std::sort(errors.begin(), errors.end());
  const std::size_t p90_index =
    std::min(errors.size() - 1, static_cast<std::size_t>(std::ceil(0.9 * errors.size())) - 1);
  metrics.mean_error = error_sum / static_cast<double>(metrics.valid_points);
  metrics.mean_squared_error = squared_error_sum / static_cast<double>(metrics.valid_points);
  metrics.rmse = std::sqrt(metrics.mean_squared_error);
  metrics.p90_error = errors[p90_index];
  metrics.inlier_ratio = static_cast<double>(inliers) / static_cast<double>(metrics.valid_points);
  return metrics;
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

Eigen::Affine3f pose_msg_to_affine(const geometry_msgs::msg::Pose & pose)
{
  Eigen::Affine3f transform = Eigen::Affine3f::Identity();
  const auto & p = pose.position;
  const auto & r = pose.orientation;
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
    static_cast<float>(p.x), static_cast<float>(p.y), static_cast<float>(p.z)};
  return transform;
}

Eigen::Affine3f xyzyaw_to_affine(
  const double x,
  const double y,
  const double z,
  const double yaw_deg)
{
  Eigen::Affine3f transform = Eigen::Affine3f::Identity();
  transform.linear() =
    Eigen::AngleAxisf(static_cast<float>(yaw_deg * kPi / 180.0), Eigen::Vector3f::UnitZ()).toRotationMatrix();
  transform.translation() = Eigen::Vector3f{
    static_cast<float>(x), static_cast<float>(y), static_cast<float>(z)};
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

bool starts_with(const std::string & text, const std::string & prefix)
{
  return text.rfind(prefix, 0) == 0;
}

bool contains(const std::string & text, const std::string & needle)
{
  return text.find(needle) != std::string::npos;
}

std::string extract_token_after(const std::string & text, const std::string & key)
{
  const auto begin = text.find(key);
  if (begin == std::string::npos) {
    return "";
  }
  const auto value_begin = begin + key.size();
  const auto value_end = text.find_first_of(" \t\n", value_begin);
  return text.substr(value_begin, value_end == std::string::npos ? std::string::npos : value_end - value_begin);
}

std::string extract_bracket_after(const std::string & text, const std::string & key)
{
  const auto begin = text.find(key);
  if (begin == std::string::npos) {
    return "";
  }
  const auto value_begin = begin + key.size();
  const auto value_end = text.find(']', value_begin);
  if (value_end == std::string::npos) {
    return "";
  }
  return text.substr(value_begin, value_end - value_begin);
}

const char * mode_to_string(const LocalizationMode mode)
{
  switch (mode) {
    case LocalizationMode::WaitManualInitialPose:
      return "WAIT_MANUAL_INITIAL_POSE";
    case LocalizationMode::InitialGlobal:
      return "INITIAL_GLOBAL";
    case LocalizationMode::LocalTracking:
      return "LOCAL_TRACKING";
    case LocalizationMode::GlobalRecovery:
      return "GLOBAL_RECOVERY";
  }
  return "UNKNOWN";
}

double attempt_score(const RegistrationAttempt & attempt)
{
  const double fitness = std::isfinite(attempt.fitness) ?
    std::clamp(attempt.fitness, 0.0, 10.0) : 10.0;
  const double mean_error = std::isfinite(attempt.mean_error_m) ?
    std::clamp(attempt.mean_error_m, 0.0, 10.0) : 10.0;
  const double p90_error = std::isfinite(attempt.p90_error_m) ?
    std::clamp(attempt.p90_error_m, 0.0, 10.0) : 10.0;
  const double passable_bonus = attempt.passable_area_checked && attempt.passable_area_ok ? 20.0 : 0.0;
  return 500.0 * attempt.overlap +
         200.0 * attempt.overlap_source_to_target +
         100.0 * attempt.overlap_target_to_source -
         60.0 * fitness -
         25.0 * mean_error -
         10.0 * p90_error -
         0.01 * std::abs(attempt.yaw_correction_deg) +
         passable_bonus;
}

bool match_has_pose(const MatchResult & match)
{
  return match.has_candidate_pose || match.record != nullptr;
}

Eigen::Affine3f match_pose(const MatchResult & match)
{
  if (match.has_candidate_pose) {
    return match.candidate_pose;
  }
  if (match.record) {
    return match.record->pose;
  }
  return Eigen::Affine3f::Identity();
}

std::size_t match_pose_index(const MatchResult & match)
{
  if (match.has_candidate_pose) {
    return match.pose_index;
  }
  if (match.record) {
    return match.record->pose_index;
  }
  return 0;
}

}  // namespace

class TeaserFeatureRelocalizationNode final : public rclcpp::Node
{
public:
  TeaserFeatureRelocalizationNode()
  : Node("teaser_feature_relocalization_node")
  {
    declare_parameters();
    validate_parameters();
    mode_ = enable_initial_global_search_ ?
      LocalizationMode::InitialGlobal : LocalizationMode::WaitManualInitialPose;
    configure_scan_context_manager();
    load_historical_database();

    // 定位算法仍保持串行，避免点云、人工初值和 GICP 同时修改内部状态；
    // map->odom 广播使用不自动挂载的独立 callback group，main 中会交给专用执行器。
    localization_callback_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    // 点云订阅用独立回调组：GICP（relocalize 定时器）耗时远超 relocalization_period_sec，
    // 若与点云同组会因定时器长期欠账把点云回调饿死，导致 frames_ 冻结、local_tracking 失效。
    cloud_callback_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    map_odom_callback_group_ = create_callback_group(
      rclcpp::CallbackGroupType::MutuallyExclusive, false);

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    status_pub_ = create_publisher<std_msgs::msg::String>(status_topic_, rclcpp::QoS(10));
    if (publish_debug_clouds_) {
      // 调试子图需要兼容 RViz 默认 Reliable 订阅，否则窗口打开但看不到子图。
      const auto debug_cloud_qos = rclcpp::QoS(rclcpp::KeepLast(3)).reliable().durability_volatile();
      local_submap_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(local_submap_topic_, debug_cloud_qos);
      target_submap_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(target_submap_topic_, debug_cloud_qos);
      aligned_submap_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(aligned_submap_topic_, debug_cloud_qos);
    }
    if (publish_keyframe_markers_) {
      // 关键帧加载后不变，用 transient_local 让后启动的 RViz 也能立即收到全部关键帧。
      const auto marker_qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
      keyframe_marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
        keyframe_marker_topic_, marker_qos);
      // 轻量周期发布，放默认回调组即可；2s 一次不会与 GICP/点云回调抢调度。
      keyframe_marker_timer_ = create_wall_timer(
        std::chrono::seconds(2),
        std::bind(&TeaserFeatureRelocalizationNode::publish_keyframe_markers, this));
      publish_keyframe_markers();
    }

    rclcpp::SubscriptionOptions localization_subscription_options;
    localization_subscription_options.callback_group = localization_callback_group_;
    rclcpp::SubscriptionOptions cloud_subscription_options;
    cloud_subscription_options.callback_group = cloud_callback_group_;
    // 订阅端必须与发布端可靠性一致：/cloud_registered_imu、/rslidar_points 是 RELIABLE，
    // 而 raw_rslidar_to_ros_cloud.py 的 /cloud_registered_imu_raw 是 BEST_EFFORT。
    // 「BEST_EFFORT 发布 + RELIABLE 订阅」在 ROS2 里不会建立连接，会表现为点云回调永不触发。
    rclcpp::QoS cloud_qos{rclcpp::KeepLast(10)};
    if (cloud_qos_reliable_) {
      cloud_qos.reliable();
    } else {
      cloud_qos.best_effort();
    }
    cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      pointcloud_topic_, cloud_qos,
      std::bind(&TeaserFeatureRelocalizationNode::cloud_callback, this, std::placeholders::_1),
      cloud_subscription_options);
    if (enable_motion_gate_) {
      motion_odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        motion_odom_topic_, rclcpp::QoS(50),
        std::bind(&TeaserFeatureRelocalizationNode::motion_odom_callback, this, std::placeholders::_1),
        localization_subscription_options);
    }
    if (enable_manual_initial_pose_) {
      manual_initial_pose_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
        manual_initial_pose_topic_, rclcpp::QoS(10),
        std::bind(&TeaserFeatureRelocalizationNode::manual_initial_pose_callback, this, std::placeholders::_1),
        localization_subscription_options);
    }
    if (!external_initial_pose_topic_.empty() &&
      external_initial_pose_topic_ != manual_initial_pose_topic_)
    {
      rclcpp::QoS external_initial_pose_qos{rclcpp::KeepLast(1)};
      external_initial_pose_qos.reliable();
      if (external_initial_pose_transient_local_) {
        // BEVPlace 种子是一次性消息；持久 QoS 保证本节点晚启动时仍能收到最后一次有效种子。
        external_initial_pose_qos.transient_local();
      } else {
        external_initial_pose_qos.durability_volatile();
      }
      external_initial_pose_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
        external_initial_pose_topic_, external_initial_pose_qos,
        std::bind(&TeaserFeatureRelocalizationNode::external_initial_pose_callback, this, std::placeholders::_1),
        localization_subscription_options);
    }
    relocalization_timer_ = create_wall_timer(
      std::chrono::duration<double>(relocalization_period_sec_),
      std::bind(&TeaserFeatureRelocalizationNode::relocalize, this),
      localization_callback_group_);
    map_odom_timer_ = create_wall_timer(
      std::chrono::duration<double>(map_odom_publish_period_sec_),
      std::bind(&TeaserFeatureRelocalizationNode::publish_latest_map_to_odom, this),
      map_odom_callback_group_);

    RCLCPP_INFO(
      get_logger(),
      "TEASER定位节点已启动：keyframes=%zu map_points=%zu top_k=%d motion_gate=%s "
      "cloud=%s(%s)",
      descriptors_.size(), global_map_ ? global_map_->size() : 0, top_k_candidates_,
      enable_motion_gate_ ? motion_odom_topic_.c_str() : "disabled",
      pointcloud_topic_.c_str(), cloud_qos_reliable_ ? "reliable" : "best_effort");
    if (enable_initial_global_search_) {
      publish_status("auto_localization_started mode=INITIAL_GLOBAL");
    } else {
      publish_status(
        "waiting_for_manual_initial_pose mode=WAIT_MANUAL_INITIAL_POSE "
        "reason=initial_global_search_disabled");
    }
  }

  rclcpp::CallbackGroup::SharedPtr map_odom_callback_group() const
  {
    return map_odom_callback_group_;
  }

private:
  void declare_parameters()
  {
    session_dir_ = declare_parameter<std::string>("session_dir", "mapping_sessions/2026-06-12_15-29-00");
    poses_file_ = declare_parameter<std::string>("poses_file", "poses_optimized.txt");
    global_map_pcd_ = declare_parameter<std::string>("global_map_pcd", "red_yellow_removed_map.pcd");
    pointcloud_topic_ = declare_parameter<std::string>("pointcloud_topic", "/cloud_registered_imu");
    // 点云订阅 QoS：true=RELIABLE，适配 /cloud_registered_imu、/rslidar_points；
    // false=BEST_EFFORT，适配 raw_rslidar_to_ros_cloud.py 的 /cloud_registered_imu_raw。
    // BEST_EFFORT 订阅端也能接收 RELIABLE 发布端，所以改用 raw 点云时设 false 是安全的。
    cloud_qos_reliable_ = declare_parameter<bool>("cloud_qos_reliable", true);
    map_frame_ = declare_parameter<std::string>("map_frame", "map");
    odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
    lidar_frame_ = declare_parameter<std::string>("lidar_frame", "imu_link");
    tf_lookup_timeout_sec_ = declare_parameter<double>("tf_lookup_timeout_sec", 0.10);
    use_latest_tf_on_extrapolation_ = declare_parameter<bool>("use_latest_tf_on_extrapolation", true);

    min_accumulated_frames_ = declare_parameter<int>("min_accumulated_frames", 3);
    max_accumulated_frames_ = declare_parameter<int>("max_accumulated_frames", 30);
    local_submap_duration_sec_ = declare_parameter<double>("local_submap_duration_sec", 3.0);
    local_submap_radius_m_ = declare_parameter<double>("local_submap_radius_m", 18.0);
    local_submap_voxel_leaf_size_ = declare_parameter<double>("local_submap_voxel_leaf_size", 0.20);
    input_cloud_point_filter_num_ = declare_parameter<int>("input_cloud_point_filter_num", 1);
    input_cloud_voxel_leaf_size_ = declare_parameter<double>("input_cloud_voxel_leaf_size", 0.0);
    input_cloud_max_points_ = declare_parameter<int>("input_cloud_max_points", 0);
    enable_input_cloud_range_filter_ = declare_parameter<bool>("enable_input_cloud_range_filter", false);
    input_cloud_min_range_m_ = declare_parameter<double>("input_cloud_min_range_m", 1.0);
    input_cloud_max_range_m_ = declare_parameter<double>("input_cloud_max_range_m", 45.0);
    enable_input_cloud_z_filter_ = declare_parameter<bool>("enable_input_cloud_z_filter", false);
    input_cloud_min_z_m_ = declare_parameter<double>("input_cloud_min_z_m", -3.5);
    input_cloud_max_z_m_ = declare_parameter<double>("input_cloud_max_z_m", 5.0);
    relocalization_period_sec_ = declare_parameter<double>("relocalization_period_sec", 4.0);
    map_odom_publish_period_sec_ = declare_parameter<double>("map_odom_publish_period_sec", 0.05);

    enable_motion_gate_ = declare_parameter<bool>("enable_motion_gate", false);
    motion_odom_topic_ = declare_parameter<std::string>("motion_odom_topic", "/odom");
    motion_gate_max_linear_mps_ = declare_parameter<double>("motion_gate_max_linear_mps", 0.08);
    motion_gate_max_angular_radps_ = declare_parameter<double>("motion_gate_max_angular_radps", 0.12);
    motion_gate_odom_timeout_sec_ = declare_parameter<double>("motion_gate_odom_timeout_sec", 0.5);
    motion_gate_require_odom_ = declare_parameter<bool>("motion_gate_require_odom", true);
    motion_gate_filter_clouds_ = declare_parameter<bool>("motion_gate_filter_clouds", true);

    enable_local_tracking_ = declare_parameter<bool>("enable_local_tracking", true);
    enable_initial_global_search_ = declare_parameter<bool>("enable_initial_global_search", true);
    local_tracking_search_radius_m_ = declare_parameter<double>("local_tracking_search_radius_m", 8.0);
    local_tracking_max_yaw_diff_deg_ = declare_parameter<double>("local_tracking_max_yaw_diff_deg", 90.0);
    local_tracking_max_candidates_ = declare_parameter<int>("local_tracking_max_candidates", 8);
    local_tracking_failure_threshold_ = declare_parameter<int>("local_tracking_failure_threshold", 3);
    enable_local_tracking_yaw_search_ = declare_parameter<bool>("enable_local_tracking_yaw_search", true);
    local_tracking_yaw_search_step_deg_ = declare_parameter<double>("local_tracking_yaw_search_step_deg", 5.0);
    local_tracking_yaw_search_steps_ = declare_parameter<int>("local_tracking_yaw_search_steps", 6);
    manual_local_tracking_failure_threshold_ =
      declare_parameter<int>("manual_local_tracking_failure_threshold", 12);
    enable_global_recovery_after_local_tracking_lost_ =
      declare_parameter<bool>("enable_global_recovery_after_local_tracking_lost", false);

    enable_manual_initial_pose_ = declare_parameter<bool>("enable_manual_initial_pose", true);
    manual_initial_pose_topic_ = declare_parameter<std::string>("manual_initial_pose_topic", "/initialpose");
    external_initial_pose_topic_ = declare_parameter<std::string>("external_initial_pose_topic", "");
    external_initial_pose_transient_local_ =
      declare_parameter<bool>("external_initial_pose_transient_local", false);
    enable_preset_initial_pose_ = declare_parameter<bool>("enable_preset_initial_pose", false);
    preset_initial_pose_frame_ = declare_parameter<std::string>("preset_initial_pose_frame", "map");
    preset_initial_pose_x_m_ = declare_parameter<double>("preset_initial_pose_x_m", 0.0);
    preset_initial_pose_y_m_ = declare_parameter<double>("preset_initial_pose_y_m", 0.0);
    preset_initial_pose_z_m_ = declare_parameter<double>("preset_initial_pose_z_m", 0.0);
    preset_initial_pose_yaw_deg_ = declare_parameter<double>("preset_initial_pose_yaw_deg", 0.0);

    num_rings_ = declare_parameter<int>("num_rings", 20);
    num_sectors_ = declare_parameter<int>("num_sectors", 90);
    min_radius_m_ = declare_parameter<double>("min_radius_m", 1.0);
    max_radius_m_ = declare_parameter<double>("max_radius_m", 9.0);
    scan_context_lidar_height_m_ = declare_parameter<double>("scan_context_lidar_height_m", 0.0);
    scan_context_search_ratio_ = declare_parameter<double>("scan_context_search_ratio", 0.1);
    enable_descriptor_z_filter_ = declare_parameter<bool>("enable_descriptor_z_filter", true);
    descriptor_min_z_m_ = declare_parameter<double>("descriptor_min_z_m", -0.2);
    descriptor_max_z_m_ = declare_parameter<double>("descriptor_max_z_m", 1.6);
    min_descriptor_nonzero_bins_ = declare_parameter<int>("min_descriptor_nonzero_bins", 80);
    min_match_valid_sectors_ = declare_parameter<int>("min_match_valid_sectors", 10);
    max_sc_distance_ = declare_parameter<double>("max_sc_distance", 0.55);
    top_k_candidates_ = declare_parameter<int>("top_k_candidates", 20);

    source_forward_axis_ = declare_parameter<std::string>("source_forward_axis", "z");
    source_left_axis_ = declare_parameter<std::string>("source_left_axis", "x");
    source_up_axis_ = declare_parameter<std::string>("source_up_axis", "y");
    source_forward_sign_ = declare_parameter<double>("source_forward_sign", -1.0);
    source_left_sign_ = declare_parameter<double>("source_left_sign", -1.0);
    source_up_sign_ = declare_parameter<double>("source_up_sign", 1.0);
    source_already_ros_frame_ = declare_parameter<bool>("source_already_ros_frame", true);
    level_cloud_ = declare_parameter<bool>("level_cloud", true);

    global_map_voxel_leaf_size_ = declare_parameter<double>("global_map_voxel_leaf_size", 0.20);
    target_submap_pose_radius_m_ = declare_parameter<double>("target_submap_pose_radius_m", 8.0);
    // 方案A：局部跟踪 target 改用「odom prior 固定范围内的历史 keyframe 原始 PCD 合并」，
    // 替代从 cleaned 全局图球形裁剪。原始 keyframe 单帧自洽、无动态剔除/体素/帧间漂移，
    // 与 BEVPlace verifier 用的候选 keyframe PCD 一致，用于排查全局图质量导致的 GICP 失败。
    // 默认 false，保持原有全局图裁剪行为。
    use_keyframe_target_ = declare_parameter<bool>("use_keyframe_target", false);

    enable_feature_range_filter_ = declare_parameter<bool>("enable_feature_range_filter", true);
    feature_min_range_m_ = declare_parameter<double>("feature_min_range_m", 1.0);
    feature_max_range_m_ = declare_parameter<double>("feature_max_range_m", 18.0);
    enable_feature_z_filter_ = declare_parameter<bool>("enable_feature_z_filter", true);
    feature_min_z_m_ = declare_parameter<double>("feature_min_z_m", -0.4);
    feature_max_z_m_ = declare_parameter<double>("feature_max_z_m", 1.8);
    feature_voxel_leaf_size_ = declare_parameter<double>("feature_voxel_leaf_size", 0.35);
    max_feature_points_ = declare_parameter<int>("max_feature_points", 4500);
    min_feature_points_ = declare_parameter<int>("min_feature_points", 80);
    fpfh_normal_radius_m_ = declare_parameter<double>("fpfh_normal_radius_m", 0.7);
    fpfh_radius_m_ = declare_parameter<double>("fpfh_radius_m", 1.2);
    teaser_noise_bound_m_ = declare_parameter<double>("teaser_noise_bound_m", 0.45);
    teaser_rotation_max_iterations_ = declare_parameter<int>("teaser_rotation_max_iterations", 100);
    teaser_rotation_gnc_factor_ = declare_parameter<double>("teaser_rotation_gnc_factor", 1.4);
    teaser_rotation_cost_threshold_ = declare_parameter<double>("teaser_rotation_cost_threshold", 1e-6);
    teaser_max_clique_time_limit_sec_ = declare_parameter<double>("teaser_max_clique_time_limit_sec", 0.25);
    teaser_use_crosscheck_ = declare_parameter<bool>("teaser_use_crosscheck", true);
    min_teaser_correspondences_ = declare_parameter<int>("min_teaser_correspondences", 20);

    registration_voxel_leaf_size_ = declare_parameter<double>("registration_voxel_leaf_size", 0.30);
    enable_registration_range_filter_ = declare_parameter<bool>("enable_registration_range_filter", true);
    registration_min_range_m_ = declare_parameter<double>("registration_min_range_m", 1.0);
    registration_max_range_m_ = declare_parameter<double>("registration_max_range_m", 28.0);
    enable_registration_z_filter_ = declare_parameter<bool>("enable_registration_z_filter", true);
    registration_min_z_m_ = declare_parameter<double>("registration_min_z_m", -0.8);
    registration_max_z_m_ = declare_parameter<double>("registration_max_z_m", 2.4);
    gicp_max_iterations_ = declare_parameter<int>("gicp_max_iterations", 48);
    gicp_max_correspondence_distance_ = declare_parameter<double>("gicp_max_correspondence_distance", 2.0);
    gicp_transformation_epsilon_ = declare_parameter<double>("gicp_transformation_epsilon", 1e-4);
    gicp_euclidean_fitness_epsilon_ = declare_parameter<double>("gicp_euclidean_fitness_epsilon", 1e-4);
    small_gicp_num_threads_ = declare_parameter<int>("small_gicp_num_threads", 6);
    small_gicp_correspondence_randomness_ = declare_parameter<int>("small_gicp_correspondence_randomness", 15);
    small_gicp_rotation_epsilon_ = declare_parameter<double>("small_gicp_rotation_epsilon", 1e-4);
    require_gicp_convergence_ = declare_parameter<bool>("require_gicp_convergence", false);
    local_tracking_require_gicp_convergence_ =
      declare_parameter<bool>("local_tracking_require_gicp_convergence", true);

    fitness_score_max_range_ = declare_parameter<double>("fitness_score_max_range", 2.0);
    max_fitness_score_ = declare_parameter<double>("max_fitness_score", 1.0);
    max_mean_error_m_ = declare_parameter<double>("max_mean_error_m", 0.90);
    max_rmse_m_ = declare_parameter<double>("max_rmse_m", 1.00);
    max_p90_error_m_ = declare_parameter<double>("max_p90_error_m", 1.80);
    overlap_distance_m_ = declare_parameter<double>("overlap_distance_m", 0.65);
    min_overlap_ratio_ = declare_parameter<double>("min_overlap_ratio", 0.18);
    min_inlier_ratio_ = declare_parameter<double>("min_inlier_ratio", 0.18);
    enable_candidate_uniqueness_check_ =
      declare_parameter<bool>("enable_candidate_uniqueness_check", true);
    min_candidate_score_margin_ = declare_parameter<double>("min_candidate_score_margin", 5.0);
    max_candidate_translation_m_ = declare_parameter<double>("max_candidate_translation_m", 12.0);
    max_z_diff_m_ = declare_parameter<double>("max_z_diff_m", 1.5);
    enable_planar_metric_ = declare_parameter<bool>("enable_planar_metric", false);
    max_roll_pitch_deg_ = declare_parameter<double>("max_roll_pitch_deg", 12.0);
    max_map_odom_roll_pitch_deg_ = declare_parameter<double>("max_map_odom_roll_pitch_deg", 5.0);
    max_yaw_correction_deg_ = declare_parameter<double>("max_yaw_correction_deg", 90.0);
    max_map_odom_jump_m_ = declare_parameter<double>("max_map_odom_jump_m", 2.5);
    max_map_odom_jump_yaw_deg_ = declare_parameter<double>("max_map_odom_jump_yaw_deg", 25.0);
    recovery_max_map_odom_jump_m_ = declare_parameter<double>("recovery_max_map_odom_jump_m", 2.5);
    recovery_max_map_odom_jump_yaw_deg_ =
      declare_parameter<double>("recovery_max_map_odom_jump_yaw_deg", 25.0);
    enable_map_odom_smoothing_ = declare_parameter<bool>("enable_map_odom_smoothing", true);
    map_odom_max_translation_rate_mps_ =
      declare_parameter<double>("map_odom_max_translation_rate_mps", 0.05);
    map_odom_max_yaw_rate_degps_ =
      declare_parameter<double>("map_odom_max_yaw_rate_degps", 2.0);
    publish_planar_map_to_odom_ = declare_parameter<bool>("publish_planar_map_to_odom", true);
    constrain_registration_to_ground_vehicle_ = declare_parameter<bool>("constrain_registration_to_ground_vehicle", true);
    planar_map_odom_z_ = declare_parameter<double>("planar_map_odom_z", 0.0);
    enable_passable_area_check_ = declare_parameter<bool>("enable_passable_area_check", false);
    passable_map_yaml_ = declare_parameter<std::string>("passable_map_yaml", "");
    passable_robot_radius_m_ = declare_parameter<double>("passable_robot_radius_m", 0.35);
    passable_sample_step_m_ = declare_parameter<double>("passable_sample_step_m", 0.15);
    passable_min_free_ratio_ = declare_parameter<double>("passable_min_free_ratio", 0.90);
    passable_allow_unknown_ = declare_parameter<bool>("passable_allow_unknown", false);

    require_initial_confirmation_ = declare_parameter<bool>("require_initial_confirmation", true);
    initial_confirmation_count_ = declare_parameter<int>("initial_confirmation_count", 2);
    initial_vote_window_size_ = declare_parameter<int>("initial_vote_window_size", 6);
    initial_confirmation_max_translation_m_ = declare_parameter<double>("initial_confirmation_max_translation_m", 2.0);
    initial_confirmation_max_yaw_deg_ = declare_parameter<double>("initial_confirmation_max_yaw_deg", 20.0);

    publish_debug_clouds_ = declare_parameter<bool>("publish_debug_clouds", true);
    local_submap_topic_ = declare_parameter<std::string>("local_submap_topic", "/fastlio_nav2/teaser/local_submap");
    target_submap_topic_ = declare_parameter<std::string>("target_submap_topic", "/fastlio_nav2/teaser/target_submap");
    aligned_submap_topic_ = declare_parameter<std::string>("aligned_submap_topic", "/fastlio_nav2/teaser/aligned_submap");
    publish_keyframe_markers_ = declare_parameter<bool>("publish_keyframe_markers", true);
    keyframe_marker_topic_ = declare_parameter<std::string>("keyframe_marker_topic", "/fastlio_nav2/teaser/keyframes");
    status_topic_ = declare_parameter<std::string>("status_topic", "/fastlio_nav2/teaser/status");
    compact_console_status_ = declare_parameter<bool>("compact_console_status", true);
    console_status_min_period_sec_ = declare_parameter<double>("console_status_min_period_sec", 2.0);
  }

  void validate_parameters() const
  {
    if (min_accumulated_frames_ <= 0 || max_accumulated_frames_ < min_accumulated_frames_) {
      throw std::runtime_error("requires 0 < min_accumulated_frames <= max_accumulated_frames");
    }
    if (local_submap_duration_sec_ <= 0.0 || local_submap_radius_m_ <= 0.0 ||
      relocalization_period_sec_ <= 0.0 || map_odom_publish_period_sec_ <= 0.0)
    {
      throw std::runtime_error("submap/timer parameters must be positive");
    }
    if (input_cloud_point_filter_num_ <= 0 || input_cloud_voxel_leaf_size_ < 0.0 ||
      input_cloud_max_points_ < 0)
    {
      throw std::runtime_error("invalid input cloud downsample parameters");
    }
    if (enable_input_cloud_range_filter_ && input_cloud_max_range_m_ <= input_cloud_min_range_m_) {
      throw std::runtime_error("input cloud range filter max must be larger than min");
    }
    if (enable_input_cloud_z_filter_ && input_cloud_max_z_m_ <= input_cloud_min_z_m_) {
      throw std::runtime_error("input cloud z filter max must be larger than min");
    }
    if (enable_motion_gate_) {
      if (motion_odom_topic_.empty()) {
        throw std::runtime_error("motion_odom_topic must not be empty when enable_motion_gate is true");
      }
      if (motion_gate_max_linear_mps_ < 0.0 || motion_gate_max_angular_radps_ < 0.0 ||
        motion_gate_odom_timeout_sec_ <= 0.0)
      {
        throw std::runtime_error("invalid motion gate parameters");
      }
    }
    if (local_tracking_search_radius_m_ <= 0.0 || local_tracking_max_yaw_diff_deg_ < 0.0 ||
      local_tracking_max_candidates_ <= 0 || local_tracking_failure_threshold_ <= 0 ||
      manual_local_tracking_failure_threshold_ <= 0 ||
      local_tracking_yaw_search_step_deg_ <= 0.0 || local_tracking_yaw_search_steps_ < 0)
    {
      throw std::runtime_error("invalid local tracking parameters");
    }
    if (enable_preset_initial_pose_ && preset_initial_pose_frame_ != map_frame_) {
      throw std::runtime_error("preset initial pose must be expressed in map frame");
    }
    if (num_rings_ <= 0 || num_sectors_ <= 0 || max_radius_m_ <= min_radius_m_) {
      throw std::runtime_error("invalid Scan Context ring/sector/radius parameters");
    }
    if (!std::isfinite(scan_context_lidar_height_m_) ||
      scan_context_search_ratio_ <= 0.0 || scan_context_search_ratio_ > 1.0)
    {
      throw std::runtime_error("invalid Positioning_Module Scan Context parameters");
    }
    if (enable_descriptor_z_filter_ && descriptor_max_z_m_ <= descriptor_min_z_m_) {
      throw std::runtime_error("descriptor z filter max must be larger than min");
    }
    if (top_k_candidates_ <= 0 || min_match_valid_sectors_ < 0 ||
      min_match_valid_sectors_ > num_sectors_)
    {
      throw std::runtime_error("invalid Scan Context candidate parameters");
    }
    if (target_submap_pose_radius_m_ <= 0.0) {
      throw std::runtime_error("target_submap_pose_radius_m must be positive");
    }
    if (feature_max_range_m_ <= feature_min_range_m_ || feature_max_z_m_ <= feature_min_z_m_ ||
      registration_max_range_m_ <= registration_min_range_m_ ||
      registration_max_z_m_ <= registration_min_z_m_)
    {
      throw std::runtime_error("range/z filter max must be larger than min");
    }
    if (feature_voxel_leaf_size_ <= 0.0 || fpfh_normal_radius_m_ <= 0.0 ||
      fpfh_radius_m_ <= fpfh_normal_radius_m_ || teaser_noise_bound_m_ <= 0.0 ||
      min_teaser_correspondences_ <= 0)
    {
      throw std::runtime_error("invalid feature/TEASER parameters");
    }
    if (registration_voxel_leaf_size_ <= 0.0 || gicp_max_iterations_ <= 0 ||
      gicp_max_correspondence_distance_ <= 0.0 || small_gicp_correspondence_randomness_ <= 0)
    {
      throw std::runtime_error("invalid GICP parameters");
    }
    if (fitness_score_max_range_ <= 0.0 || max_fitness_score_ <= 0.0 ||
      max_mean_error_m_ <= 0.0 || max_rmse_m_ <= 0.0 || max_p90_error_m_ <= 0.0 ||
      overlap_distance_m_ <= 0.0 || min_overlap_ratio_ < 0.0 || min_overlap_ratio_ > 1.0 ||
      min_inlier_ratio_ < 0.0 || min_inlier_ratio_ > 1.0 ||
      min_candidate_score_margin_ < 0.0)
    {
      throw std::runtime_error("invalid registration quality gate parameters");
    }
    if (max_map_odom_jump_m_ < 0.0 || max_map_odom_jump_yaw_deg_ < 0.0 ||
      recovery_max_map_odom_jump_m_ < 0.0 || recovery_max_map_odom_jump_yaw_deg_ < 0.0)
    {
      throw std::runtime_error("invalid map->odom jump gate parameters");
    }
    if (enable_map_odom_smoothing_ &&
      (map_odom_max_translation_rate_mps_ <= 0.0 || map_odom_max_yaw_rate_degps_ <= 0.0))
    {
      throw std::runtime_error("map->odom smoothing rates must be positive");
    }
    if (enable_passable_area_check_ &&
      (passable_map_yaml_.empty() || passable_robot_radius_m_ < 0.0 ||
      passable_sample_step_m_ <= 0.0 || passable_min_free_ratio_ < 0.0 ||
      passable_min_free_ratio_ > 1.0))
    {
      throw std::runtime_error("invalid passable area check parameters");
    }
    if (initial_confirmation_count_ <= 0 || initial_vote_window_size_ <= 0 ||
      initial_confirmation_max_translation_m_ < 0.0 || initial_confirmation_max_yaw_deg_ < 0.0)
    {
      throw std::runtime_error("invalid initial confirmation parameters");
    }
    if (console_status_min_period_sec_ < 0.0) {
      throw std::runtime_error("console_status_min_period_sec must be non-negative");
    }
  }

  void configure_scan_context_manager()
  {
    SCManagerConfig config;
    config.lidar_height = scan_context_lidar_height_m_;
    config.num_rings = num_rings_;
    config.num_sectors = num_sectors_;
    config.max_radius = max_radius_m_;
    config.exclude_recent_num = 0;
    config.num_candidates_from_tree = top_k_candidates_;
    config.search_ratio = scan_context_search_ratio_;
    config.distance_threshold = max_sc_distance_;
    config.tree_making_period = 50;
    config.verbose = false;
    scan_context_manager_.configure(config);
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
    input_to_internal_ = Eigen::Matrix3f::Identity();
    input_to_internal_h_ = Eigen::Matrix4f::Identity();

    // 全局图仅在非 keyframe 目标时才被使用（cleaned 全局图球形裁剪 target）。
    // keyframe 目标模式下整条链路（局部跟踪 + 全局重定位/恢复）都用原始 keyframe PCD，
    // 完全不依赖 cleaned 全局图，因此跳过加载，避免启动加载超大 cleaned PCD（如 2.1GB）卡死。
    if (!use_keyframe_target_) {
      load_global_map();
    } else {
      RCLCPP_INFO(
        get_logger(),
        "Skipped global map load: keyframe target mode does not use the cleaned global map");
    }
    load_passable_map_if_needed();
    build_scan_context_database();
  }

  void load_passable_map_if_needed()
  {
    passable_grid_ = PassableGrid{};
    if (!enable_passable_area_check_) {
      return;
    }

    const auto map_yaml = resolve_path(session_dir_, passable_map_yaml_);
    passable_grid_ = load_passable_grid_from_yaml(map_yaml);
    RCLCPP_INFO(
      get_logger(),
      "Loaded passable map: %s cells=%dx%d resolution=%.3f",
      map_yaml.string().c_str(), passable_grid_.width, passable_grid_.height, passable_grid_.resolution);
  }

  void load_global_map()
  {
    const auto global_map_path = resolve_path(session_dir_, global_map_pcd_);
    RCLCPP_INFO(get_logger(), "Loading cleaned map: %s", global_map_path.string().c_str());
    global_map_ = historical_cloud_to_ros(load_cloud(global_map_path));
    RCLCPP_INFO(get_logger(), "Global map raw points: %zu", global_map_->size());
    global_map_ = voxel_downsample(global_map_, global_map_voxel_leaf_size_);
    RCLCPP_INFO(get_logger(), "Global map downsampled points: %zu", global_map_->size());
    if (global_map_->empty()) {
      throw std::runtime_error("global map is empty");
    }
    global_map_tree_.setInputCloud(global_map_);
  }

  void build_scan_context_database()
  {
    descriptors_.clear();
    std::size_t load_failed = 0;
    std::size_t sparse_descriptor = 0;

    for (std::size_t i = 0; i < poses_.size(); ++i) {
      const auto & pose_record = poses_.at(i);
      const auto anchor_pose = historical_pose_to_ros(pose_to_affine(pose_record));

      Cloud::Ptr keyframe;
      try {
        keyframe = historical_cloud_to_ros(load_cloud(pose_record.pcd_path));
      } catch (const std::exception & error) {
        ++load_failed;
        RCLCPP_WARN(
          get_logger(),
          "Skip keyframe %u for Scan Context database: %s",
          pose_record.id, error.what());
        continue;
      }

      const auto descriptor = make_descriptor(*keyframe, Eigen::Quaternionf(anchor_pose.rotation()));
      const auto nonzero_bins = descriptor_nonzero_bins(descriptor);
      if (nonzero_bins < static_cast<std::size_t>(min_descriptor_nonzero_bins_)) {
        ++sparse_descriptor;
        continue;
      }

      DescriptorRecord record;
      record.id = pose_record.id;
      record.pose = anchor_pose;
      record.descriptor = descriptor;
      record.nonzero_bins = nonzero_bins;
      record.pose_index = i;
      descriptors_.push_back(std::move(record));
    }

    if (descriptors_.empty()) {
      throw std::runtime_error("no valid Scan Context descriptors were built");
    }
    RCLCPP_INFO(
      get_logger(),
      "Positioning_Module keyframe SC database loaded: descriptors=%zu load_failed=%zu sparse_descriptor=%zu keyframes=%zu",
      descriptors_.size(), load_failed, sparse_descriptor, poses_.size());
  }

  bool lookup_odom_to_source(
    const std::string & source_frame,
    const rclcpp::Time & stamp,
    Eigen::Affine3f & odom_t_source)
  {
    const auto log_result = [this, &source_frame, &stamp](const char * which, const Eigen::Affine3f & t) {
      const float yaw = std::atan2(t(1, 0), t(0, 0));
      RCLCPP_INFO_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "lookupTF[%s] %s -> %s stamp_age=%.3fs xyz=(%.3f,%.3f,%.3f) yaw=%.2fdeg",
        which, odom_frame_.c_str(), source_frame.c_str(),
        (get_clock()->now() - stamp).seconds(),
        t(0, 3), t(1, 3), t(2, 3), yaw * 180.0 / M_PI);
    };
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 10000,
      "TFBUFFER_DUMP:\n%s", tf_buffer_->allFramesAsString().c_str());
    try {
      const auto tf_msg = tf_buffer_->lookupTransform(
        odom_frame_, source_frame, stamp, tf2::durationFromSec(tf_lookup_timeout_sec_));
      odom_t_source = transform_stamped_to_affine(tf_msg);
      log_result("exact", odom_t_source);
      return true;
    } catch (const std::exception & exact_error) {
      if (!use_latest_tf_on_extrapolation_) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 2000,
          "Waiting for TF %s -> %s: %s", odom_frame_.c_str(), source_frame.c_str(), exact_error.what());
        return false;
      }
      try {
        const auto latest_tf_msg = tf_buffer_->lookupTransform(
          odom_frame_, source_frame, tf2::TimePointZero, tf2::durationFromSec(tf_lookup_timeout_sec_));
        odom_t_source = transform_stamped_to_affine(latest_tf_msg);
        log_result("latest", odom_t_source);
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

  void motion_odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    if (!msg) {
      return;
    }
    motion_state_.has_odom = true;
    motion_state_.stamp = rclcpp::Time(msg->header.stamp);
    if (motion_state_.stamp.nanoseconds() == 0) {
      motion_state_.stamp = get_clock()->now();
    }
    motion_state_.linear_mps = std::hypot(msg->twist.twist.linear.x, msg->twist.twist.linear.y);
    motion_state_.angular_radps = std::abs(msg->twist.twist.angular.z);
  }

  bool motion_gate_allows_processing(std::string * reason = nullptr)
  {
    if (!enable_motion_gate_) {
      return true;
    }
    auto set_reason = [&](const std::string & text) {
      if (reason) {
        *reason = text;
      }
    };
    if (!motion_state_.has_odom) {
      if (motion_gate_require_odom_) {
        set_reason("waiting_motion_odom topic=" + motion_odom_topic_);
        return false;
      }
      return true;
    }

    const double age_sec = (get_clock()->now() - motion_state_.stamp).seconds();
    if (age_sec > motion_gate_odom_timeout_sec_) {
      if (motion_gate_require_odom_) {
        std::ostringstream out;
        out << "motion_odom_stale age=" << age_sec
            << " timeout=" << motion_gate_odom_timeout_sec_
            << " topic=" << motion_odom_topic_;
        set_reason(out.str());
        return false;
      }
      return true;
    }

    if (motion_state_.linear_mps > motion_gate_max_linear_mps_ ||
      motion_state_.angular_radps > motion_gate_max_angular_radps_)
    {
      std::ostringstream out;
      out << "motion_gate_blocked linear=" << motion_state_.linear_mps
          << " angular=" << motion_state_.angular_radps
          << " max_linear=" << motion_gate_max_linear_mps_
          << " max_angular=" << motion_gate_max_angular_radps_;
      set_reason(out.str());
      return false;
    }
    return true;
  }

  void cloud_callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    // raw-rslidar + 轮速 odom 模式下，motion gate 可能会先拦掉点云。
    // 这里仍保留最新雷达时间戳，使 /initialpose 能先播种 map->odom，
    // 后续等车辆低速/静止后再累计局部子图做 GICP。
    {
      std::lock_guard<std::mutex> lock(buffer_mutex_);
      latest_stamp_ = rclcpp::Time(msg->header.stamp);
    }

    if (motion_gate_filter_clouds_) {
      std::string reason;
      if (!motion_gate_allows_processing(&reason)) {
        publish_status("skip_cloud " + reason);
        return;
      }
    }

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

    // 定位侧入口也先减点：raw rslidar 分支尤其需要，FAST-LIO 分支则作为二级保护。
    cloud_lidar = stride_downsample(cloud_lidar, input_cloud_point_filter_num_);
    cloud_lidar = source_cloud_to_ros(cloud_lidar);
    cloud_lidar = filter_cloud(
      cloud_lidar,
      enable_input_cloud_range_filter_,
      input_cloud_min_range_m_,
      input_cloud_max_range_m_,
      enable_input_cloud_z_filter_,
      input_cloud_min_z_m_,
      input_cloud_max_z_m_);
    cloud_lidar = voxel_downsample(cloud_lidar, input_cloud_voxel_leaf_size_);
    cloud_lidar = limit_points(cloud_lidar, input_cloud_max_points_);
    if (!cloud_lidar || cloud_lidar->empty()) {
      return;
    }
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

  void manual_initial_pose_callback(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg)
  {
    if (apply_initial_pose(msg, "manual_initial_pose")) {
      // 人工初值优先，避免启动阶段缓存的 BEVPlace 种子随后覆盖用户选择。
      pending_external_initial_pose_.reset();
    }
  }

  void external_initial_pose_callback(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg)
  {
    if (!msg) {
      return;
    }
    const std::string frame = msg->header.frame_id.empty() ? map_frame_ : msg->header.frame_id;
    if (frame != map_frame_) {
      // 坐标系错误不是启动时序问题，不能放进待重试缓存。
      publish_status(
        "reject_external_initial_pose frame=" + frame + " expected=" + map_frame_);
      return;
    }
    // 局部跟踪丢失进入 GLOBAL_RECOVERY 时，允许 BEVPlace 重新注入已验证种子。
    // 否则 has_localization_ 在丢失后仍为 true，会一直忽略重发种子，
    // 机器人卡死在全局候选歧义里无法重新锚定。
    if (has_localization_.load(std::memory_order_acquire) &&
      mode_ != LocalizationMode::GlobalRecovery)
    {
      publish_status("ignore_external_initial_pose reason=already_localized");
      return;
    }
    if (!apply_initial_pose(msg, "external_initial_pose")) {
      // Transient Local 种子可能先于第一帧点云到达；保存后由点云回调自动重试。
      pending_external_initial_pose_ = msg;
      publish_status("defer_external_initial_pose waiting_for_sensor_or_tf");
    }
  }

  void try_apply_pending_external_initial_pose()
  {
    if (!pending_external_initial_pose_ ||
      (has_localization_.load(std::memory_order_acquire) &&
       mode_ != LocalizationMode::GlobalRecovery))
    {
      pending_external_initial_pose_.reset();
      return;
    }
    if (apply_initial_pose(pending_external_initial_pose_, "external_initial_pose")) {
      pending_external_initial_pose_.reset();
    }
  }

  bool apply_initial_pose(
    const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg,
    const std::string & source)
  {
    if (!msg) {
      return false;
    }
    const std::string frame = msg->header.frame_id.empty() ? map_frame_ : msg->header.frame_id;
    if (frame != map_frame_) {
      publish_status(
        "reject_" + source + " frame=" + frame + " expected=" + map_frame_);
      return false;
    }

    // RViz 的 /initialpose 通常带系统时间，而 FAST-LIO 点云/odom 使用雷达时间。
    // 手动初值只描述 map 下的 base_link 位姿，时间戳必须跟最新雷达帧对齐，
    // 否则 map->odom 会先写入 wall time，后续雷达时间的 TF 会被当成旧数据丢弃。
    const rclcpp::Time stamp = latest_sensor_stamp();
    if (stamp.nanoseconds() == 0) {
      publish_status("reject_" + source + " waiting_for_sensor_stamp");
      return false;
    }
    if (seed_localization_from_map_t_base(pose_msg_to_affine(msg->pose.pose), stamp, source)) {
      // 人工初值和 BEVPlace 种子都只作为局部跟踪先验，后续统一由 odom prior + GICP 校正。
      manual_initial_pose_active_ = true;
      publish_status(
        source + "_prior local_tracking=true auto_global_recovery_after_lost=" +
        (enable_global_recovery_after_local_tracking_lost_ ? "true" : "false"));
      return true;
    }
    return false;
  }

  rclcpp::Time latest_sensor_stamp()
  {
    std::lock_guard<std::mutex> lock(buffer_mutex_);
    if (latest_stamp_.nanoseconds() > 0) {
      return latest_stamp_;
    }
    return rclcpp::Time{0, 0, RCL_ROS_TIME};
  }

  bool seed_localization_from_map_t_base(
    const Eigen::Affine3f & map_t_base,
    const rclcpp::Time & stamp,
    const std::string & source)
  {
    Eigen::Affine3f odom_t_base;
    if (!lookup_odom_to_source(base_frame_, stamp, odom_t_base)) {
      publish_status("reject_" + source + " missing_tf=" + odom_frame_ + "->" + base_frame_);
      return false;
    }

    Eigen::Affine3f map_t_odom = map_t_base * odom_t_base.inverse();
    if (publish_planar_map_to_odom_) {
      map_t_odom = planarize_map_to_odom(map_t_odom);
    }

    mode_ = LocalizationMode::LocalTracking;
    local_tracking_failures_ = 0;
    initial_vote_history_.clear();
    // 人工/外部初值负责建立第一条 map->odom，导航尚未开始时应立即生效。
    set_map_to_odom_target(map_t_odom, true);

    const auto rpy = rotation_to_rpy(map_t_odom.rotation());
    std::ostringstream out;
    out << source
        << "_accepted mode=" << mode_to_string(mode_)
        << " map_odom_xyzyaw=[" << map_t_odom.translation().x() << ','
        << map_t_odom.translation().y() << ','
        << map_t_odom.translation().z() << ','
        << rpy.yaw_deg << ']';
    publish_status(out.str());
    return true;
  }

  void try_apply_preset_initial_pose()
  {
    if (!enable_preset_initial_pose_ || preset_initial_pose_applied_ || has_localization_) {
      return;
    }
    if (preset_initial_pose_frame_ != map_frame_) {
      publish_status(
        "reject_preset_initial_pose frame=" + preset_initial_pose_frame_ + " expected=" + map_frame_);
      preset_initial_pose_applied_ = true;
      return;
    }
    if (latest_stamp_.nanoseconds() == 0) {
      publish_status("waiting_for_preset_initial_pose_tf");
      return;
    }

    const auto map_t_base = xyzyaw_to_affine(
      preset_initial_pose_x_m_,
      preset_initial_pose_y_m_,
      preset_initial_pose_z_m_,
      preset_initial_pose_yaw_deg_);
    preset_initial_pose_applied_ =
      seed_localization_from_map_t_base(map_t_base, latest_sensor_stamp(), "preset_initial_pose");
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
    try_apply_preset_initial_pose();
    try_apply_pending_external_initial_pose();

    std::string motion_gate_reason;
    if (!motion_gate_allows_processing(&motion_gate_reason)) {
      publish_status("skip_relocalization " + motion_gate_reason);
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

    if (!has_localization_ && !enable_initial_global_search_) {
      publish_status(
        "waiting_for_manual_initial_pose mode=" + std::string(mode_to_string(mode_)) +
        " frames=" + std::to_string(snapshot.size()) +
        " topic=" + manual_initial_pose_topic_);
      return;
    }

    const auto & latest_frame = snapshot.back();
    auto source_local_raw = build_current_local_submap(snapshot, latest_frame.odom_t_lidar);
    if (!source_local_raw || source_local_raw->size() < static_cast<std::size_t>(min_feature_points_)) {
      publish_status("reject source_points=" + std::to_string(source_local_raw ? source_local_raw->size() : 0));
      return;
    }

    const auto source_registration = prepare_source_registration_cloud(source_local_raw);
    if (!source_registration || source_registration->size() < static_cast<std::size_t>(min_feature_points_)) {
      publish_status("reject source_registration_points=" + std::to_string(
        source_registration ? source_registration->size() : 0));
      return;
    }

    if (enable_local_tracking_ && has_localization_ && mode_ == LocalizationMode::LocalTracking) {
      const auto local_result = run_local_tracking(
        source_local_raw, source_registration, latest_frame);
      if (local_result.success) {
        accept_localization_result("local_tracking", local_result, latest_frame.stamp);
        return;
      }

      const int failure_threshold = current_local_tracking_failure_threshold();
      local_tracking_failures_ = std::min(local_tracking_failures_ + 1, failure_threshold);
      publish_status(
        local_result.failure_status +
        " local_failures=" + std::to_string(local_tracking_failures_) + "/" +
        std::to_string(failure_threshold));
      if (local_tracking_failures_ >= failure_threshold) {
        // 手动初值是用户明确指定的最高优先级先验：局部跟踪失败后仍信任 odom 连续性、
        // 不切全局恢复，避免 BEVPlace/TEASER 自动结果覆盖用户手动选择的位置。
        // 只有后续某帧 GICP 成功确认（accept_localization_result）才会退出手动锚定状态。
        if (!enable_global_recovery_after_local_tracking_lost_ || manual_initial_pose_active_) {
          publish_status(
            "wait_odom_prior mode=LOCAL_TRACKING reason=local_tracking_failed "
            "trust_odom=true automatic_global_relocalization=false manual_prior=" +
            std::string(manual_initial_pose_active_ ? "true" : "false") +
            " local_failures=" +
            std::to_string(local_tracking_failures_) + "/" + std::to_string(failure_threshold));
          return;
        }
        mode_ = LocalizationMode::GlobalRecovery;
        initial_vote_history_.clear();
        publish_status("switch_mode mode=GLOBAL_RECOVERY reason=local_tracking_failed");
      }
      return;
    }

    const auto global_result = run_global_relocalization(source_local_raw, source_registration, latest_frame);
    if (!global_result.success) {
      publish_status(global_result.failure_status);
      return;
    }

    if ((mode_ == LocalizationMode::InitialGlobal || mode_ == LocalizationMode::GlobalRecovery) &&
      !confirm_initial_localization(global_result.attempt))
    {
      publish_status(make_pending_status(global_result.match, global_result.attempt));
      return;
    }

    const char * source = "initial_global";
    if (mode_ == LocalizationMode::GlobalRecovery) {
      source = "global_recovery";
    } else if (has_localization_) {
      source = "global_tracking";
    }
    accept_localization_result(source, global_result, latest_frame.stamp);
  }

  LocalizationResult run_global_relocalization(
    const Cloud::Ptr & source_local_raw,
    const Cloud::Ptr & source_registration,
    const BufferedFrame & latest_frame)
  {
    LocalizationResult result;
    const auto current_descriptor = make_descriptor(
      *source_local_raw, Eigen::Quaternionf(latest_frame.odom_t_lidar.rotation()));
    if (descriptor_nonzero_bins(current_descriptor) < static_cast<std::size_t>(min_descriptor_nonzero_bins_)) {
      result.failure_status = "reject sparse_current_descriptor";
      return result;
    }

    const auto candidates = detect_candidates(current_descriptor);
    if (candidates.empty()) {
      result.failure_status = "reject no_scan_context_candidate";
      return result;
    }

    const auto source_feature = prepare_source_feature_cloud(source_local_raw);
    if (source_feature.cloud->size() < static_cast<std::size_t>(min_feature_points_)) {
      result.failure_status = "reject source_feature_points=" + std::to_string(source_feature.cloud->size());
      return result;
    }

    bool saw_valid = false;
    MatchResult best_match;
    MatchResult second_match;
    RegistrationAttempt best_attempt;
    Cloud::Ptr best_target_raw(new Cloud);
    std::size_t accepted_candidates = 0;
    double best_score = -std::numeric_limits<double>::infinity();
    double second_score = -std::numeric_limits<double>::infinity();

    for (const auto & candidate : candidates) {
      if (!candidate.valid || !match_has_pose(candidate)) {
        continue;
      }
      const auto candidate_pose = match_pose(candidate);

      // keyframe 目标模式下与局部跟踪一致：用候选原始 keyframe PCD 作为 target；
      // 否则从 cleaned 全局图球形裁剪（此时启动已加载全局图）。
      const auto target_raw = use_keyframe_target_
        ? build_keyframe_target_submap(std::vector<MatchResult>{candidate})
        : build_candidate_target_submap(candidate);
      if (!target_raw || target_raw->empty()) {
        publish_status("reject candidate=" + std::to_string(candidate.candidate_id) + " target_points=0");
        continue;
      }
      const auto target_feature = prepare_target_feature_cloud(target_raw, candidate_pose);
      if (target_feature.cloud->size() < static_cast<std::size_t>(min_feature_points_)) {
        publish_status(
          "reject candidate=" + std::to_string(candidate.candidate_id) +
          " target_feature_points=" + std::to_string(target_feature.cloud->size()));
        continue;
      }

      const auto teaser = run_teaser(source_feature, target_feature);
      if (!teaser.valid) {
        publish_status(
          "reject candidate=" + std::to_string(candidate.candidate_id) +
          " teaser=" + teaser.reason +
          " corr=" + std::to_string(teaser.correspondences));
        continue;
      }

      const auto target_registration = prepare_target_registration_cloud(target_raw, candidate_pose);
      const auto attempt = run_gicp(
        candidate, teaser, source_registration, target_registration, latest_frame.odom_t_lidar);
      const auto reasons = evaluate_attempt(
        candidate, attempt, latest_frame.odom_t_lidar, true, mode_ == LocalizationMode::LocalTracking);
      publish_debug_clouds(source_local_raw, target_raw, attempt.aligned, latest_frame.stamp);

      if (!reasons.empty()) {
        publish_status(make_reject_status(candidate, attempt, reasons));
        continue;
      }

      const double score = attempt_score(attempt);
      ++accepted_candidates;
      if (score > best_score) {
        second_score = best_score;
        best_score = score;
        saw_valid = true;
        best_match = candidate;
        best_attempt = attempt;
        best_target_raw = target_raw;
      } else if (score > second_score) {
        second_score = score;
        second_match = candidate;
      }
    }

    if (!saw_valid) {
      result.failure_status = "reject all_feature_candidates_failed mode=" + std::string(mode_to_string(mode_));
      return result;
    }
    if (enable_candidate_uniqueness_check_ && accepted_candidates >= 2) {
      const double margin = best_score - second_score;
      if (margin < min_candidate_score_margin_) {
        const float dist_m = (match_pose(best_match).translation() - match_pose(second_match).translation()).norm();
        std::ostringstream out;
        out << "reject ambiguous_candidates mode=" << mode_to_string(mode_)
            << " best_score=" << std::fixed << std::setprecision(3) << best_score
            << " second_score=" << second_score
            << " margin=" << margin
            << " required=" << min_candidate_score_margin_
            << " best_id=" << best_match.candidate_id
            << " best_idx=" << match_pose_index(best_match)
            << " second_id=" << second_match.candidate_id
            << " second_idx=" << match_pose_index(second_match)
            << " dist_m=" << std::setprecision(3) << dist_m;
        result.failure_status = out.str();
        return result;
      }
    }

    result.success = true;
    result.match = best_match;
    result.attempt = best_attempt;
    result.target_raw = best_target_raw;
    return result;
  }

  LocalizationResult run_local_tracking(
    const Cloud::Ptr & source_local_raw,
    const Cloud::Ptr & source_registration,
    const BufferedFrame & latest_frame)
  {
    LocalizationResult result;
    // GICP prior 使用最后一次通过质量门槛的目标值，不受广播平滑滞后影响。
    const Eigen::Affine3f prior_map_t_lidar = map_to_odom_target() * latest_frame.odom_t_lidar;
    const auto candidates = detect_local_candidates(prior_map_t_lidar);
    if (candidates.empty()) {
      result.failure_status = "reject_local_tracking no_prior_candidates mode=" +
        std::string(mode_to_string(mode_));
      return result;
    }

    bool saw_valid = false;
    MatchResult best_match;
    RegistrationAttempt best_attempt;
    Cloud::Ptr best_target_raw(new Cloud);

    // 方案A：target 由候选 keyframe 原始 PCD 合并（共享），不再逐候选裁剪全局图。
    // 候选集合本身即「odom prior 固定范围内最近的 keyframe」，故 target 按位置而非按候选。
    Cloud::Ptr shared_keyframe_target;
    if (use_keyframe_target_) {
      shared_keyframe_target = build_keyframe_target_submap(candidates);
      if (!shared_keyframe_target || shared_keyframe_target->empty()) {
        result.failure_status = "reject_local_tracking keyframe_target_empty mode=" +
          std::string(mode_to_string(mode_));
        return result;
      }
    }

    for (const auto & candidate : candidates) {
      if (!candidate.valid || !match_has_pose(candidate)) {
        continue;
      }

      const auto target_raw =
        use_keyframe_target_ ? shared_keyframe_target : build_candidate_target_submap(candidate);
      if (!target_raw || target_raw->empty()) {
        publish_status("reject_local_tracking candidate=" + std::to_string(candidate.candidate_id) + " target_points=0");
        continue;
      }

      const auto target_registration = prepare_target_registration_cloud(target_raw, prior_map_t_lidar);
      const auto attempt = run_local_tracking_gicp(
        candidate, prior_map_t_lidar, source_registration, target_registration, latest_frame.odom_t_lidar);
      const auto reasons = evaluate_attempt(candidate, attempt, latest_frame.odom_t_lidar, false, true);
      publish_debug_clouds(source_local_raw, target_raw, attempt.aligned, latest_frame.stamp);

      if (!reasons.empty()) {
        publish_status("local_tracking " + make_reject_status(candidate, attempt, reasons));
        continue;
      }

      if (!saw_valid || attempt_score(attempt) > attempt_score(best_attempt)) {
        saw_valid = true;
        best_match = candidate;
        best_attempt = attempt;
        best_target_raw = target_raw;
      }
    }

    if (!saw_valid) {
      result.failure_status = "reject_local_tracking all_prior_candidates_failed mode=" +
        std::string(mode_to_string(mode_));
      return result;
    }

    result.success = true;
    result.match = best_match;
    result.attempt = best_attempt;
    result.target_raw = best_target_raw;
    return result;
  }

  void accept_localization_result(
    const std::string & source,
    const LocalizationResult & result,
    const rclcpp::Time & stamp)
  {
    mode_ = LocalizationMode::LocalTracking;
    local_tracking_failures_ = 0;
    manual_initial_pose_active_ = false;
    initial_vote_history_.clear();
    const bool smooth_update = source == "local_tracking";
    const auto published_map_t_odom =
      set_map_to_odom_target(result.attempt.map_t_odom, !smooth_update);
    publish_debug_clouds(nullptr, result.target_raw, result.attempt.aligned, stamp);
    publish_status(make_accept_status(source, result.match, result.attempt, published_map_t_odom));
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

  pcl::PointCloud<SCPointType> make_scan_context_cloud(
    const Cloud & cloud,
    const Eigen::Quaternionf & pose_rotation) const
  {
    pcl::PointCloud<SCPointType> output;
    output.reserve(cloud.size());

    const Eigen::Matrix3f body_to_sc =
      level_cloud_ ? scan_context_projection_rotation(pose_rotation, input_to_internal_) : input_to_internal_;

    for (const auto & point : cloud.points) {
      if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
        continue;
      }

      const Eigen::Vector3f local = body_to_sc * Eigen::Vector3f{point.x, point.y, point.z};
      // Positioning_Module 的原版 SC 不带高度带和最小半径参数，进入前在节点侧保留这些约束。
      if (enable_descriptor_z_filter_ &&
        (local.z() < descriptor_min_z_m_ || local.z() > descriptor_max_z_m_))
      {
        continue;
      }

      const double radius = std::hypot(static_cast<double>(local.x()), static_cast<double>(local.y()));
      if (radius < min_radius_m_ || radius >= max_radius_m_) {
        continue;
      }

      SCPointType sc_point;
      sc_point.x = local.x();
      sc_point.y = local.y();
      sc_point.z = local.z();
      sc_point.intensity = point.intensity;
      output.push_back(sc_point);
    }

    output.width = static_cast<std::uint32_t>(output.size());
    output.height = 1;
    output.is_dense = false;
    return output;
  }

  Eigen::MatrixXd make_descriptor(const Cloud & cloud, const Eigen::Quaternionf & pose_rotation) const
  {
    auto sc_cloud = make_scan_context_cloud(cloud, pose_rotation);
    if (sc_cloud.empty()) {
      return Eigen::MatrixXd::Zero(num_rings_, num_sectors_);
    }
    return scan_context_manager_.makeScancontext(sc_cloud);
  }

  std::size_t descriptor_nonzero_bins(const Eigen::MatrixXd & descriptor) const
  {
    return static_cast<std::size_t>(std::count_if(
      descriptor.data(), descriptor.data() + descriptor.size(),
      [](const double value) { return std::abs(value) > 1e-6; }));
  }

  int descriptor_effective_sectors(
    const Eigen::MatrixXd & current,
    const Eigen::MatrixXd & candidate,
    const int shift) const
  {
    if (current.rows() != candidate.rows() || current.cols() != candidate.cols() || current.cols() <= 0) {
      return 0;
    }

    Eigen::MatrixXd candidate_copy = candidate;
    const Eigen::MatrixXd shifted = circshift(candidate_copy, shift);
    int valid_columns = 0;
    for (int col = 0; col < current.cols(); ++col) {
      if (current.col(col).norm() > 1e-9 && shifted.col(col).norm() > 1e-9) {
        ++valid_columns;
      }
    }
    return valid_columns;
  }

  std::vector<MatchResult> detect_candidates(const Eigen::MatrixXd & descriptor) const
  {
    std::vector<MatchResult> results;
    results.reserve(descriptors_.size());
    for (std::size_t i = 0; i < descriptors_.size(); ++i) {
      const auto & historical = descriptors_[i];
      Eigen::MatrixXd current_descriptor = descriptor;
      Eigen::MatrixXd historical_descriptor = historical.descriptor;
      const auto [distance, shift] =
        scan_context_manager_.distanceBtnScanContext(current_descriptor, historical_descriptor);
      if (descriptor_effective_sectors(descriptor, historical.descriptor, shift) < min_match_valid_sectors_) {
        continue;
      }

      MatchResult result;
      result.valid = true;
      result.candidate_id = historical.id;
      result.descriptor_index = i;
      result.pose_index = historical.pose_index;
      result.candidate_pose = historical.pose;
      result.has_candidate_pose = true;
      result.sc_distance = distance;
      result.sector_shift = shift;
      result.yaw_diff_deg = normalize_degrees(
        static_cast<double>(shift) * 360.0 / static_cast<double>(num_sectors_));
      result.record = &historical;
      results.push_back(result);
    }
    std::sort(results.begin(), results.end(), [](const MatchResult & lhs, const MatchResult & rhs) {
      return lhs.sc_distance < rhs.sc_distance;
    });
    if (results.size() > static_cast<std::size_t>(top_k_candidates_)) {
      results.resize(static_cast<std::size_t>(top_k_candidates_));
    }
    return results;
  }

  std::vector<MatchResult> detect_local_candidates(const Eigen::Affine3f & prior_map_t_lidar) const
  {
    struct ScoredMatch
    {
      MatchResult match;
      double distance_xy{0.0};
      double yaw_diff_deg{0.0};
      double score{0.0};
    };

    std::vector<ScoredMatch> scored;
    scored.reserve(poses_.size());
    const auto prior_translation = prior_map_t_lidar.translation();
    const double prior_yaw = rotation_to_rpy(prior_map_t_lidar.rotation()).yaw_deg;
    for (std::size_t i = 0; i < poses_.size(); ++i) {
      const auto & pose_record = poses_[i];
      const auto historical_pose = historical_pose_to_ros(pose_to_affine(pose_record));
      const auto delta = historical_pose.translation() - prior_translation;
      const double distance_xy = std::hypot(static_cast<double>(delta.x()), static_cast<double>(delta.y()));
      if (distance_xy > local_tracking_search_radius_m_) {
        continue;
      }

      const double yaw_diff = std::abs(normalize_degrees(
        rotation_to_rpy(historical_pose.rotation()).yaw_deg - prior_yaw));
      if (yaw_diff > local_tracking_max_yaw_diff_deg_) {
        continue;
      }

      MatchResult result;
      result.valid = true;
      result.candidate_id = pose_record.id;
      result.pose_index = i;
      result.candidate_pose = historical_pose;
      result.has_candidate_pose = true;
      // 局部跟踪直接使用 poses_optimized.txt 最近 keyframe，不依赖 SC 分数。
      result.sc_distance = 0.0;
      result.yaw_diff_deg = yaw_diff;
      // 排序只按平面距离，避免朝向差把真正最近的 keyframe 挤出 top-K。
      // 候选 keyframe 的朝向会作为 GICP 初值朝向（见 run_local_tracking_gicp），
      // target 子图仍按位置球形裁剪，与朝向无关。
      scored.push_back(ScoredMatch{
        result,
        distance_xy,
        yaw_diff,
        distance_xy});
    }

    std::sort(scored.begin(), scored.end(), [](const ScoredMatch & lhs, const ScoredMatch & rhs) {
      return lhs.score < rhs.score;
    });
    if (scored.size() > static_cast<std::size_t>(local_tracking_max_candidates_)) {
      scored.resize(static_cast<std::size_t>(local_tracking_max_candidates_));
    }

    std::vector<MatchResult> results;
    results.reserve(scored.size());
    for (const auto & item : scored) {
      results.push_back(item.match);
    }
    return results;
  }

  Cloud::Ptr crop_global_map_around_pose(
    const Eigen::Affine3f & pose,
    const double radius) const
  {
    auto output = std::make_shared<Cloud>();
    if (!global_map_ || global_map_->empty() || radius <= 0.0) {
      return output;
    }

    std::vector<int> indices;
    std::vector<float> distances;
    Point search;
    search.x = pose.translation().x();
    search.y = pose.translation().y();
    search.z = pose.translation().z();
    if (global_map_tree_.radiusSearch(search, radius, indices, distances) <= 0) {
      return output;
    }

    output->reserve(indices.size());
    for (const int index : indices) {
      if (index >= 0 && static_cast<std::size_t>(index) < global_map_->size()) {
        output->push_back(global_map_->points[static_cast<std::size_t>(index)]);
      }
    }
    output->width = static_cast<std::uint32_t>(output->size());
    output->height = 1;
    output->is_dense = false;
    return output;
  }

  Cloud::Ptr build_candidate_target_submap(const MatchResult & candidate) const
  {
    if (!match_has_pose(candidate)) {
      return std::make_shared<Cloud>();
    }
    return crop_global_map_around_pose(match_pose(candidate), target_submap_pose_radius_m_);
  }

  // 方案A target：把局部候选（= odom prior 固定范围内最近的 keyframe）各自的原始 PCD
  // 按各自 map 位姿拼到 map 系，合并成一个共享 target。与全局图裁剪不同，这里不做动态剔除/
  // 全局体素/帧间漂移，保持每个 keyframe 单帧自洽，和 BEVPlace verifier 的目标一致。
  Cloud::Ptr build_keyframe_target_submap(const std::vector<MatchResult> & candidates) const
  {
    std::vector<Cloud::Ptr> clouds;
    clouds.reserve(candidates.size());
    for (const auto & candidate : candidates) {
      if (!match_has_pose(candidate)) {
        continue;
      }
      const std::size_t pose_index = match_pose_index(candidate);
      if (pose_index >= poses_.size()) {
        continue;
      }
      try {
        auto keyframe_local = historical_cloud_to_ros(load_cloud(poses_[pose_index].pcd_path));
        clouds.push_back(transform_cloud(keyframe_local, match_pose(candidate)));
      } catch (const std::exception & e) {
        RCLCPP_WARN(
          get_logger(),
          "skip unreadable keyframe PCD (id=%u): %s", candidate.candidate_id, e.what());
      }
    }
    return merge_clouds(clouds);
  }

  FeatureCloud prepare_source_feature_cloud(const Cloud::Ptr & source_local) const
  {
    auto cloud = filter_cloud(
      source_local,
      enable_feature_range_filter_,
      feature_min_range_m_,
      feature_max_range_m_,
      enable_feature_z_filter_,
      feature_min_z_m_,
      feature_max_z_m_);
    cloud = voxel_downsample(cloud, feature_voxel_leaf_size_);
    cloud = limit_points(cloud, max_feature_points_);
    return FeatureCloud{cloud, to_teaser_cloud(cloud), compute_fpfh(cloud)};
  }

  FeatureCloud prepare_target_feature_cloud(
    const Cloud::Ptr & target_map,
    const Eigen::Affine3f & candidate_map_t_lidar) const
  {
    auto local = transform_cloud(target_map, candidate_map_t_lidar.inverse());
    local = filter_cloud(
      local,
      enable_feature_range_filter_,
      feature_min_range_m_,
      feature_max_range_m_,
      enable_feature_z_filter_,
      feature_min_z_m_,
      feature_max_z_m_);
    local = voxel_downsample(local, feature_voxel_leaf_size_);
    local = limit_points(local, max_feature_points_);
    auto map_cloud = transform_cloud(local, candidate_map_t_lidar);
    return FeatureCloud{map_cloud, to_teaser_cloud(map_cloud), compute_fpfh(map_cloud)};
  }

  Cloud::Ptr prepare_source_registration_cloud(const Cloud::Ptr & source_local) const
  {
    auto cloud = filter_cloud(
      source_local,
      enable_registration_range_filter_,
      registration_min_range_m_,
      registration_max_range_m_,
      enable_registration_z_filter_,
      registration_min_z_m_,
      registration_max_z_m_);
    return voxel_downsample(cloud, registration_voxel_leaf_size_);
  }

  Cloud::Ptr prepare_target_registration_cloud(
    const Cloud::Ptr & target_map,
    const Eigen::Affine3f & candidate_map_t_lidar) const
  {
    auto local = transform_cloud(target_map, candidate_map_t_lidar.inverse());
    local = filter_cloud(
      local,
      enable_registration_range_filter_,
      registration_min_range_m_,
      registration_max_range_m_,
      enable_registration_z_filter_,
      registration_min_z_m_,
      registration_max_z_m_);
    local = voxel_downsample(local, registration_voxel_leaf_size_);
    return transform_cloud(local, candidate_map_t_lidar);
  }

  teaser::PointCloud to_teaser_cloud(const Cloud::Ptr & cloud) const
  {
    teaser::PointCloud teaser_cloud;
    if (!cloud) {
      return teaser_cloud;
    }
    teaser_cloud.reserve(cloud->size());
    for (const auto & point : cloud->points) {
      if (std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z)) {
        teaser_cloud.push_back({point.x, point.y, point.z});
      }
    }
    return teaser_cloud;
  }

  pcl::PointCloud<pcl::FPFHSignature33>::Ptr compute_fpfh(const Cloud::Ptr & cloud) const
  {
    auto features = pcl::PointCloud<pcl::FPFHSignature33>::Ptr(new pcl::PointCloud<pcl::FPFHSignature33>);
    if (!cloud || cloud->empty()) {
      return features;
    }

    auto xyz = pcl::PointCloud<pcl::PointXYZ>::Ptr(new pcl::PointCloud<pcl::PointXYZ>);
    xyz->reserve(cloud->size());
    for (const auto & point : cloud->points) {
      if (std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z)) {
        xyz->push_back(pcl::PointXYZ{point.x, point.y, point.z});
      }
    }
    xyz->width = static_cast<std::uint32_t>(xyz->size());
    xyz->height = 1;
    xyz->is_dense = false;
    if (xyz->empty()) {
      return features;
    }

    auto normals = pcl::PointCloud<pcl::Normal>::Ptr(new pcl::PointCloud<pcl::Normal>);
    pcl::NormalEstimationOMP<pcl::PointXYZ, pcl::Normal> normal_estimation;
    normal_estimation.setInputCloud(xyz);
    normal_estimation.setSearchMethod(
      pcl::search::KdTree<pcl::PointXYZ>::Ptr(new pcl::search::KdTree<pcl::PointXYZ>));
    normal_estimation.setRadiusSearch(fpfh_normal_radius_m_);
    normal_estimation.compute(*normals);

    pcl::FPFHEstimationOMP<pcl::PointXYZ, pcl::Normal, pcl::FPFHSignature33> fpfh;
    fpfh.setInputCloud(xyz);
    fpfh.setInputNormals(normals);
    fpfh.setSearchMethod(
      pcl::search::KdTree<pcl::PointXYZ>::Ptr(new pcl::search::KdTree<pcl::PointXYZ>));
    fpfh.setRadiusSearch(fpfh_radius_m_);
    fpfh.compute(*features);
    return features;
  }

  std::vector<std::pair<int, int>> match_fpfh(
    const pcl::PointCloud<pcl::FPFHSignature33>::Ptr & source_features,
    const pcl::PointCloud<pcl::FPFHSignature33>::Ptr & target_features) const
  {
    std::vector<std::pair<int, int>> correspondences;
    if (!source_features || !target_features || source_features->empty() || target_features->empty()) {
      return correspondences;
    }

    pcl::KdTreeFLANN<pcl::FPFHSignature33> target_tree;
    target_tree.setInputCloud(target_features);
    pcl::KdTreeFLANN<pcl::FPFHSignature33> source_tree;
    if (teaser_use_crosscheck_) {
      source_tree.setInputCloud(source_features);
    }

    std::vector<int> indices(1);
    std::vector<float> distances(1);
    std::vector<int> reverse_indices(1);
    std::vector<float> reverse_distances(1);
    for (std::size_t i = 0; i < source_features->size(); ++i) {
      const auto & source_feature = source_features->points[i];
      if (!fpfh_is_finite(source_feature)) {
        continue;
      }
      if (target_tree.nearestKSearch(source_feature, 1, indices, distances) <= 0) {
        continue;
      }
      const int target_index = indices.front();
      if (target_index < 0 ||
        static_cast<std::size_t>(target_index) >= target_features->size() ||
        !fpfh_is_finite(target_features->points[static_cast<std::size_t>(target_index)]))
      {
        continue;
      }
      if (teaser_use_crosscheck_) {
        if (source_tree.nearestKSearch(
            target_features->points[static_cast<std::size_t>(target_index)],
            1,
            reverse_indices,
            reverse_distances) <= 0 ||
          reverse_indices.front() != static_cast<int>(i))
        {
          continue;
        }
      }
      correspondences.emplace_back(static_cast<int>(i), target_index);
    }
    return correspondences;
  }

  TeaserResult run_teaser(const FeatureCloud & source, const FeatureCloud & target) const
  {
    TeaserResult result;
    if (source.teaser_cloud.size() < static_cast<std::size_t>(min_feature_points_) ||
      target.teaser_cloud.size() < static_cast<std::size_t>(min_feature_points_))
    {
      result.reason = "sparse_features";
      return result;
    }

    if (!source.features || !target.features || source.features->empty() || target.features->empty()) {
      result.reason = "fpfh_empty";
      return result;
    }

    auto correspondences = match_fpfh(source.features, target.features);
    result.correspondences = correspondences.size();
    if (correspondences.size() < static_cast<std::size_t>(min_teaser_correspondences_)) {
      result.reason = "few_correspondences";
      return result;
    }

    teaser::RobustRegistrationSolver::Params params;
    params.noise_bound = teaser_noise_bound_m_;
    params.cbar2 = 1.0;
    params.estimate_scaling = false;
    params.rotation_estimation_algorithm =
      teaser::RobustRegistrationSolver::ROTATION_ESTIMATION_ALGORITHM::GNC_TLS;
    params.rotation_max_iterations = static_cast<std::size_t>(teaser_rotation_max_iterations_);
    params.rotation_gnc_factor = teaser_rotation_gnc_factor_;
    params.rotation_cost_threshold = teaser_rotation_cost_threshold_;
    params.rotation_tim_graph =
      teaser::RobustRegistrationSolver::INLIER_GRAPH_FORMULATION::CHAIN;
    params.inlier_selection_mode =
      teaser::RobustRegistrationSolver::INLIER_SELECTION_MODE::PMC_HEU;
    params.max_clique_time_limit = teaser_max_clique_time_limit_sec_;
    params.max_clique_exact_solution = false;

    const auto start = std::chrono::steady_clock::now();
    teaser::RobustRegistrationSolver solver(params);
    const auto solution = solver.solve(source.teaser_cloud, target.teaser_cloud, correspondences);
    const auto finish = std::chrono::steady_clock::now();
    result.solve_ms =
      std::chrono::duration_cast<std::chrono::duration<double, std::milli>>(finish - start).count();

    if (!solution.valid || !solution.rotation.allFinite() || !solution.translation.allFinite()) {
      result.reason = "invalid_solution";
      return result;
    }

    result.map_t_lidar = Eigen::Affine3f::Identity();
    result.map_t_lidar.linear() = solution.rotation.cast<float>();
    result.map_t_lidar.translation() = solution.translation.cast<float>();
    result.valid = true;
    result.reason = "ok";
    return result;
  }

  RegistrationAttempt run_gicp(
    const MatchResult & candidate,
    const TeaserResult & teaser,
    const Cloud::Ptr & source,
    const Cloud::Ptr & target,
    const Eigen::Affine3f & odom_t_lidar) const
  {
    return run_gicp_with_initial(
      candidate, teaser.map_t_lidar, source, target, odom_t_lidar,
      teaser.correspondences, teaser.solve_ms);
  }

  RegistrationAttempt run_gicp_with_initial(
    const MatchResult & candidate,
    const Eigen::Affine3f & initial_map_t_lidar,
    const Cloud::Ptr & source,
    const Cloud::Ptr & target,
    const Eigen::Affine3f & odom_t_lidar,
    const std::size_t correspondences = 0,
    const double solve_ms = 0.0) const
  {
    RegistrationAttempt attempt;
    attempt.correspondences = correspondences;
    attempt.teaser_ms = solve_ms;
    attempt.teaser_map_t_lidar = initial_map_t_lidar;
    if (!source || !target || source->empty() || target->empty()) {
      return attempt;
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

    attempt.aligned.reset(new Cloud);
    gicp.align(*attempt.aligned, initial_map_t_lidar.matrix());
    attempt.converged = gicp.hasConverged();
    attempt.map_t_lidar = Eigen::Affine3f(gicp.getFinalTransformation());
    attempt.valid = attempt.aligned && !attempt.aligned->empty() && affine_is_finite(attempt.map_t_lidar);
    apply_ground_vehicle_constraint_if_needed(attempt, source, odom_t_lidar);
    update_attempt_metrics(candidate, attempt, target, odom_t_lidar);
    return attempt;
  }

  RegistrationAttempt run_local_tracking_gicp(
    const MatchResult & candidate,
    const Eigen::Affine3f & prior_map_t_lidar,
    const Cloud::Ptr & source,
    const Cloud::Ptr & target,
    const Eigen::Affine3f & odom_t_lidar) const
  {
    // odom prior 的 yaw 有轮速累积误差，单次 GICP 容易卡在 yaw 局部极小。
    // 围绕 prior 做小范围多角度 GICP（0° + ±step*N），valid 优先、failed 兜底，取最优。
    std::vector<double> yaw_offsets{0.0};
    if (enable_local_tracking_yaw_search_) {
      for (int step = 1; step <= local_tracking_yaw_search_steps_; ++step) {
        const double offset_deg = local_tracking_yaw_search_step_deg_ * step;
        yaw_offsets.push_back(offset_deg);
        yaw_offsets.push_back(-offset_deg);
      }
    }

    // 关键帧自带朝向是比 odom prior yaw 更强的先验：转弯时轮速 odom yaw 漂移会污染 GICP 起点，
    // 即使关键帧选对也会配不上。这里用关键帧方向替换初值朝向，平移仍用 odom prior 保持连续性，
    // yaw 搜索围绕关键帧 yaw 做小范围修正（关键帧朝向已准，搜索主要兜底小角度偏差）。
    Eigen::Affine3f base_pose = prior_map_t_lidar;
    if (match_has_pose(candidate)) {
      base_pose.linear() = match_pose(candidate).linear();
    }

    RegistrationAttempt best_valid;
    RegistrationAttempt best_failed;
    bool has_valid = false;
    bool has_failed = false;
    for (const double yaw_offset_deg : yaw_offsets) {
      Eigen::Affine3f hypothesis = base_pose;
      hypothesis.linear() = Eigen::AngleAxisf(
        static_cast<float>(yaw_offset_deg * kPi / 180.0),
        Eigen::Vector3f::UnitZ()).toRotationMatrix() * base_pose.linear();

      const auto attempt = run_gicp_with_initial(
        candidate, hypothesis, source, target, odom_t_lidar);
      const auto reasons = evaluate_attempt(candidate, attempt, odom_t_lidar, false, true);

      if (reasons.empty()) {
        if (!has_valid || attempt_score(attempt) > attempt_score(best_valid)) {
          best_valid = attempt;
          has_valid = true;
        }
      } else if (!has_failed || attempt_score(attempt) > attempt_score(best_failed)) {
        best_failed = attempt;
        has_failed = true;
      }
    }
    return has_valid ? best_valid : best_failed;
  }

  void apply_ground_vehicle_constraint_if_needed(
    RegistrationAttempt & attempt,
    const Cloud::Ptr & source,
    const Eigen::Affine3f & odom_t_lidar) const
  {
    if (!constrain_registration_to_ground_vehicle_ || !source || source->empty()) {
      return;
    }
    const Eigen::Affine3f map_t_odom_raw = attempt.map_t_lidar * odom_t_lidar.inverse();
    const Eigen::Affine3f map_t_odom_ground = planarize_map_to_odom(map_t_odom_raw);
    attempt.map_t_lidar = map_t_odom_ground * odom_t_lidar;
    attempt.aligned.reset(new Cloud);
    pcl::transformPointCloud(*source, *attempt.aligned, attempt.map_t_lidar.matrix());
  }

  void update_attempt_metrics(
    const MatchResult & candidate,
    RegistrationAttempt & attempt,
    const Cloud::Ptr & target,
    const Eigen::Affine3f & odom_t_lidar) const
  {
    if (!attempt.aligned || attempt.aligned->empty()) {
      pcl::transformPointCloud(*target, *attempt.aligned, Eigen::Matrix4f::Identity());
    }
    const auto source_metrics = nearest_error_metrics(
      attempt.aligned, target, fitness_score_max_range_, overlap_distance_m_, enable_planar_metric_);
    const auto target_metrics = nearest_error_metrics(
      target, attempt.aligned, fitness_score_max_range_, overlap_distance_m_, enable_planar_metric_);
    attempt.fitness = source_metrics.mean_squared_error;
    attempt.mean_error_m = source_metrics.mean_error;
    attempt.rmse_m = source_metrics.rmse;
    attempt.p90_error_m = source_metrics.p90_error;
    attempt.inlier_ratio = source_metrics.inlier_ratio;
    attempt.target_inlier_ratio = target_metrics.inlier_ratio;
    attempt.overlap_source_to_target = source_metrics.inlier_ratio;
    attempt.overlap_target_to_source = target_metrics.inlier_ratio;
    attempt.overlap = std::min(attempt.overlap_source_to_target, attempt.overlap_target_to_source);
    attempt.yaw_correction_deg = normalize_degrees(
      rotation_to_rpy(attempt.map_t_lidar.rotation()).yaw_deg -
      rotation_to_rpy(attempt.teaser_map_t_lidar.rotation()).yaw_deg);
    if (match_has_pose(candidate)) {
      const auto candidate_pose = match_pose(candidate);
      const auto delta = candidate_pose.inverse() * attempt.map_t_lidar;
      attempt.candidate_translation_m = delta.translation().norm();
      attempt.z_diff_m =
        static_cast<double>(attempt.map_t_lidar.translation().z() - candidate_pose.translation().z());
    }
    const Eigen::Affine3f map_t_odom_raw = attempt.map_t_lidar * odom_t_lidar.inverse();
    attempt.map_t_odom =
      publish_planar_map_to_odom_ ? planarize_map_to_odom(map_t_odom_raw) : map_t_odom_raw;
    const auto passable = evaluate_passable_area(attempt.map_t_lidar.translation());
    attempt.passable_area_checked = passable.checked;
    attempt.passable_area_ok = passable.ok;
    attempt.passable_free_ratio = passable.free_ratio;
    attempt.passable_occupied_ratio = passable.occupied_ratio;
    attempt.passable_unknown_ratio = passable.unknown_ratio;
    attempt.passable_out_of_bounds_ratio = passable.out_of_bounds_ratio;
    attempt.quality_score = attempt_score(attempt);
  }

  PassableAreaResult evaluate_passable_area(const Eigen::Vector3f & map_position) const
  {
    PassableAreaResult result;
    if (!enable_passable_area_check_) {
      return result;
    }
    result.checked = true;
    result.ok = false;
    if (!passable_grid_.loaded) {
      return result;
    }

    std::size_t free_cells = 0;
    std::size_t occupied_cells = 0;
    std::size_t unknown_cells = 0;
    std::size_t out_of_bounds_cells = 0;
    std::size_t total_cells = 0;
    const double radius = passable_robot_radius_m_;
    const double step = std::max(passable_sample_step_m_, 0.01);

    for (double dx = -radius; dx <= radius + 1e-6; dx += step) {
      for (double dy = -radius; dy <= radius + 1e-6; dy += step) {
        if (dx * dx + dy * dy > radius * radius + 1e-6) {
          continue;
        }
        ++total_cells;
        int8_t cell = -1;
        if (!lookup_passable_cell(
            passable_grid_,
            static_cast<double>(map_position.x()) + dx,
            static_cast<double>(map_position.y()) + dy,
            cell))
        {
          ++out_of_bounds_cells;
          continue;
        }
        if (cell == 0) {
          ++free_cells;
        } else if (cell > 0) {
          ++occupied_cells;
        } else {
          ++unknown_cells;
        }
      }
    }

    if (total_cells == 0) {
      int8_t cell = -1;
      total_cells = 1;
      if (!lookup_passable_cell(
          passable_grid_,
          static_cast<double>(map_position.x()),
          static_cast<double>(map_position.y()),
          cell))
      {
        out_of_bounds_cells = 1;
      } else if (cell == 0) {
        free_cells = 1;
      } else if (cell > 0) {
        occupied_cells = 1;
      } else {
        unknown_cells = 1;
      }
    }

    const double total = static_cast<double>(total_cells);
    result.free_ratio = static_cast<double>(free_cells) / total;
    result.occupied_ratio = static_cast<double>(occupied_cells) / total;
    result.unknown_ratio = static_cast<double>(unknown_cells) / total;
    result.out_of_bounds_ratio = static_cast<double>(out_of_bounds_cells) / total;
    const double allowed_ratio =
      result.free_ratio + (passable_allow_unknown_ ? result.unknown_ratio : 0.0);
    result.ok = occupied_cells == 0 && out_of_bounds_cells == 0 &&
      allowed_ratio >= passable_min_free_ratio_;
    return result;
  }

  std::vector<std::string> evaluate_attempt(
    const MatchResult & candidate,
    const RegistrationAttempt & attempt,
    const Eigen::Affine3f & odom_t_lidar,
    const bool require_teaser_correspondences,
    const bool enforce_jump_gate) const
  {
    std::vector<std::string> reasons;
    if (!attempt.valid) {
      reasons.push_back("gicp_invalid");
    }
    const bool convergence_required = require_gicp_convergence_ ||
      (!require_teaser_correspondences && local_tracking_require_gicp_convergence_);
    if (convergence_required && !attempt.converged) {
      reasons.push_back("gicp_not_converged");
    }
    if (candidate.sc_distance > max_sc_distance_) {
      reasons.push_back("sc_distance");
    }
    if (!std::isfinite(attempt.fitness) || attempt.fitness > max_fitness_score_) {
      reasons.push_back("fitness");
    }
    if (!std::isfinite(attempt.mean_error_m) || attempt.mean_error_m > max_mean_error_m_) {
      reasons.push_back("mean_error");
    }
    if (!std::isfinite(attempt.rmse_m) || attempt.rmse_m > max_rmse_m_) {
      reasons.push_back("rmse");
    }
    if (!std::isfinite(attempt.p90_error_m) || attempt.p90_error_m > max_p90_error_m_) {
      reasons.push_back("p90_error");
    }
    if (attempt.inlier_ratio < min_inlier_ratio_) {
      reasons.push_back("inlier_ratio");
    }
    // 局部跟踪的 target submap 会故意裁得比当前 source 大，target->source 比例天然偏低。
    // 因此局部跟踪用 source->target overlap 认证当前点云是否贴到地图；
    // 全局重定位仍使用双向 overlap 的较小值，避免错误候选被放过。
    const double overlap_for_gate =
      require_teaser_correspondences ? attempt.overlap : attempt.overlap_source_to_target;
    if (overlap_for_gate < min_overlap_ratio_) {
      reasons.push_back("overlap");
    }
    if (require_teaser_correspondences &&
      attempt.correspondences < static_cast<std::size_t>(min_teaser_correspondences_))
    {
      reasons.push_back("teaser_correspondences");
    }
    if (attempt.candidate_translation_m > max_candidate_translation_m_) {
      reasons.push_back("candidate_translation");
    }
    if (std::abs(attempt.z_diff_m) > max_z_diff_m_) {
      reasons.push_back("z");
    }
    const auto map_lidar_rpy = rotation_to_rpy(attempt.map_t_lidar.rotation());
    if (std::abs(map_lidar_rpy.roll_deg) > max_roll_pitch_deg_ ||
      std::abs(map_lidar_rpy.pitch_deg) > max_roll_pitch_deg_)
    {
      reasons.push_back("roll_pitch");
    }
    const auto map_odom_rpy = rotation_to_rpy(attempt.map_t_odom.rotation());
    if (std::abs(map_odom_rpy.roll_deg) > max_map_odom_roll_pitch_deg_ ||
      std::abs(map_odom_rpy.pitch_deg) > max_map_odom_roll_pitch_deg_)
    {
      reasons.push_back("map_odom_roll_pitch");
    }
    if (std::abs(attempt.yaw_correction_deg) > max_yaw_correction_deg_) {
      reasons.push_back("yaw_correction");
    }
    if (enable_passable_area_check_ && attempt.passable_area_checked && !attempt.passable_area_ok) {
      reasons.push_back("passable_area");
    }
    if (has_localization_ && enforce_jump_gate) {
      const auto [jump_xy, jump_yaw] =
        map_odom_delta_xy_yaw(map_to_odom_target(), attempt.map_t_odom);
      const auto jump_limits = current_map_odom_jump_limits(require_teaser_correspondences);
      if (jump_xy > jump_limits.max_xy_m) {
        reasons.push_back("map_odom_jump");
      }
      if (jump_yaw > jump_limits.max_yaw_deg) {
        reasons.push_back("map_odom_yaw_jump");
      }
    }
    (void)odom_t_lidar;
    return reasons;
  }

  Eigen::Affine3f planarize_map_to_odom(const Eigen::Affine3f & map_t_odom) const
  {
    const auto rpy = rotation_to_rpy(map_t_odom.rotation());
    Eigen::Affine3f planar = Eigen::Affine3f::Identity();
    planar.linear() =
      Eigen::AngleAxisf(static_cast<float>(rpy.yaw_deg * kPi / 180.0), Eigen::Vector3f::UnitZ()).toRotationMatrix();
    planar.translation() = map_t_odom.translation();
    planar.translation().z() = static_cast<float>(planar_map_odom_z_);
    return planar;
  }

  std::pair<double, double> map_odom_delta_xy_yaw(
    const Eigen::Affine3f & reference_map_t_odom,
    const Eigen::Affine3f & current_map_t_odom) const
  {
    const Eigen::Affine3f delta = reference_map_t_odom.inverse() * current_map_t_odom;
    const auto translation = delta.translation();
    const double delta_xy = std::hypot(static_cast<double>(translation.x()), static_cast<double>(translation.y()));
    const double delta_yaw =
      std::abs(normalize_degrees(rotation_to_rpy(delta.rotation()).yaw_deg));
    return {delta_xy, delta_yaw};
  }

  bool confirm_initial_localization(const RegistrationAttempt & attempt)
  {
    if (!require_initial_confirmation_ || initial_confirmation_count_ <= 1) {
      return true;
    }
    initial_vote_history_.push_back(VoteRecord{attempt.map_t_odom});
    while (initial_vote_history_.size() > static_cast<std::size_t>(initial_vote_window_size_)) {
      initial_vote_history_.pop_front();
    }

    int votes = 0;
    for (const auto & vote : initial_vote_history_) {
      const auto [xy, yaw] = map_odom_delta_xy_yaw(vote.map_t_odom, attempt.map_t_odom);
      if (xy <= initial_confirmation_max_translation_m_ &&
        yaw <= initial_confirmation_max_yaw_deg_)
      {
        ++votes;
      }
    }
    return votes >= initial_confirmation_count_;
  }

  Eigen::Affine3f historical_pose_to_ros(const Eigen::Affine3f & raw_pose) const
  {
    Eigen::Affine3f converted = Eigen::Affine3f::Identity();
    converted.matrix() = raw_fastlio_to_ros_h_ * raw_pose.matrix() * raw_fastlio_to_ros_h_.inverse();
    return converted;
  }

  void publish_keyframe_markers()
  {
    if (!keyframe_marker_pub_ || poses_.empty()) {
      return;
    }
    visualization_msgs::msg::MarkerArray array;
    const auto now = get_clock()->now();
    const std::size_t n = poses_.size();
    array.markers.reserve(n);
    for (std::size_t i = 0; i < n; ++i) {
      const auto ros_pose = historical_pose_to_ros(pose_to_affine(poses_[i]));
      visualization_msgs::msg::Marker marker;
      marker.header.frame_id = map_frame_;
      marker.header.stamp = now;
      marker.ns = "keyframes";
      marker.id = static_cast<int32_t>(i);
      marker.type = visualization_msgs::msg::Marker::SPHERE;
      marker.action = visualization_msgs::msg::Marker::ADD;
      marker.pose.position.x = ros_pose.translation().x();
      marker.pose.position.y = ros_pose.translation().y();
      marker.pose.position.z = ros_pose.translation().z();
      marker.pose.orientation.w = 1.0;
      marker.scale.x = marker.scale.y = marker.scale.z = 0.12;
      // 按建图时间顺序从蓝渐变到黄；起点绿、终点红，便于看出关键帧采集方向。
      const double t = n > 1 ? static_cast<double>(i) / static_cast<double>(n - 1) : 0.0;
      marker.color.r = static_cast<float>(0.2 + 0.8 * t);
      marker.color.g = static_cast<float>(0.4 + 0.4 * t);
      marker.color.b = static_cast<float>(0.9 * (1.0 - t));
      marker.color.a = 1.0f;
      if (i == 0) {
        marker.color.r = 0.0f; marker.color.g = 1.0f; marker.color.b = 0.0f;
      } else if (i + 1 == n) {
        marker.color.r = 1.0f; marker.color.g = 0.0f; marker.color.b = 0.0f;
      }
      array.markers.push_back(marker);
    }
    keyframe_marker_pub_->publish(array);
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

  int resolved_registration_threads() const
  {
    if (small_gicp_num_threads_ > 0) {
      return small_gicp_num_threads_;
    }
    const auto hardware_threads = std::thread::hardware_concurrency();
    return hardware_threads > 0 ? static_cast<int>(hardware_threads) : 4;
  }

  int current_local_tracking_failure_threshold() const
  {
    // 手动初值是用户明确给出的先验，应比自动模式更有耐心；
    // 避免少数几帧 GICP 质量门槛未过时马上切回全局随机候选。
    if (manual_initial_pose_active_) {
      return manual_local_tracking_failure_threshold_;
    }
    return local_tracking_failure_threshold_;
  }

  JumpGateLimits current_map_odom_jump_limits(const bool require_teaser_correspondences) const
  {
    // 全局候选已经经过 Scan Context/TEASER 粗筛，局部跟踪才需要区分稳态和恢复阶段。
    // 只有人工/外部初值尚未被 GICP 接受时允许较大修正。
    // 普通局部跟踪失败不能自动放宽门槛，否则一次拒绝后下一帧反而可能接受同一异常跳变。
    const bool local_recovery =
      !require_teaser_correspondences && manual_initial_pose_active_;
    if (local_recovery) {
      return {recovery_max_map_odom_jump_m_, recovery_max_map_odom_jump_yaw_deg_};
    }
    return {max_map_odom_jump_m_, max_map_odom_jump_yaw_deg_};
  }

  Eigen::Affine3f map_to_odom_target() const
  {
    std::lock_guard<std::mutex> lock(map_odom_mutex_);
    return target_map_t_odom_;
  }

  Eigen::Affine3f set_map_to_odom_target(
    const Eigen::Affine3f & map_t_odom,
    const bool apply_immediately)
  {
    std::lock_guard<std::mutex> lock(map_odom_mutex_);
    const bool first_localization = !has_localization_.load(std::memory_order_acquire);
    target_map_t_odom_ = map_t_odom;
    if (first_localization || apply_immediately || !enable_map_odom_smoothing_) {
      last_map_t_odom_ = map_t_odom;
    }
    map_odom_filter_time_ = std::chrono::steady_clock::now();
    // release 保证广播线程看到 has_localization_=true 时，目标值和广播值都已写完。
    has_localization_.store(true, std::memory_order_release);
    return last_map_t_odom_;
  }

  void advance_map_to_odom_locked(const double dt_sec)
  {
    if (!enable_map_odom_smoothing_ || dt_sec <= 0.0) {
      last_map_t_odom_ = target_map_t_odom_;
      return;
    }

    // 平移在 map 坐标系下限速，避免一次 GICP 修正让 Nav2 的局部参考路径瞬移。
    Eigen::Vector3f translation = last_map_t_odom_.translation();
    const Eigen::Vector3f translation_error = target_map_t_odom_.translation() - translation;
    const double translation_distance = static_cast<double>(translation_error.head<2>().norm());
    const double max_translation_step = map_odom_max_translation_rate_mps_ * dt_sec;
    if (translation_distance <= max_translation_step || translation_distance <= 1e-9) {
      translation.x() = target_map_t_odom_.translation().x();
      translation.y() = target_map_t_odom_.translation().y();
    } else {
      const float scale = static_cast<float>(max_translation_step / translation_distance);
      translation.x() += translation_error.x() * scale;
      translation.y() += translation_error.y() * scale;
    }
    translation.z() = target_map_t_odom_.translation().z();

    const double current_yaw = rotation_to_rpy(last_map_t_odom_.rotation()).yaw_deg;
    const double target_yaw = rotation_to_rpy(target_map_t_odom_.rotation()).yaw_deg;
    const double yaw_error = normalize_degrees(target_yaw - current_yaw);
    const double max_yaw_step = map_odom_max_yaw_rate_degps_ * dt_sec;
    const double yaw_step = std::clamp(yaw_error, -max_yaw_step, max_yaw_step);

    last_map_t_odom_.setIdentity();
    last_map_t_odom_.translation() = translation;
    last_map_t_odom_.linear() = Eigen::AngleAxisf(
      static_cast<float>((current_yaw + yaw_step) * kPi / 180.0),
      Eigen::Vector3f::UnitZ()).toRotationMatrix();
  }

  void publish_latest_map_to_odom()
  {
    Eigen::Affine3f map_t_odom;
    {
      std::lock_guard<std::mutex> lock(map_odom_mutex_);
      if (!has_localization_.load(std::memory_order_acquire)) {
        return;
      }
      const auto now_steady = std::chrono::steady_clock::now();
      const double dt_sec = map_odom_filter_time_ == std::chrono::steady_clock::time_point{} ?
        map_odom_publish_period_sec_ :
        std::chrono::duration<double>(now_steady - map_odom_filter_time_).count();
      map_odom_filter_time_ = now_steady;
      advance_map_to_odom_locked(dt_sec);
      map_t_odom = last_map_t_odom_;
    }

    // map->odom 表示当前仍有效的全局校正。持续使用当前 ROS 时间广播，
    // 避免 Nav2 因最后一帧点云时间戳过旧而拒绝整条 TF 链。
    const rclcpp::Time stamp = get_clock()->now();
    if (stamp.nanoseconds() == 0) {
      return;
    }
    tf_broadcaster_->sendTransform(
      affine_to_transform_stamped(map_t_odom, map_frame_, odom_frame_, stamp));
  }

  void publish_debug_clouds(
    const Cloud::Ptr & source_local_raw,
    const Cloud::Ptr & target_raw,
    const Cloud::Ptr & aligned,
    const rclcpp::Time & stamp) const
  {
    if (!publish_debug_clouds_) {
      return;
    }
    publish_cloud(local_submap_pub_, source_local_raw, lidar_frame_, stamp);
    publish_cloud(target_submap_pub_, target_raw, map_frame_, stamp);
    publish_cloud(aligned_submap_pub_, aligned, map_frame_, stamp);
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
    publish_console_status(text);
  }

  void publish_console_status(const std::string & text)
  {
    if (!compact_console_status_) {
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000, "%s", text.c_str());
      return;
    }

    const auto summary = make_console_status(text);
    if (summary.empty()) {
      return;
    }

    const auto now = std::chrono::steady_clock::now();
    const bool first_status =
      last_console_status_time_ == std::chrono::steady_clock::time_point{};
    const bool changed = summary != last_console_status_;
    const bool elapsed = first_status ||
      std::chrono::duration<double>(now - last_console_status_time_).count() >=
      console_status_min_period_sec_;
    if (!changed && !elapsed) {
      return;
    }

    last_console_status_ = summary;
    last_console_status_time_ = now;
    RCLCPP_INFO(get_logger(), "%s", summary.c_str());
  }

  std::string make_console_status(const std::string & text) const
  {
    if (starts_with(text, "auto_localization_started")) {
      return "自动全局定位中：等待当前点云并搜索 Scan Context 候选";
    }
    if (starts_with(text, "waiting_for_manual_initial_pose")) {
      return "等待手动初值：启动全局搜索已关闭，请在 RViz 用 2D Pose Estimate 发布 /initialpose";
    }
    if (starts_with(text, "waiting_for_local_submap")) {
      return "等待当前点云累计：" + extract_token_after(text, "frames=") + " 帧";
    }
    if (starts_with(text, "manual_initial_pose_prior")) {
      return "进入手动初值定位：使用手动位姿作为 prior，后续由 odom + GICP 局部跟踪";
    }
    if (starts_with(text, "manual_initial_pose_accepted")) {
      const auto pose = extract_bracket_after(text, "map_odom_xyzyaw=[");
      return pose.empty() ?
             "手动初值已接收：等待下一轮 GICP 精配准" :
             "手动初值已接收：map->odom[" + pose + "]，等待下一轮 GICP 精配准";
    }
    if (starts_with(text, "reject_manual_initial_pose")) {
      return "手动初值失败：" + compact_failure_reason(text);
    }
    if (starts_with(text, "switch_mode mode=GLOBAL_RECOVERY")) {
      return "局部定位丢失：切换到自动全局重定位";
    }
    if (starts_with(text, "wait_odom_prior")) {
      return "局部定位暂未通过：保持 LOCAL_TRACKING，继续信任 odom，等待下一次 odom prior 校正";
    }
    if (starts_with(text, "pending_stable_vote")) {
      return make_pending_console_status(text);
    }
    if (starts_with(text, "accept ")) {
      return make_accept_console_status(text);
    }

    // 单个候选失败是调试细节，仍保留在 status topic 中，控制台不刷屏。
    if (starts_with(text, "reject candidate=") ||
      starts_with(text, "local_tracking reject candidate=") ||
      starts_with(text, "reject_local_tracking candidate="))
    {
      return "";
    }

    if (starts_with(text, "reject_local_tracking") || contains(text, "local_failures=")) {
      return "局部定位失败：" + compact_failure_reason(text);
    }
    if (starts_with(text, "reject")) {
      return "定位失败：" + compact_failure_reason(text);
    }
    return text;
  }

  std::string make_accept_console_status(const std::string & text) const
  {
    const auto source = extract_token_after(text, "source=");
    const auto mode = extract_token_after(text, "mode=");
    const auto pose = extract_bracket_after(text, "map_lidar_xyzyaw=[");
    const auto mean = extract_token_after(text, "mean=");
    const auto rmse = extract_token_after(text, "rmse=");
    const auto overlap = extract_token_after(text, "overlap=");
    const auto inlier = extract_token_after(text, "inlier=");

    std::ostringstream out;
    out << "定位成功";
    if (!source.empty()) {
      out << '[' << source << ']';
    }
    if (!mode.empty()) {
      out << " mode=" << mode;
    }
    if (!pose.empty()) {
      out << " map中雷达位姿[x,y,z,yaw]=" << pose;
    }
    if (!mean.empty() || !rmse.empty() || !overlap.empty() || !inlier.empty()) {
      out << " 质量";
      if (!mean.empty()) {
        out << " mean=" << mean;
      }
      if (!rmse.empty()) {
        out << " rmse=" << rmse;
      }
      if (!overlap.empty()) {
        out << " overlap=" << overlap;
      }
      if (!inlier.empty()) {
        out << " inlier=" << inlier;
      }
    }
    return out.str();
  }

  std::string make_pending_console_status(const std::string & text) const
  {
    const auto mode = extract_token_after(text, "mode=");
    const auto votes = extract_token_after(text, "votes=");
    const auto mean = extract_token_after(text, "mean=");
    const auto rmse = extract_token_after(text, "rmse=");
    const auto overlap = extract_token_after(text, "overlap=");

    std::ostringstream out;
    out << "自动定位中：候选通过，等待连续稳定确认";
    if (!mode.empty()) {
      out << " mode=" << mode;
    }
    if (!votes.empty()) {
      out << " votes=" << votes;
    }
    if (!mean.empty() || !rmse.empty() || !overlap.empty()) {
      out << " 质量";
      if (!mean.empty()) {
        out << " mean=" << mean;
      }
      if (!rmse.empty()) {
        out << " rmse=" << rmse;
      }
      if (!overlap.empty()) {
        out << " overlap=" << overlap;
      }
    }
    return out.str();
  }

  std::string compact_failure_reason(const std::string & text) const
  {
    std::string reason;
    if (contains(text, "waiting_for_sensor_stamp")) {
      reason = "还没有收到雷达时间戳";
    } else if (contains(text, "missing_tf=")) {
      reason = "缺少 TF " + extract_token_after(text, "missing_tf=");
    } else if (contains(text, "sparse_current_descriptor")) {
      reason = "当前点云 Scan Context 特征太稀疏";
    } else if (contains(text, "no_scan_context_candidate")) {
      reason = "没有找到 Scan Context 候选";
    } else if (contains(text, "source_registration_points=")) {
      reason = "GICP 输入点数不足 points=" + extract_token_after(text, "source_registration_points=");
    } else if (contains(text, "source_points=")) {
      reason = "当前局部点云点数不足 points=" + extract_token_after(text, "source_points=");
    } else if (contains(text, "source_feature_points=")) {
      reason = "TEASER 特征点不足 points=" + extract_token_after(text, "source_feature_points=");
    } else if (contains(text, "no_prior_candidates")) {
      reason = "odom 初值附近没有候选 keyframe";
    } else if (contains(text, "all_prior_candidates_failed")) {
      reason = "odom 初值附近候选全部未通过 GICP 质量门槛";
    } else if (contains(text, "all_feature_candidates_failed")) {
      reason = "自动全局候选全部未通过 TEASER/GICP 质量门槛";
    } else if (contains(text, "ambiguous_candidates")) {
      reason = "候选不唯一，top1 没有明显优于 top2";
    } else if (contains(text, "frame=") && contains(text, "expected=")) {
      reason = "初值坐标系不对 " + extract_token_after(text, "frame=") +
        "，需要 " + extract_token_after(text, "expected=");
    } else {
      const auto raw_reason = extract_token_after(text, "reason=");
      reason = raw_reason.empty() ? text : raw_reason;
    }

    const auto failures = extract_token_after(text, "local_failures=");
    if (!failures.empty()) {
      reason += "，连续失败 " + failures;
    }
    return reason;
  }

  std::string make_reject_status(
    const MatchResult & candidate,
    const RegistrationAttempt & attempt,
    const std::vector<std::string> & reasons) const
  {
    std::ostringstream out;
    out << "reject candidate=" << candidate.candidate_id
        << " keyframe_index=" << match_pose_index(candidate)
        << " sc=" << std::fixed << std::setprecision(3) << candidate.sc_distance
        << " converged=" << (attempt.converged ? 1 : 0)
        << " corr=" << attempt.correspondences
        << " teaser_ms=" << attempt.teaser_ms
        << " fitness=" << attempt.fitness
        << " mean=" << attempt.mean_error_m
        << " rmse=" << attempt.rmse_m
        << " p90=" << attempt.p90_error_m
        << " inlier=" << attempt.inlier_ratio
        << " target_inlier=" << attempt.target_inlier_ratio
        << " overlap=" << attempt.overlap
        << " overlap_st=" << attempt.overlap_source_to_target
        << " overlap_ts=" << attempt.overlap_target_to_source
        << " score=" << attempt.quality_score
        << " yaw_corr=" << attempt.yaw_correction_deg
        << " cand_d=" << attempt.candidate_translation_m
        << " z_diff=" << attempt.z_diff_m;
    if (attempt.passable_area_checked) {
      out << " passable=[" << attempt.passable_free_ratio << ','
          << attempt.passable_occupied_ratio << ','
          << attempt.passable_unknown_ratio << ','
          << attempt.passable_out_of_bounds_ratio << ']';
    }
    out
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
    const std::string & source,
    const MatchResult & candidate,
    const RegistrationAttempt & attempt,
    const Eigen::Affine3f & published_map_t_odom) const
  {
    const auto rpy = rotation_to_rpy(attempt.map_t_odom.rotation());
    const auto published_rpy = rotation_to_rpy(published_map_t_odom.rotation());
    const auto lidar_rpy = rotation_to_rpy(attempt.map_t_lidar.rotation());
    std::ostringstream out;
    out << "accept source=" << source
        << " mode=" << mode_to_string(mode_)
        << " candidate=" << candidate.candidate_id
        << " keyframe_index=" << match_pose_index(candidate)
        << " sc=" << std::fixed << std::setprecision(3) << candidate.sc_distance
        << " converged=" << (attempt.converged ? 1 : 0)
        << " corr=" << attempt.correspondences
        << " teaser_ms=" << attempt.teaser_ms
        << " fitness=" << attempt.fitness
        << " mean=" << attempt.mean_error_m
        << " rmse=" << attempt.rmse_m
        << " p90=" << attempt.p90_error_m
        << " inlier=" << attempt.inlier_ratio
        << " target_inlier=" << attempt.target_inlier_ratio
        << " overlap=" << attempt.overlap
        << " overlap_st=" << attempt.overlap_source_to_target
        << " overlap_ts=" << attempt.overlap_target_to_source
        << " score=" << attempt.quality_score
        << " yaw_corr=" << attempt.yaw_correction_deg
        << " map_lidar_xyzyaw=[" << attempt.map_t_lidar.translation().x() << ','
        << attempt.map_t_lidar.translation().y() << ','
        << attempt.map_t_lidar.translation().z() << ','
        << lidar_rpy.yaw_deg << ']'
        << " map_odom_xyzyaw=[" << attempt.map_t_odom.translation().x() << ','
        << attempt.map_t_odom.translation().y() << ','
        << attempt.map_t_odom.translation().z() << ','
        << rpy.yaw_deg << ']'
        << " map_odom_published_xyzyaw=[" << published_map_t_odom.translation().x() << ','
        << published_map_t_odom.translation().y() << ','
        << published_map_t_odom.translation().z() << ','
        << published_rpy.yaw_deg << ']';
    if (attempt.passable_area_checked) {
      out << " passable=[" << attempt.passable_free_ratio << ','
          << attempt.passable_occupied_ratio << ','
          << attempt.passable_unknown_ratio << ','
          << attempt.passable_out_of_bounds_ratio << ']';
    }
    return out.str();
  }

  std::string make_pending_status(const MatchResult & candidate, const RegistrationAttempt & attempt) const
  {
    std::ostringstream out;
    out << "pending_stable_vote mode=" << mode_to_string(mode_)
        << " candidate=" << candidate.candidate_id
        << " votes=" << initial_vote_history_.size() << '/' << initial_confirmation_count_
        << " sc=" << std::fixed << std::setprecision(3) << candidate.sc_distance
        << " converged=" << (attempt.converged ? 1 : 0)
        << " corr=" << attempt.correspondences
        << " fitness=" << attempt.fitness
        << " mean=" << attempt.mean_error_m
        << " rmse=" << attempt.rmse_m
        << " p90=" << attempt.p90_error_m
        << " inlier=" << attempt.inlier_ratio
        << " overlap=" << attempt.overlap
        << " score=" << attempt.quality_score;
    return out.str();
  }

  std::string session_dir_;
  std::string poses_file_{"poses_optimized.txt"};
  std::string global_map_pcd_{"red_yellow_removed_map.pcd"};
  std::string pointcloud_topic_;
  bool cloud_qos_reliable_{true};
  std::string map_frame_{"map"};
  std::string odom_frame_{"odom"};
  std::string base_frame_{"base_link"};
  std::string lidar_frame_{"imu_link"};
  double tf_lookup_timeout_sec_{0.10};
  bool use_latest_tf_on_extrapolation_{true};

  int min_accumulated_frames_{3};
  int max_accumulated_frames_{30};
  double local_submap_duration_sec_{3.0};
  double local_submap_radius_m_{18.0};
  double local_submap_voxel_leaf_size_{0.20};
  int input_cloud_point_filter_num_{1};
  double input_cloud_voxel_leaf_size_{0.0};
  int input_cloud_max_points_{0};
  bool enable_input_cloud_range_filter_{false};
  double input_cloud_min_range_m_{1.0};
  double input_cloud_max_range_m_{45.0};
  bool enable_input_cloud_z_filter_{false};
  double input_cloud_min_z_m_{-3.5};
  double input_cloud_max_z_m_{5.0};
  double relocalization_period_sec_{4.0};
  double map_odom_publish_period_sec_{0.05};
  bool enable_motion_gate_{false};
  std::string motion_odom_topic_{"/odom"};
  double motion_gate_max_linear_mps_{0.08};
  double motion_gate_max_angular_radps_{0.12};
  double motion_gate_odom_timeout_sec_{0.5};
  bool motion_gate_require_odom_{true};
  bool motion_gate_filter_clouds_{true};
  bool enable_local_tracking_{true};
  bool enable_initial_global_search_{true};
  double local_tracking_search_radius_m_{8.0};
  double local_tracking_max_yaw_diff_deg_{90.0};
  int local_tracking_max_candidates_{8};
  int local_tracking_failure_threshold_{3};
  bool enable_local_tracking_yaw_search_{true};
  double local_tracking_yaw_search_step_deg_{5.0};
  int local_tracking_yaw_search_steps_{6};
  int manual_local_tracking_failure_threshold_{12};
  bool enable_global_recovery_after_local_tracking_lost_{false};

  bool enable_manual_initial_pose_{true};
  std::string manual_initial_pose_topic_{"/initialpose"};
  std::string external_initial_pose_topic_;
  bool external_initial_pose_transient_local_{false};
  bool manual_initial_pose_active_{false};
  bool enable_preset_initial_pose_{false};
  bool preset_initial_pose_applied_{false};
  std::string preset_initial_pose_frame_{"map"};
  double preset_initial_pose_x_m_{0.0};
  double preset_initial_pose_y_m_{0.0};
  double preset_initial_pose_z_m_{0.0};
  double preset_initial_pose_yaw_deg_{0.0};

  int num_rings_{20};
  int num_sectors_{90};
  double min_radius_m_{1.0};
  double max_radius_m_{9.0};
  double scan_context_lidar_height_m_{0.0};
  double scan_context_search_ratio_{0.1};
  bool enable_descriptor_z_filter_{true};
  double descriptor_min_z_m_{-0.2};
  double descriptor_max_z_m_{1.6};
  int min_descriptor_nonzero_bins_{80};
  int min_match_valid_sectors_{10};
  double max_sc_distance_{0.55};
  int top_k_candidates_{20};

  std::string source_forward_axis_{"z"};
  std::string source_left_axis_{"x"};
  std::string source_up_axis_{"y"};
  double source_forward_sign_{-1.0};
  double source_left_sign_{-1.0};
  double source_up_sign_{1.0};
  bool source_already_ros_frame_{true};
  bool level_cloud_{true};

  double global_map_voxel_leaf_size_{0.20};
  double target_submap_pose_radius_m_{8.0};
  bool use_keyframe_target_{false};

  bool enable_feature_range_filter_{true};
  double feature_min_range_m_{1.0};
  double feature_max_range_m_{18.0};
  bool enable_feature_z_filter_{true};
  double feature_min_z_m_{-0.4};
  double feature_max_z_m_{1.8};
  double feature_voxel_leaf_size_{0.35};
  int max_feature_points_{4500};
  int min_feature_points_{80};
  double fpfh_normal_radius_m_{0.7};
  double fpfh_radius_m_{1.2};
  double teaser_noise_bound_m_{0.45};
  int teaser_rotation_max_iterations_{100};
  double teaser_rotation_gnc_factor_{1.4};
  double teaser_rotation_cost_threshold_{1e-6};
  double teaser_max_clique_time_limit_sec_{0.25};
  bool teaser_use_crosscheck_{true};
  int min_teaser_correspondences_{20};

  double registration_voxel_leaf_size_{0.30};
  bool enable_registration_range_filter_{true};
  double registration_min_range_m_{1.0};
  double registration_max_range_m_{28.0};
  bool enable_registration_z_filter_{true};
  double registration_min_z_m_{-0.8};
  double registration_max_z_m_{2.4};
  int gicp_max_iterations_{48};
  double gicp_max_correspondence_distance_{2.0};
  double gicp_transformation_epsilon_{1e-4};
  double gicp_euclidean_fitness_epsilon_{1e-4};
  int small_gicp_num_threads_{6};
  int small_gicp_correspondence_randomness_{15};
  double small_gicp_rotation_epsilon_{1e-4};
  bool require_gicp_convergence_{false};
  bool local_tracking_require_gicp_convergence_{true};

  double fitness_score_max_range_{2.0};
  double max_fitness_score_{1.0};
  double max_mean_error_m_{0.90};
  double max_rmse_m_{1.00};
  double max_p90_error_m_{1.80};
  double overlap_distance_m_{0.65};
  double min_overlap_ratio_{0.18};
  double min_inlier_ratio_{0.18};
  bool enable_candidate_uniqueness_check_{true};
  double min_candidate_score_margin_{5.0};
  double max_candidate_translation_m_{12.0};
  double max_z_diff_m_{1.5};
  bool enable_planar_metric_{false};
  double max_roll_pitch_deg_{12.0};
  double max_map_odom_roll_pitch_deg_{5.0};
  double max_yaw_correction_deg_{90.0};
  double max_map_odom_jump_m_{2.5};
  double max_map_odom_jump_yaw_deg_{25.0};
  double recovery_max_map_odom_jump_m_{2.5};
  double recovery_max_map_odom_jump_yaw_deg_{25.0};
  bool enable_map_odom_smoothing_{true};
  double map_odom_max_translation_rate_mps_{0.05};
  double map_odom_max_yaw_rate_degps_{2.0};
  bool publish_planar_map_to_odom_{true};
  bool constrain_registration_to_ground_vehicle_{true};
  double planar_map_odom_z_{0.0};
  bool enable_passable_area_check_{false};
  std::string passable_map_yaml_;
  double passable_robot_radius_m_{0.35};
  double passable_sample_step_m_{0.15};
  double passable_min_free_ratio_{0.90};
  bool passable_allow_unknown_{false};

  bool require_initial_confirmation_{true};
  int initial_confirmation_count_{2};
  int initial_vote_window_size_{6};
  double initial_confirmation_max_translation_m_{2.0};
  double initial_confirmation_max_yaw_deg_{20.0};

  bool publish_debug_clouds_{true};
  std::string local_submap_topic_;
  std::string target_submap_topic_;
  std::string aligned_submap_topic_;
  std::string status_topic_;
  bool compact_console_status_{true};
  double console_status_min_period_sec_{2.0};
  std::string last_console_status_;
  std::chrono::steady_clock::time_point last_console_status_time_{};

  std::vector<PoseRecord> poses_;
  std::vector<DescriptorRecord> descriptors_;
  Cloud::Ptr global_map_{new Cloud};
  pcl::KdTreeFLANN<Point> global_map_tree_;
  PassableGrid passable_grid_;
  Eigen::Matrix3f raw_fastlio_to_ros_{Eigen::Matrix3f::Identity()};
  Eigen::Matrix4f raw_fastlio_to_ros_h_{Eigen::Matrix4f::Identity()};
  Eigen::Matrix3f input_to_internal_{Eigen::Matrix3f::Identity()};
  Eigen::Matrix4f input_to_internal_h_{Eigen::Matrix4f::Identity()};

  std::mutex buffer_mutex_;
  std::deque<BufferedFrame> frames_;
  rclcpp::Time latest_stamp_{0, 0, RCL_ROS_TIME};
  Eigen::Affine3f latest_odom_t_lidar_{Eigen::Affine3f::Identity()};
  MotionGateState motion_state_;

  std::atomic_bool has_localization_{false};
  LocalizationMode mode_{LocalizationMode::InitialGlobal};
  int local_tracking_failures_{0};
  mutable std::mutex map_odom_mutex_;
  Eigen::Affine3f last_map_t_odom_{Eigen::Affine3f::Identity()};
  Eigen::Affine3f target_map_t_odom_{Eigen::Affine3f::Identity()};
  std::chrono::steady_clock::time_point map_odom_filter_time_{};
  std::deque<VoteRecord> initial_vote_history_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::CallbackGroup::SharedPtr localization_callback_group_;
  rclcpp::CallbackGroup::SharedPtr cloud_callback_group_;
  rclcpp::CallbackGroup::SharedPtr map_odom_callback_group_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr motion_odom_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr manual_initial_pose_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr external_initial_pose_sub_;
  geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr pending_external_initial_pose_;
  rclcpp::TimerBase::SharedPtr relocalization_timer_;
  rclcpp::TimerBase::SharedPtr map_odom_timer_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr local_submap_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr target_submap_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr aligned_submap_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr keyframe_marker_pub_;
  rclcpp::TimerBase::SharedPtr keyframe_marker_timer_;
  bool publish_keyframe_markers_{true};
  std::string keyframe_marker_topic_;
  mutable SCManager scan_context_manager_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::executors::SingleThreadedExecutor map_odom_executor;
  std::thread map_odom_executor_thread;
  try {
    auto node = std::make_shared<TeaserFeatureRelocalizationNode>();
    rclcpp::executors::MultiThreadedExecutor localization_executor(
      rclcpp::ExecutorOptions(), 2);
    localization_executor.add_node(node);

    // TF callback group 显式挂到第二个执行器线程，避免完整导航负载下仍与 GICP 共用调度队列。
    map_odom_executor.add_callback_group(
      node->map_odom_callback_group(), node->get_node_base_interface());
    map_odom_executor_thread = std::thread([&map_odom_executor]() {
      map_odom_executor.spin();
    });

    localization_executor.spin();
    map_odom_executor.cancel();
    if (map_odom_executor_thread.joinable()) {
      map_odom_executor_thread.join();
    }
  } catch (const std::exception & e) {
    map_odom_executor.cancel();
    if (map_odom_executor_thread.joinable()) {
      map_odom_executor_thread.join();
    }
    std::cerr << "teaser_feature_relocalization_node fatal: " << e.what() << std::endl;
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
