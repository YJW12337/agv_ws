#include <pcl/common/transforms.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <Eigen/Geometry>

#include <rclcpp/rclcpp.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <queue>
#include <random>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace
{
using Point = pcl::PointXYZINormal;
using Cloud = pcl::PointCloud<Point>;
using ColorPoint = pcl::PointXYZRGB;
using ColorCloud = pcl::PointCloud<ColorPoint>;

struct PoseRecord
{
  std::size_t index{0};
  double stamp{0.0};
  std::filesystem::path pcd_path;
  Eigen::Vector3d translation{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond rotation{Eigen::Quaterniond::Identity()};
};

struct VoxelKey
{
  int x{0};
  int y{0};
  int z{0};

  bool operator==(const VoxelKey & other) const
  {
    return x == other.x && y == other.y && z == other.z;
  }
};

struct VoxelKeyHash
{
  std::size_t operator()(const VoxelKey & key) const noexcept
  {
    const auto mix = [](std::uint64_t v) {
      v ^= v >> 33;
      v *= 0xff51afd7ed558ccdULL;
      v ^= v >> 33;
      v *= 0xc4ceb9fe1a85ec53ULL;
      v ^= v >> 33;
      return v;
    };
    std::uint64_t h = mix(static_cast<std::uint32_t>(key.x));
    h ^= mix(static_cast<std::uint32_t>(key.y)) + 0x9e3779b97f4a7c15ULL + (h << 6) + (h >> 2);
    h ^= mix(static_cast<std::uint32_t>(key.z)) + 0x9e3779b97f4a7c15ULL + (h << 6) + (h >> 2);
    return static_cast<std::size_t>(h);
  }
};

struct VoxelStats
{
  std::size_t point_count{0};
  int first_frame{std::numeric_limits<int>::max()};
  int last_frame{-1};
  int last_seen_frame{-1};
  int hit_frame_count{0};
  int current_consecutive_hits{0};
  int max_consecutive_hits{0};
  std::vector<int> hit_frames;
  double sum_x{0.0};
  double sum_y{0.0};
  double sum_z{0.0};
  double sum_height{0.0};
  float min_height{std::numeric_limits<float>::infinity()};
  float max_height{-std::numeric_limits<float>::infinity()};

  int free_observation_count{0};
  int occluded_observation_count{0};
  int last_free_seen_frame{-1};

  int range_image_observed_count{0};
  int range_image_free_count{0};
  int range_image_occluded_count{0};
  int range_image_unknown_count{0};

  int pairwise_observed_count{0};
  int pairwise_free_count{0};
  int pairwise_occluded_count{0};
  int pairwise_unknown_count{0};

  int later_free_count{0};
  int later_ray_free_count{0};
  int later_range_image_free_count{0};
  int later_observed_count{0};
  int later_occluded_count{0};
  int later_unknown_count{0};
  int first_later_free_frame{std::numeric_limits<int>::max()};
  int last_later_free_frame{-1};
  int last_later_free_seen_frame{-1};
};

enum class VoxelClass
{
  Static,
  Uncertain,
  Dynamic,
};

struct ClassifiedVoxel
{
  VoxelClass klass{VoxelClass::Static};
  int dynamic_score{0};
  int static_score{0};
  std::string reason{"default_static"};
  std::string temporal_state{"unknown"};
};

struct VoxelProbability
{
  int observed_count{0};
  double occupancy_probability{0.5};
  double stability_score{0.0};
};

struct GroundMap
{
  double resolution{0.25};
  std::unordered_map<long long, float> cells;
};

struct GroundPlane
{
  bool valid{false};
  Eigen::Vector3d normal{Eigen::Vector3d::Zero()};
  double d{0.0};
  float representative_up{0.0F};
  std::size_t inliers{0};
  double inlier_ratio{0.0};
  double mean_abs_residual{0.0};
  std::string source{"quantile_fallback"};
};

struct CleanerStats
{
  std::size_t input_points{0};
  std::size_t finite_removed{0};
  std::size_t local_range_removed{0};
  std::size_t world_bounds_removed{0};
  std::size_t floor_samples{0};
  std::size_t floor_ransac_inliers{0};
  std::size_t ground_seed_points{0};
  std::size_t object_points{0};
  std::size_t static_points{0};
  std::size_t dynamic_points{0};
  std::size_t preserved_component_voxels{0};
  std::size_t range_image_valid_bins{0};
  std::size_t range_image_observed_votes{0};
  std::size_t range_image_free_votes{0};
  std::size_t range_image_occluded_votes{0};
  std::size_t range_image_unknown_votes{0};
  std::size_t range_image_projection_tests{0};
  std::size_t pairwise_observed_votes{0};
  std::size_t pairwise_free_votes{0};
  std::size_t pairwise_occluded_votes{0};
  std::size_t pairwise_unknown_votes{0};
  std::size_t temporal_later_free_votes{0};
  std::size_t temporal_later_observed_votes{0};
  std::size_t temporal_later_occluded_votes{0};
  std::size_t temporal_later_unknown_votes{0};
};

struct RangeImage
{
  int azimuth_bins{720};
  int elevation_bins{128};
  double azimuth_min_rad{-M_PI};
  double azimuth_max_rad{M_PI};
  double elevation_min_rad{-M_PI / 2.0};
  double elevation_max_rad{M_PI / 2.0};
  double min_range_m{0.5};
  double max_range_m{60.0};
  std::vector<float> ranges;
  std::size_t valid_bins{0};
};

enum class RangeVisibility
{
  Observed,
  Free,
  Occluded,
  Unknown,
};

enum class TemporalObstacleState
{
  TempObstacle,
  StaticCandidate,
  StaticObstacle,
};

std::filesystem::path resolve_path(
  const std::filesystem::path & base_dir, const std::filesystem::path & raw_path)
{
  if (raw_path.is_absolute()) {
    return raw_path;
  }
  return base_dir / raw_path;
}

std::filesystem::path resolve_poses_path(
  const std::filesystem::path & session_dir, const std::string & poses_file)
{
  return resolve_path(session_dir, poses_file);
}

std::filesystem::path resolve_output_path(
  const std::filesystem::path & poses_path, const std::string & output_path)
{
  return resolve_path(poses_path.parent_path(), output_path);
}

void ensure_parent_dir(const std::filesystem::path & path)
{
  const auto parent = path.parent_path();
  if (!parent.empty()) {
    std::filesystem::create_directories(parent);
  }
}

void write_empty_point_pcd(const std::filesystem::path & path)
{
  ensure_parent_dir(path);
  std::ofstream out(path);
  if (!out) {
    throw std::runtime_error("failed to open empty PCD: " + path.string());
  }
  out << "# .PCD v0.7 - Point Cloud Data file format\n";
  out << "VERSION 0.7\n";
  out << "FIELDS x y z intensity normal_x normal_y normal_z curvature\n";
  out << "SIZE 4 4 4 4 4 4 4 4\n";
  out << "TYPE F F F F F F F F\n";
  out << "COUNT 1 1 1 1 1 1 1 1\n";
  out << "WIDTH 0\n";
  out << "HEIGHT 1\n";
  out << "VIEWPOINT 0 0 0 1 0 0 0\n";
  out << "POINTS 0\n";
  out << "DATA ascii\n";
}

void write_empty_rgb_pcd(const std::filesystem::path & path)
{
  ensure_parent_dir(path);
  std::ofstream out(path);
  if (!out) {
    throw std::runtime_error("failed to open empty RGB PCD: " + path.string());
  }
  out << "# .PCD v0.7 - Point Cloud Data file format\n";
  out << "VERSION 0.7\n";
  out << "FIELDS x y z rgb\n";
  out << "SIZE 4 4 4 4\n";
  out << "TYPE F F F F\n";
  out << "COUNT 1 1 1 1\n";
  out << "WIDTH 0\n";
  out << "HEIGHT 1\n";
  out << "VIEWPOINT 0 0 0 1 0 0 0\n";
  out << "POINTS 0\n";
  out << "DATA ascii\n";
}

Eigen::Affine3f pose_to_affine(const PoseRecord & pose)
{
  Eigen::Affine3f transform = Eigen::Affine3f::Identity();
  transform.linear() = pose.rotation.cast<float>().toRotationMatrix();
  transform.translation() = pose.translation.cast<float>();
  return transform;
}

std::vector<PoseRecord> load_poses(const std::filesystem::path & poses_path)
{
  std::ifstream in(poses_path);
  if (!in) {
    throw std::runtime_error("failed to open poses file: " + poses_path.string());
  }

  const auto data_dir = poses_path.parent_path();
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
    if (!(ss >> pose.index >> pose.stamp >> pcd_path >> pose.translation.x() >> pose.translation.y() >>
      pose.translation.z() >> qx >> qy >> qz >> qw))
    {
      throw std::runtime_error(
        "invalid poses line " + std::to_string(line_number) + " in " + poses_path.string());
    }

    pose.pcd_path = resolve_path(data_dir, pcd_path);
    pose.rotation = Eigen::Quaterniond{qw, qx, qy, qz};
    if (pose.rotation.norm() < std::numeric_limits<double>::epsilon()) {
      pose.rotation = Eigen::Quaterniond::Identity();
    } else {
      pose.rotation.normalize();
    }
    poses.push_back(std::move(pose));
  }
  return poses;
}

float quantile(std::vector<float> values, const double q)
{
  if (values.empty()) {
    return 0.0F;
  }
  const double bounded_q = std::clamp(q, 0.0, 1.0);
  const auto nth = static_cast<std::size_t>(
    std::round(bounded_q * static_cast<double>(values.size() - 1)));
  std::nth_element(values.begin(), values.begin() + nth, values.end());
  return values[nth];
}

int axis_index(const std::string & axis)
{
  if (axis == "x" || axis == "X") {
    return 0;
  }
  if (axis == "y" || axis == "Y") {
    return 1;
  }
  if (axis == "z" || axis == "Z") {
    return 2;
  }
  throw std::runtime_error("axis must be one of x/y/z, got: " + axis);
}

float coordinate(const Point & point, const int axis)
{
  if (axis == 0) {
    return point.x;
  }
  if (axis == 1) {
    return point.y;
  }
  return point.z;
}

std::array<int, 2> horizontal_axes(const int up_axis)
{
  if (up_axis == 0) {
    return {1, 2};
  }
  if (up_axis == 1) {
    return {0, 2};
  }
  return {0, 1};
}

long long pack_cell(const int a, const int b)
{
  return (static_cast<long long>(a) << 32) ^ static_cast<unsigned int>(b);
}

std::string class_to_string(const VoxelClass klass)
{
  if (klass == VoxelClass::Dynamic) {
    return "dynamic";
  }
  if (klass == VoxelClass::Uncertain) {
    return "uncertain";
  }
  return "static";
}

std::string temporal_state_to_string(const TemporalObstacleState state)
{
  if (state == TemporalObstacleState::TempObstacle) {
    return "temp_obstacle";
  }
  if (state == TemporalObstacleState::StaticCandidate) {
    return "static_candidate";
  }
  return "static_obstacle";
}

double clamp01(const double value)
{
  return std::clamp(value, 0.0, 1.0);
}

Eigen::Vector3d point_to_vector(const Point & point)
{
  return Eigen::Vector3d{point.x, point.y, point.z};
}

}  // namespace

class DynamicMapCleanerNode final : public rclcpp::Node
{
public:
  DynamicMapCleanerNode()
  : Node("dynamic_map_cleaner_node")
  {
    session_dir_ = declare_parameter<std::string>("session_dir", "mapping_session");
    poses_file_ = declare_parameter<std::string>("poses_file", "poses_optimized.txt");
    output_static_pcd_ = declare_parameter<std::string>("output_static_pcd", "cleaned_corrected_map.pcd");
    output_dynamic_pcd_ = declare_parameter<std::string>("output_dynamic_pcd", "removed_dynamic.pcd");
    output_colored_debug_pcd_ =
      declare_parameter<std::string>("output_colored_debug_pcd", "colored_dynamic_debug.pcd");
    output_red_yellow_removed_pcd_ =
      declare_parameter<std::string>("output_red_yellow_removed_pcd", "red_yellow_removed_map.pcd");
    output_debug_csv_ = declare_parameter<std::string>("output_debug_csv", "dynamic_voxels.csv");
    output_probability_pcd_ =
      declare_parameter<std::string>("output_probability_pcd", "voxel_probability_map.pcd");
    output_probability_csv_ =
      declare_parameter<std::string>("output_probability_csv", "voxel_probability_map.csv");
    binary_output_ = declare_parameter<bool>("binary_output", true);
    clean_on_start_ = declare_parameter<bool>("clean_on_start", true);

    enable_local_range_filter_ = declare_parameter<bool>("enable_local_range_filter", true);
    min_point_range_m_ = declare_parameter<double>("min_point_range_m", 0.5);
    max_point_range_m_ = declare_parameter<double>("max_point_range_m", 80.0);
    enable_world_bounds_filter_ = declare_parameter<bool>("enable_world_bounds_filter", false);
    world_min_x_m_ = declare_parameter<double>("world_min_x_m", -1000.0);
    world_max_x_m_ = declare_parameter<double>("world_max_x_m", 1000.0);
    world_min_y_m_ = declare_parameter<double>("world_min_y_m", -1000.0);
    world_max_y_m_ = declare_parameter<double>("world_max_y_m", 1000.0);
    world_min_z_m_ = declare_parameter<double>("world_min_z_m", -1000.0);
    world_max_z_m_ = declare_parameter<double>("world_max_z_m", 1000.0);

    up_axis_name_ = declare_parameter<std::string>("source_up_axis", "y");
    up_sign_ = declare_parameter<double>("up_sign", 1.0);
    floor_is_low_ = declare_parameter<bool>("floor_is_low", true);
    floor_global_quantile_ = declare_parameter<double>("floor_global_quantile", 0.03);
    floor_sample_stride_ = declare_parameter<int>("floor_sample_stride", 5);
    enable_ransac_floor_plane_ = declare_parameter<bool>("enable_ransac_floor_plane", true);
    floor_ransac_iterations_ = declare_parameter<int>("floor_ransac_iterations", 300);
    floor_ransac_distance_m_ = declare_parameter<double>("floor_ransac_distance_m", 0.06);
    floor_ransac_max_tilt_deg_ = declare_parameter<double>("floor_ransac_max_tilt_deg", 8.0);
    floor_ransac_min_inliers_ = declare_parameter<int>("floor_ransac_min_inliers", 1000);
    floor_ransac_min_inlier_ratio_ = declare_parameter<double>("floor_ransac_min_inlier_ratio", 0.02);
    floor_ransac_height_gate_m_ = declare_parameter<double>("floor_ransac_height_gate_m", 0.50);
    local_ground_resolution_ = declare_parameter<double>("local_ground_resolution", 0.25);
    local_ground_quantile_ = declare_parameter<double>("local_ground_quantile", 0.15);
    local_ground_min_points_ = declare_parameter<int>("local_ground_min_points", 4);
    local_ground_search_radius_ = declare_parameter<int>("local_ground_search_radius", 2);
    ground_seed_min_height_ = declare_parameter<double>("ground_seed_min_height", -0.30);
    ground_seed_max_height_ = declare_parameter<double>("ground_seed_max_height", 0.35);

    voxel_size_xy_ = declare_parameter<double>("voxel_size_xy", 0.10);
    voxel_size_z_ = declare_parameter<double>("voxel_size_z", 0.10);
    output_dedup_leaf_size_ = declare_parameter<double>("output_dedup_leaf_size", 0.05);
    object_min_height_ = declare_parameter<double>("object_min_height", 0.05);
    object_max_height_ = declare_parameter<double>("object_max_height", 2.50);
    min_points_per_voxel_ = declare_parameter<int>("min_points_per_voxel", 3);

    min_dynamic_score_ = declare_parameter<int>("min_dynamic_score", 2);
    max_dynamic_hit_frames_ = declare_parameter<int>("max_dynamic_hit_frames", 4);
    max_dynamic_observation_span_ = declare_parameter<int>("max_dynamic_observation_span", 12);
    max_dynamic_consecutive_hits_ = declare_parameter<int>("max_dynamic_consecutive_hits", 5);
    enable_dynamic_point_removal_ = declare_parameter<bool>("enable_dynamic_point_removal", false);
    require_visibility_evidence_for_removal_ =
      declare_parameter<bool>("require_visibility_evidence_for_removal", true);
    min_free_observations_for_removal_ = declare_parameter<int>("min_free_observations_for_removal", 5);
    min_static_score_to_keep_ = declare_parameter<int>("min_static_score_to_keep", 4);
    min_static_hit_frames_ = declare_parameter<int>("min_static_hit_frames", 5);
    min_static_observation_span_ = declare_parameter<int>("min_static_observation_span", 14);
    min_static_points_per_voxel_ = declare_parameter<int>("min_static_points_per_voxel", 16);
    occupancy_prior_hits_ = declare_parameter<double>("occupancy_prior_hits", 1.0);
    occupancy_prior_free_ = declare_parameter<double>("occupancy_prior_free", 1.0);
    probability_stability_reference_frames_ =
      declare_parameter<int>("probability_stability_reference_frames", 8);
    probability_map_min_observations_ = declare_parameter<int>("probability_map_min_observations", 1);

    enable_range_image_visibility_ = declare_parameter<bool>("enable_range_image_visibility", true);
    use_range_image_for_classification_ =
      declare_parameter<bool>("use_range_image_for_classification", true);
    range_image_azimuth_bins_ = declare_parameter<int>("range_image_azimuth_bins", 720);
    range_image_elevation_bins_ = declare_parameter<int>("range_image_elevation_bins", 128);
    range_image_azimuth_min_deg_ = declare_parameter<double>("range_image_azimuth_min_deg", -180.0);
    range_image_azimuth_max_deg_ = declare_parameter<double>("range_image_azimuth_max_deg", 180.0);
    range_image_elevation_min_deg_ = declare_parameter<double>("range_image_elevation_min_deg", -90.0);
    range_image_elevation_max_deg_ = declare_parameter<double>("range_image_elevation_max_deg", 90.0);
    range_image_min_range_m_ = declare_parameter<double>("range_image_min_range_m", 0.5);
    range_image_max_range_m_ = declare_parameter<double>("range_image_max_range_m", 60.0);
    range_image_free_margin_m_ = declare_parameter<double>("range_image_free_margin_m", 0.25);
    range_image_surface_thickness_m_ = declare_parameter<double>("range_image_surface_thickness_m", 0.20);
    range_image_occluded_margin_m_ = declare_parameter<double>("range_image_occluded_margin_m", 0.25);
    range_image_neighbor_radius_ = declare_parameter<int>("range_image_neighbor_radius", 1);
    range_image_min_valid_neighbors_ = declare_parameter<int>("range_image_min_valid_neighbors", 1);
    range_image_visibility_min_distance_m_ =
      declare_parameter<double>("range_image_visibility_min_distance_m", 0.5);
    range_image_visibility_max_distance_m_ =
      declare_parameter<double>("range_image_visibility_max_distance_m", 15.0);
    range_image_min_visible_observations_for_removal_ =
      declare_parameter<int>("range_image_min_visible_observations_for_removal", 2);
    range_image_dynamic_free_ratio_ = declare_parameter<double>("range_image_dynamic_free_ratio", 0.45);
    range_image_dynamic_max_observed_ratio_ =
      declare_parameter<double>("range_image_dynamic_max_observed_ratio", 0.40);
    range_image_static_observed_ratio_ = declare_parameter<double>("range_image_static_observed_ratio", 0.70);
    range_image_occlusion_keep_ratio_ = declare_parameter<double>("range_image_occlusion_keep_ratio", 0.70);

    enable_pairwise_visibility_ = declare_parameter<bool>("enable_pairwise_visibility", true);
    use_pairwise_for_classification_ = declare_parameter<bool>("use_pairwise_for_classification", true);
    pairwise_min_visible_observations_for_removal_ =
      declare_parameter<int>("pairwise_min_visible_observations_for_removal", 2);
    pairwise_dynamic_free_ratio_ = declare_parameter<double>("pairwise_dynamic_free_ratio", 0.45);
    pairwise_dynamic_max_observed_ratio_ =
      declare_parameter<double>("pairwise_dynamic_max_observed_ratio", 0.40);
    pairwise_static_observed_ratio_ = declare_parameter<double>("pairwise_static_observed_ratio", 0.70);
    pairwise_occlusion_keep_ratio_ = declare_parameter<double>("pairwise_occlusion_keep_ratio", 0.70);

    enable_temporal_obstacle_recheck_ =
      declare_parameter<bool>("enable_temporal_obstacle_recheck", true);
    use_temporal_recheck_for_classification_ =
      declare_parameter<bool>("use_temporal_recheck_for_classification", true);
    temporal_temp_max_hit_frames_ = declare_parameter<int>("temporal_temp_max_hit_frames", 4);
    temporal_temp_max_observation_span_ =
      declare_parameter<int>("temporal_temp_max_observation_span", 12);
    temporal_static_confirm_hit_frames_ =
      declare_parameter<int>("temporal_static_confirm_hit_frames", 8);
    temporal_static_confirm_observation_span_ =
      declare_parameter<int>("temporal_static_confirm_observation_span", 20);
    temporal_temp_delete_min_later_free_ =
      declare_parameter<int>("temporal_temp_delete_min_later_free", 1);
    temporal_static_candidate_delete_min_later_free_ =
      declare_parameter<int>("temporal_static_candidate_delete_min_later_free", 2);
    temporal_static_delete_min_later_free_ =
      declare_parameter<int>("temporal_static_delete_min_later_free", 5);
    temporal_delete_min_later_free_ratio_ =
      declare_parameter<double>("temporal_delete_min_later_free_ratio", 0.55);

    preserve_thin_static_ = declare_parameter<bool>("preserve_thin_static", true);
    preserve_long_component_length_ = declare_parameter<double>("preserve_long_component_length", 0.30);
    preserve_thin_max_vertical_extent_ = declare_parameter<double>("preserve_thin_max_vertical_extent", 0.30);

    enable_ray_tracing_visibility_ = declare_parameter<bool>("enable_ray_tracing_visibility", true);
    ray_tracing_max_range_m_ = declare_parameter<double>("ray_tracing_max_range_m", 80.0);
    ray_tracing_free_vote_margin_m_ = declare_parameter<double>("ray_tracing_free_vote_margin_m", 1.0);
    ray_tracing_point_stride_ = declare_parameter<int>("ray_tracing_point_stride", 10);
    ray_tracing_max_steps_per_ray_ = declare_parameter<int>("ray_tracing_max_steps_per_ray", 2000);

    up_axis_ = axis_index(up_axis_name_);
    horizontal_axes_ = horizontal_axes(up_axis_);
    validate_parameters();

    if (clean_on_start_) {
      clean();
    }
  }

private:
  void validate_parameters() const
  {
    if (enable_local_range_filter_ && (min_point_range_m_ < 0.0 || max_point_range_m_ <= min_point_range_m_)) {
      throw std::runtime_error("local range filter requires 0 <= min_point_range_m < max_point_range_m");
    }
    if (world_min_x_m_ >= world_max_x_m_ || world_min_y_m_ >= world_max_y_m_ ||
      world_min_z_m_ >= world_max_z_m_)
    {
      throw std::runtime_error("world bounds require min < max for x/y/z");
    }
    if (std::abs(up_sign_) < 1e-6) {
      throw std::runtime_error("up_sign must be non-zero");
    }
    if (floor_sample_stride_ <= 0) {
      throw std::runtime_error("floor_sample_stride must be > 0");
    }
    if (floor_ransac_iterations_ <= 0) {
      throw std::runtime_error("floor_ransac_iterations must be > 0");
    }
    if (floor_ransac_distance_m_ <= 0.0) {
      throw std::runtime_error("floor_ransac_distance_m must be > 0");
    }
    if (floor_ransac_max_tilt_deg_ < 0.0 || floor_ransac_max_tilt_deg_ >= 90.0) {
      throw std::runtime_error("floor_ransac_max_tilt_deg must be in [0, 90)");
    }
    if (floor_ransac_min_inliers_ <= 0 || floor_ransac_min_inlier_ratio_ < 0.0 ||
      floor_ransac_min_inlier_ratio_ > 1.0)
    {
      throw std::runtime_error("floor RANSAC inlier thresholds are invalid");
    }
    if (floor_ransac_height_gate_m_ <= 0.0) {
      throw std::runtime_error("floor_ransac_height_gate_m must be > 0");
    }
    if (local_ground_resolution_ <= 0.0 || local_ground_min_points_ <= 0) {
      throw std::runtime_error("local ground parameters must be positive");
    }
    if (local_ground_search_radius_ < 0) {
      throw std::runtime_error("local_ground_search_radius must be >= 0");
    }
    if (ground_seed_max_height_ <= ground_seed_min_height_) {
      throw std::runtime_error("ground_seed_max_height must be greater than ground_seed_min_height");
    }
    if (voxel_size_xy_ <= 0.0 || voxel_size_z_ <= 0.0) {
      throw std::runtime_error("voxel sizes must be positive");
    }
    if (output_dedup_leaf_size_ <= 0.0) {
      throw std::runtime_error("output_dedup_leaf_size must be positive");
    }
    if (object_max_height_ <= object_min_height_) {
      throw std::runtime_error("object_max_height must be greater than object_min_height");
    }
    if (min_points_per_voxel_ <= 0 || min_static_points_per_voxel_ <= 0) {
      throw std::runtime_error("voxel point thresholds must be positive");
    }
    if (min_dynamic_score_ <= 0 || min_static_score_to_keep_ <= 0) {
      throw std::runtime_error("classification score thresholds must be positive");
    }
    if (min_free_observations_for_removal_ < 0) {
      throw std::runtime_error("min_free_observations_for_removal must be >= 0");
    }
    if (occupancy_prior_hits_ < 0.0 || occupancy_prior_free_ < 0.0 ||
      occupancy_prior_hits_ + occupancy_prior_free_ <= 0.0)
    {
      throw std::runtime_error("occupancy priors must be >= 0 and cannot both be zero");
    }
    if (probability_stability_reference_frames_ <= 0 || probability_map_min_observations_ < 0) {
      throw std::runtime_error(
        "probability_stability_reference_frames must be > 0 and probability_map_min_observations >= 0");
    }
    if (range_image_azimuth_bins_ <= 0 || range_image_elevation_bins_ <= 0) {
      throw std::runtime_error("range image bin counts must be positive");
    }
    if (range_image_azimuth_max_deg_ <= range_image_azimuth_min_deg_ ||
      range_image_elevation_max_deg_ <= range_image_elevation_min_deg_)
    {
      throw std::runtime_error("range image angle limits require min < max");
    }
    if (range_image_min_range_m_ < 0.0 || range_image_max_range_m_ <= range_image_min_range_m_) {
      throw std::runtime_error("range image requires 0 <= min_range < max_range");
    }
    if (range_image_visibility_min_distance_m_ < 0.0 ||
      range_image_visibility_max_distance_m_ <= range_image_visibility_min_distance_m_)
    {
      throw std::runtime_error("range image visibility distance limits require 0 <= min < max");
    }
    if (range_image_free_margin_m_ < 0.0 || range_image_surface_thickness_m_ < 0.0 ||
      range_image_occluded_margin_m_ < 0.0)
    {
      throw std::runtime_error("range image visibility margins must be >= 0");
    }
    if (range_image_neighbor_radius_ < 0 || range_image_min_valid_neighbors_ <= 0) {
      throw std::runtime_error("range image neighbor radius must be >= 0 and min neighbors > 0");
    }
    const int range_image_neighbor_window =
      (2 * range_image_neighbor_radius_ + 1) * (2 * range_image_neighbor_radius_ + 1);
    if (range_image_min_valid_neighbors_ > range_image_neighbor_window) {
      throw std::runtime_error("range_image_min_valid_neighbors is larger than the neighbor window");
    }
    if (range_image_min_visible_observations_for_removal_ <= 0) {
      throw std::runtime_error("range_image_min_visible_observations_for_removal must be > 0");
    }
    if (range_image_dynamic_free_ratio_ < 0.0 || range_image_dynamic_free_ratio_ > 1.0 ||
      range_image_dynamic_max_observed_ratio_ < 0.0 || range_image_dynamic_max_observed_ratio_ > 1.0 ||
      range_image_static_observed_ratio_ < 0.0 || range_image_static_observed_ratio_ > 1.0 ||
      range_image_occlusion_keep_ratio_ < 0.0 || range_image_occlusion_keep_ratio_ > 1.0)
    {
      throw std::runtime_error("range image visibility ratios must be in [0, 1]");
    }
    if (pairwise_min_visible_observations_for_removal_ <= 0) {
      throw std::runtime_error("pairwise_min_visible_observations_for_removal must be > 0");
    }
    if (pairwise_dynamic_free_ratio_ < 0.0 || pairwise_dynamic_free_ratio_ > 1.0 ||
      pairwise_dynamic_max_observed_ratio_ < 0.0 || pairwise_dynamic_max_observed_ratio_ > 1.0 ||
      pairwise_static_observed_ratio_ < 0.0 || pairwise_static_observed_ratio_ > 1.0 ||
      pairwise_occlusion_keep_ratio_ < 0.0 || pairwise_occlusion_keep_ratio_ > 1.0)
    {
      throw std::runtime_error("pairwise visibility ratios must be in [0, 1]");
    }
    if (temporal_temp_max_hit_frames_ <= 0 || temporal_temp_max_observation_span_ <= 0 ||
      temporal_static_confirm_hit_frames_ <= 0 || temporal_static_confirm_observation_span_ <= 0)
    {
      throw std::runtime_error("temporal obstacle frame/span thresholds must be positive");
    }
    if (temporal_temp_delete_min_later_free_ <= 0 ||
      temporal_static_candidate_delete_min_later_free_ <= 0 ||
      temporal_static_delete_min_later_free_ <= 0)
    {
      throw std::runtime_error("temporal later-free delete thresholds must be positive");
    }
    if (temporal_delete_min_later_free_ratio_ < 0.0 || temporal_delete_min_later_free_ratio_ > 1.0) {
      throw std::runtime_error("temporal_delete_min_later_free_ratio must be in [0, 1]");
    }
    if (preserve_long_component_length_ < 0.0 || preserve_thin_max_vertical_extent_ < 0.0) {
      throw std::runtime_error("component preservation thresholds must be >= 0");
    }
    if (ray_tracing_max_range_m_ <= 0.0 || ray_tracing_free_vote_margin_m_ < 0.0) {
      throw std::runtime_error("ray tracing reserved parameters are invalid");
    }
    if (ray_tracing_point_stride_ <= 0 || ray_tracing_max_steps_per_ray_ <= 0) {
      throw std::runtime_error("ray tracing stride and max steps must be positive");
    }
  }

  bool has_finite_xyz(const Point & point) const
  {
    return std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z);
  }

  bool pass_local_range_filter(const Point & point) const
  {
    if (!has_finite_xyz(point)) {
      return false;
    }
    if (!enable_local_range_filter_) {
      return true;
    }
    const double range_sq =
      static_cast<double>(point.x) * point.x +
      static_cast<double>(point.y) * point.y +
      static_cast<double>(point.z) * point.z;
    return range_sq >= min_point_range_m_ * min_point_range_m_ &&
           range_sq <= max_point_range_m_ * max_point_range_m_;
  }

  bool pass_world_bounds_filter(const Point & point) const
  {
    if (!has_finite_xyz(point)) {
      return false;
    }
    if (!enable_world_bounds_filter_) {
      return true;
    }
    return point.x >= world_min_x_m_ && point.x <= world_max_x_m_ &&
           point.y >= world_min_y_m_ && point.y <= world_max_y_m_ &&
           point.z >= world_min_z_m_ && point.z <= world_max_z_m_;
  }

  Cloud load_local_filtered_keyframe(const PoseRecord & pose, CleanerStats * stats) const
  {
    Cloud keyframe;
    if (pcl::io::loadPCDFile<Point>(pose.pcd_path.string(), keyframe) != 0) {
      throw std::runtime_error("failed to load valid keyframe PCD: " + pose.pcd_path.string());
    }

    Cloud range_filtered;
    range_filtered.reserve(keyframe.size());
    for (const auto & point : keyframe.points) {
      if (!has_finite_xyz(point)) {
        if (stats) {
          ++stats->finite_removed;
        }
        continue;
      }
      if (!pass_local_range_filter(point)) {
        if (stats) {
          ++stats->local_range_removed;
        }
        continue;
      }
      range_filtered.push_back(point);
    }
    range_filtered.width = static_cast<std::uint32_t>(range_filtered.size());
    range_filtered.height = 1;
    range_filtered.is_dense = false;

    if (stats) {
      stats->input_points += keyframe.size();
    }
    return range_filtered;
  }

  Cloud load_filtered_keyframe(const PoseRecord & pose, CleanerStats * stats) const
  {
    const Cloud range_filtered = load_local_filtered_keyframe(pose, stats);

    Cloud transformed;
    pcl::transformPointCloudWithNormals(range_filtered, transformed, pose_to_affine(pose));

    Cloud world_filtered;
    world_filtered.reserve(transformed.size());
    for (const auto & point : transformed.points) {
      if (!pass_world_bounds_filter(point)) {
        if (stats) {
          ++stats->world_bounds_removed;
        }
        continue;
      }
      world_filtered.push_back(point);
    }
    world_filtered.width = static_cast<std::uint32_t>(world_filtered.size());
    world_filtered.height = 1;
    world_filtered.is_dense = false;

    return world_filtered;
  }

  double signed_up_value(const Point & point) const
  {
    return up_sign_ * static_cast<double>(coordinate(point, up_axis_));
  }

  double height_above_ground(const Point & point, const double ground) const
  {
    const double up = signed_up_value(point);
    return floor_is_low_ ? (up - ground) : (ground - up);
  }

  Eigen::Vector3d up_unit_vector() const
  {
    Eigen::Vector3d unit = Eigen::Vector3d::Zero();
    unit[up_axis_] = up_sign_ >= 0.0 ? 1.0 : -1.0;
    return unit;
  }

  double global_ground_value(const Point & point, const GroundPlane & plane) const
  {
    if (!plane.valid || std::abs(plane.normal[up_axis_]) < 1e-6) {
      return plane.representative_up;
    }

    Eigen::Vector3d on_plane = point_to_vector(point);
    double rest = plane.d;
    for (int axis = 0; axis < 3; ++axis) {
      if (axis == up_axis_) {
        continue;
      }
      rest += plane.normal[axis] * on_plane[axis];
    }
    on_plane[up_axis_] = -rest / plane.normal[up_axis_];
    return up_sign_ * on_plane[up_axis_];
  }

  long long ground_cell_key(const Point & point) const
  {
    const int a = static_cast<int>(
      std::floor(static_cast<double>(coordinate(point, horizontal_axes_[0])) / local_ground_resolution_));
    const int b = static_cast<int>(
      std::floor(static_cast<double>(coordinate(point, horizontal_axes_[1])) / local_ground_resolution_));
    return pack_cell(a, b);
  }

  long long ground_cell_key_from_indices(const int a, const int b) const
  {
    return pack_cell(a, b);
  }

  std::pair<int, int> ground_cell_indices(const Point & point) const
  {
    return {
      static_cast<int>(
        std::floor(static_cast<double>(coordinate(point, horizontal_axes_[0])) / local_ground_resolution_)),
      static_cast<int>(
        std::floor(static_cast<double>(coordinate(point, horizontal_axes_[1])) / local_ground_resolution_))};
  }

  float local_ground_value(const Point & point, const GroundMap & ground_map, const GroundPlane & global_ground)
    const
  {
    const auto [base_a, base_b] = ground_cell_indices(point);
    for (int radius = 0; radius <= local_ground_search_radius_; ++radius) {
      float sum = 0.0F;
      int count = 0;
      for (int da = -radius; da <= radius; ++da) {
        for (int db = -radius; db <= radius; ++db) {
          const auto it = ground_map.cells.find(ground_cell_key_from_indices(base_a + da, base_b + db));
          if (it != ground_map.cells.end()) {
            sum += it->second;
            ++count;
          }
        }
      }
      if (count > 0) {
        return sum / static_cast<float>(count);
      }
    }
    return static_cast<float>(global_ground_value(point, global_ground));
  }

  double leaf_for_axis(const int axis) const
  {
    return axis == up_axis_ ? voxel_size_z_ : voxel_size_xy_;
  }

  VoxelKey voxel_key(const Point & point) const
  {
    return {
      static_cast<int>(std::floor(static_cast<double>(point.x) / leaf_for_axis(0))),
      static_cast<int>(std::floor(static_cast<double>(point.y) / leaf_for_axis(1))),
      static_cast<int>(std::floor(static_cast<double>(point.z) / leaf_for_axis(2)))};
  }

  VoxelKey voxel_key(const Eigen::Vector3d & point) const
  {
    return {
      static_cast<int>(std::floor(point.x() / leaf_for_axis(0))),
      static_cast<int>(std::floor(point.y() / leaf_for_axis(1))),
      static_cast<int>(std::floor(point.z() / leaf_for_axis(2)))};
  }

  // 输出体素去重：每 output_dedup_leaf_size 只保留一个点，把输出点云大小封住。
  // 下游 BEVPlace 会把全局图抽稀到 0.3m，这里 0.05m 已远超所需，去重不损失可用信息。
  // 输出点已在世界/地图坐标，三轴统一用同一尺寸即可。
  VoxelKey output_voxel_key(const Point & point) const
  {
    return {
      static_cast<int>(std::floor(static_cast<double>(point.x) / output_dedup_leaf_size_)),
      static_cast<int>(std::floor(static_cast<double>(point.y) / output_dedup_leaf_size_)),
      static_cast<int>(std::floor(static_cast<double>(point.z) / output_dedup_leaf_size_))};
  }

  bool dedup_emit(const Point & point, std::unordered_set<VoxelKey, VoxelKeyHash> * seen) const
  {
    return seen->emplace(output_voxel_key(point)).second;
  }

  Point voxel_center(const VoxelKey & key) const
  {
    Point point;
    point.x = static_cast<float>((static_cast<double>(key.x) + 0.5) * leaf_for_axis(0));
    point.y = static_cast<float>((static_cast<double>(key.y) + 0.5) * leaf_for_axis(1));
    point.z = static_cast<float>((static_cast<double>(key.z) + 0.5) * leaf_for_axis(2));
    return point;
  }

  int key_axis_value(const VoxelKey & key, const int axis) const
  {
    if (axis == 0) {
      return key.x;
    }
    if (axis == 1) {
      return key.y;
    }
    return key.z;
  }

  void set_key_axis_value(VoxelKey * key, const int axis, const int value) const
  {
    if (axis == 0) {
      key->x = value;
    } else if (axis == 1) {
      key->y = value;
    } else {
      key->z = value;
    }
  }

  void update_voxel_stats(
    VoxelStats & stats, const Point & point, const double height, const int frame_order) const
  {
    ++stats.point_count;
    stats.sum_x += point.x;
    stats.sum_y += point.y;
    stats.sum_z += point.z;
    stats.sum_height += height;
    stats.min_height = std::min(stats.min_height, static_cast<float>(height));
    stats.max_height = std::max(stats.max_height, static_cast<float>(height));

    if (stats.last_seen_frame != frame_order) {
      ++stats.hit_frame_count;
      if (stats.last_seen_frame == frame_order - 1) {
        ++stats.current_consecutive_hits;
      } else {
        stats.current_consecutive_hits = 1;
      }
      stats.max_consecutive_hits = std::max(stats.max_consecutive_hits, stats.current_consecutive_hits);
      stats.first_frame = std::min(stats.first_frame, frame_order);
      stats.last_frame = std::max(stats.last_frame, frame_order);
      stats.last_seen_frame = frame_order;
      stats.hit_frames.push_back(frame_order);
    }
  }

  bool fit_plane_from_points(
    const Eigen::Vector3d & a,
    const Eigen::Vector3d & b,
    const Eigen::Vector3d & c,
    const Eigen::Vector3d & up_unit,
    Eigen::Vector3d * normal,
    double * d) const
  {
    Eigen::Vector3d n = (b - a).cross(c - a);
    const double norm = n.norm();
    if (norm < 1e-6) {
      return false;
    }
    n /= norm;
    if (n.dot(up_unit) < 0.0) {
      n = -n;
    }
    *normal = n;
    *d = -n.dot(a);
    return true;
  }

  GroundPlane make_quantile_ground_plane(const std::vector<float> & up_samples) const
  {
    GroundPlane plane;
    const double q = floor_is_low_ ? floor_global_quantile_ : (1.0 - floor_global_quantile_);
    plane.representative_up = quantile(up_samples, q);
    plane.normal = up_unit_vector();
    Eigen::Vector3d point_on_plane = Eigen::Vector3d::Zero();
    point_on_plane[up_axis_] = up_sign_ * plane.representative_up;
    plane.d = -plane.normal.dot(point_on_plane);
    plane.valid = true;
    plane.source = "quantile_fallback";
    return plane;
  }

  GroundPlane estimate_ransac_ground_plane(
    const std::vector<Eigen::Vector3d> & samples,
    const std::vector<float> & up_samples) const
  {
    GroundPlane fallback = make_quantile_ground_plane(up_samples);
    if (!enable_ransac_floor_plane_ || samples.size() < 3) {
      return fallback;
    }

    const Eigen::Vector3d up_unit = up_unit_vector();
    const double min_normal_dot = std::cos(floor_ransac_max_tilt_deg_ * M_PI / 180.0);
    const float floor_side_reference = fallback.representative_up;
    const double side_sign = floor_is_low_ ? 1.0 : -1.0;

    std::mt19937 rng(17);
    std::uniform_int_distribution<std::size_t> index_dist(0, samples.size() - 1);

    GroundPlane best;
    GroundPlane best_low_side;
    for (int iter = 0; iter < floor_ransac_iterations_; ++iter) {
      const std::size_t ia = index_dist(rng);
      std::size_t ib = index_dist(rng);
      std::size_t ic = index_dist(rng);
      if (ia == ib || ia == ic || ib == ic) {
        continue;
      }

      Eigen::Vector3d normal;
      double d = 0.0;
      if (!fit_plane_from_points(samples[ia], samples[ib], samples[ic], up_unit, &normal, &d)) {
        continue;
      }
      if (normal.dot(up_unit) < min_normal_dot) {
        continue;
      }

      std::size_t inliers = 0;
      double sum_abs_residual = 0.0;
      double sum_up = 0.0;
      for (std::size_t i = 0; i < samples.size(); ++i) {
        const double residual = std::abs(normal.dot(samples[i]) + d);
        if (residual > floor_ransac_distance_m_) {
          continue;
        }
        ++inliers;
        sum_abs_residual += residual;
        sum_up += up_samples[i];
      }
      if (inliers < static_cast<std::size_t>(floor_ransac_min_inliers_)) {
        continue;
      }
      const double ratio = static_cast<double>(inliers) / static_cast<double>(samples.size());
      if (ratio < floor_ransac_min_inlier_ratio_) {
        continue;
      }

      GroundPlane candidate;
      candidate.valid = true;
      candidate.normal = normal;
      candidate.d = d;
      candidate.inliers = inliers;
      candidate.inlier_ratio = ratio;
      candidate.mean_abs_residual = sum_abs_residual / static_cast<double>(inliers);
      candidate.representative_up = static_cast<float>(sum_up / static_cast<double>(inliers));
      candidate.source = "ransac_horizontal_plane";

      if (!best.valid || candidate.inliers > best.inliers) {
        best = candidate;
      }

      const double side_distance = side_sign * (candidate.representative_up - floor_side_reference);
      if (side_distance > floor_ransac_height_gate_m_) {
        continue;
      }
      if (!best_low_side.valid || candidate.inliers > best_low_side.inliers ||
        (candidate.inliers == best_low_side.inliers &&
        side_sign * candidate.representative_up < side_sign * best_low_side.representative_up))
      {
        best_low_side = candidate;
      }
    }

    GroundPlane selected = best_low_side.valid ? best_low_side : fallback;
    if (best.valid && !best_low_side.valid) {
      RCLCPP_WARN(
        get_logger(),
        "RANSAC found horizontal planes but none passed floor-side height gate. "
        "Using quantile fallback to avoid selecting the ceiling.");
    }
    if (!selected.valid) {
      return fallback;
    }

    std::vector<float> inlier_ups;
    std::vector<float> inlier_offsets;
    inlier_ups.reserve(selected.inliers);
    inlier_offsets.reserve(selected.inliers);
    for (std::size_t i = 0; i < samples.size(); ++i) {
      const double residual = std::abs(selected.normal.dot(samples[i]) + selected.d);
      if (residual <= floor_ransac_distance_m_) {
        inlier_ups.push_back(up_samples[i]);
        inlier_offsets.push_back(static_cast<float>(-selected.normal.dot(samples[i])));
      }
    }
    if (!inlier_ups.empty()) {
      selected.representative_up = quantile(std::move(inlier_ups), 0.5);
    }
    if (!inlier_offsets.empty()) {
      selected.d = quantile(std::move(inlier_offsets), 0.5);
    }
    return selected;
  }

  GroundPlane estimate_global_ground(const std::vector<PoseRecord> & poses, CleanerStats * stats) const
  {
    std::vector<Eigen::Vector3d> point_samples;
    std::vector<float> up_samples;
    std::size_t sample_counter = 0;
    for (const auto & pose : poses) {
      const auto cloud = load_filtered_keyframe(pose, stats);
      point_samples.reserve(
        point_samples.size() + cloud.size() / static_cast<std::size_t>(floor_sample_stride_) + 1);
      up_samples.reserve(up_samples.size() + cloud.size() / static_cast<std::size_t>(floor_sample_stride_) + 1);
      for (const auto & point : cloud.points) {
        if ((sample_counter++ % static_cast<std::size_t>(floor_sample_stride_)) == 0) {
          point_samples.push_back(point_to_vector(point));
          up_samples.push_back(static_cast<float>(signed_up_value(point)));
        }
      }
    }
    if (stats) {
      stats->floor_samples = up_samples.size();
    }
    GroundPlane ground = estimate_ransac_ground_plane(point_samples, up_samples);
    if (stats) {
      stats->floor_ransac_inliers = ground.inliers;
    }
    return ground;
  }

  GroundMap build_ground_map(
    const std::vector<PoseRecord> & poses, const GroundPlane & global_ground, CleanerStats * stats) const
  {
    std::unordered_map<long long, std::vector<float>> buckets;
    for (const auto & pose : poses) {
      const auto cloud = load_filtered_keyframe(pose, nullptr);
      for (const auto & point : cloud.points) {
        const double h = height_above_ground(point, global_ground_value(point, global_ground));
        if (h < ground_seed_min_height_ || h > ground_seed_max_height_) {
          continue;
        }
        buckets[ground_cell_key(point)].push_back(static_cast<float>(signed_up_value(point)));
        if (stats) {
          ++stats->ground_seed_points;
        }
      }
    }

    GroundMap ground;
    ground.resolution = local_ground_resolution_;
    ground.cells.reserve(buckets.size());
    const double q = floor_is_low_ ? local_ground_quantile_ : (1.0 - local_ground_quantile_);
    for (auto & [key, values] : buckets) {
      if (static_cast<int>(values.size()) < local_ground_min_points_) {
        continue;
      }
      ground.cells[key] = quantile(std::move(values), q);
    }
    return ground;
  }

  void accumulate_object_evidence(
    const std::vector<PoseRecord> & poses,
    const GroundMap & ground_map,
    const GroundPlane & global_ground,
    std::unordered_map<VoxelKey, VoxelStats, VoxelKeyHash> * voxels,
    CleanerStats * stats) const
  {
    for (std::size_t frame_order = 0; frame_order < poses.size(); ++frame_order) {
      const auto cloud = load_filtered_keyframe(poses[frame_order], nullptr);
      for (const auto & point : cloud.points) {
        const float ground = local_ground_value(point, ground_map, global_ground);
        const double h = height_above_ground(point, ground);
        if (h < object_min_height_ || h > object_max_height_) {
          continue;
        }
        auto & voxel = (*voxels)[voxel_key(point)];
        update_voxel_stats(voxel, point, h, static_cast<int>(frame_order));
        if (stats) {
          ++stats->object_points;
        }
      }

      if ((frame_order + 1) % 50 == 0 || frame_order + 1 == poses.size()) {
        RCLCPP_INFO(
          get_logger(), "Accumulated object evidence from %zu/%zu keyframes, object_voxels=%zu",
          frame_order + 1, poses.size(), voxels->size());
      }
    }
  }

  void accumulate_visibility_evidence(
    const std::vector<PoseRecord> & poses,
    std::unordered_map<VoxelKey, VoxelStats, VoxelKeyHash> * voxels) const
  {
    if (!enable_ray_tracing_visibility_) {
      return;
    }

    std::size_t rays_traced = 0;
    std::size_t free_votes = 0;
    for (std::size_t frame_order = 0; frame_order < poses.size(); ++frame_order) {
      const auto cloud = load_filtered_keyframe(poses[frame_order], nullptr);
      const Eigen::Vector3d origin = poses[frame_order].translation;
      std::size_t point_index = 0;
      for (const auto & point : cloud.points) {
        if ((point_index++ % static_cast<std::size_t>(ray_tracing_point_stride_)) != 0) {
          continue;
        }
        free_votes += trace_free_space_ray(
          origin, point_to_vector(point), static_cast<int>(frame_order), voxels);
        ++rays_traced;
      }

      if ((frame_order + 1) % 50 == 0 || frame_order + 1 == poses.size()) {
        RCLCPP_INFO(
          get_logger(), "Ray traced visibility from %zu/%zu keyframes, rays=%zu free_votes=%zu",
          frame_order + 1, poses.size(), rays_traced, free_votes);
      }
    }
  }

  double vector_axis_value(const Eigen::Vector3d & point, const int axis) const
  {
    return axis == 0 ? point.x() : (axis == 1 ? point.y() : point.z());
  }

  bool project_to_range_image(
    const Eigen::Vector3d & local_point,
    const RangeImage & image,
    int * azimuth_bin,
    int * elevation_bin,
    double * range) const
  {
    const double point_range = local_point.norm();
    if (!std::isfinite(point_range) || point_range < image.min_range_m || point_range > image.max_range_m) {
      return false;
    }

    // 当前雷达安装轴由配置决定。这里用 source_up_axis 选择竖直轴，
    // 用两个水平轴构造极坐标，保持后续 z-up 数据也有明确扩展入口。
    const double forward = vector_axis_value(local_point, horizontal_axes_[0]);
    const double lateral = vector_axis_value(local_point, horizontal_axes_[1]);
    const double vertical = up_sign_ * vector_axis_value(local_point, up_axis_);
    const double horizontal_range = std::hypot(forward, lateral);
    double azimuth = std::atan2(lateral, forward);
    const double elevation = std::atan2(vertical, horizontal_range);

    const double azimuth_span = image.azimuth_max_rad - image.azimuth_min_rad;
    const double full_circle = 2.0 * M_PI;
    if (azimuth_span >= full_circle - 1e-6) {
      while (azimuth < image.azimuth_min_rad) {
        azimuth += full_circle;
      }
      while (azimuth >= image.azimuth_max_rad) {
        azimuth -= full_circle;
      }
    }

    if (azimuth < image.azimuth_min_rad || azimuth >= image.azimuth_max_rad ||
      elevation < image.elevation_min_rad || elevation >= image.elevation_max_rad)
    {
      return false;
    }

    const double azimuth_ratio = (azimuth - image.azimuth_min_rad) / azimuth_span;
    const double elevation_ratio =
      (elevation - image.elevation_min_rad) / (image.elevation_max_rad - image.elevation_min_rad);
    *azimuth_bin = std::clamp(
      static_cast<int>(std::floor(azimuth_ratio * image.azimuth_bins)), 0, image.azimuth_bins - 1);
    *elevation_bin = std::clamp(
      static_cast<int>(std::floor(elevation_ratio * image.elevation_bins)), 0, image.elevation_bins - 1);
    *range = point_range;
    return true;
  }

  RangeImage build_range_image(const Cloud & local_cloud) const
  {
    RangeImage image;
    image.azimuth_bins = range_image_azimuth_bins_;
    image.elevation_bins = range_image_elevation_bins_;
    image.azimuth_min_rad = range_image_azimuth_min_deg_ * M_PI / 180.0;
    image.azimuth_max_rad = range_image_azimuth_max_deg_ * M_PI / 180.0;
    image.elevation_min_rad = range_image_elevation_min_deg_ * M_PI / 180.0;
    image.elevation_max_rad = range_image_elevation_max_deg_ * M_PI / 180.0;
    image.min_range_m = range_image_min_range_m_;
    image.max_range_m = range_image_max_range_m_;
    image.ranges.assign(
      static_cast<std::size_t>(image.azimuth_bins * image.elevation_bins),
      std::numeric_limits<float>::infinity());

    for (const auto & point : local_cloud.points) {
      int azimuth_bin = 0;
      int elevation_bin = 0;
      double range = 0.0;
      if (!project_to_range_image(point_to_vector(point), image, &azimuth_bin, &elevation_bin, &range)) {
        continue;
      }
      const std::size_t index =
        static_cast<std::size_t>(elevation_bin * image.azimuth_bins + azimuth_bin);
      image.ranges[index] = std::min(image.ranges[index], static_cast<float>(range));
    }

    image.valid_bins = 0;
    for (const auto range : image.ranges) {
      if (std::isfinite(range)) {
        ++image.valid_bins;
      }
    }
    return image;
  }

  std::vector<RangeImage> build_range_images(
    const std::vector<PoseRecord> & poses,
    CleanerStats * stats) const
  {
    std::vector<RangeImage> images;
    images.reserve(poses.size());
    std::size_t valid_bins = 0;
    for (std::size_t frame_order = 0; frame_order < poses.size(); ++frame_order) {
      const auto local_cloud = load_local_filtered_keyframe(poses[frame_order], nullptr);
      images.push_back(build_range_image(local_cloud));
      valid_bins += images.back().valid_bins;
      if ((frame_order + 1) % 50 == 0 || frame_order + 1 == poses.size()) {
        RCLCPP_INFO(
          get_logger(), "Built range images from %zu/%zu keyframes, last_valid_bins=%zu",
          frame_order + 1, poses.size(), images.back().valid_bins);
      }
    }
    if (stats) {
      stats->range_image_valid_bins = valid_bins;
    }
    return images;
  }

  bool lookup_range_image_measurement(
    const RangeImage & image,
    const int azimuth_bin,
    const int elevation_bin,
    double * measured_range) const
  {
    const double azimuth_span = image.azimuth_max_rad - image.azimuth_min_rad;
    const bool wrap_azimuth = azimuth_span >= 2.0 * M_PI - 1e-6;
    int valid_neighbors = 0;
    double nearest_range = std::numeric_limits<double>::infinity();
    for (int dv = -range_image_neighbor_radius_; dv <= range_image_neighbor_radius_; ++dv) {
      const int vv = elevation_bin + dv;
      if (vv < 0 || vv >= image.elevation_bins) {
        continue;
      }
      for (int du = -range_image_neighbor_radius_; du <= range_image_neighbor_radius_; ++du) {
        int uu = azimuth_bin + du;
        if (wrap_azimuth) {
          uu = (uu % image.azimuth_bins + image.azimuth_bins) % image.azimuth_bins;
        } else if (uu < 0 || uu >= image.azimuth_bins) {
          continue;
        }
        const auto range =
          image.ranges[static_cast<std::size_t>(vv * image.azimuth_bins + uu)];
        if (!std::isfinite(range)) {
          continue;
        }
        ++valid_neighbors;
        nearest_range = std::min(nearest_range, static_cast<double>(range));
      }
    }
    if (valid_neighbors < range_image_min_valid_neighbors_ || !std::isfinite(nearest_range)) {
      return false;
    }
    *measured_range = nearest_range;
    return true;
  }

  RangeVisibility classify_range_visibility(
    const Eigen::Vector3d & local_point,
    const RangeImage & image) const
  {
    int azimuth_bin = 0;
    int elevation_bin = 0;
    double map_range = 0.0;
    if (!project_to_range_image(local_point, image, &azimuth_bin, &elevation_bin, &map_range)) {
      return RangeVisibility::Unknown;
    }

    double measured_range = 0.0;
    if (!lookup_range_image_measurement(image, azimuth_bin, elevation_bin, &measured_range)) {
      return RangeVisibility::Unknown;
    }

    if (map_range < measured_range - range_image_free_margin_m_) {
      return RangeVisibility::Free;
    }
    if (std::abs(map_range - measured_range) <= range_image_surface_thickness_m_) {
      return RangeVisibility::Observed;
    }
    if (map_range > measured_range + range_image_occluded_margin_m_) {
      return RangeVisibility::Occluded;
    }
    return RangeVisibility::Unknown;
  }

  bool voxel_hit_in_frame(const VoxelStats & stats, const int frame_order) const
  {
    return std::binary_search(stats.hit_frames.begin(), stats.hit_frames.end(), frame_order);
  }

  void record_later_free_frame(VoxelStats * voxel_stats, const int frame_order, CleanerStats * stats) const
  {
    if (!enable_temporal_obstacle_recheck_ || frame_order <= voxel_stats->last_frame) {
      return;
    }
    if (voxel_stats->last_later_free_seen_frame == frame_order) {
      return;
    }
    ++voxel_stats->later_free_count;
    voxel_stats->first_later_free_frame = std::min(voxel_stats->first_later_free_frame, frame_order);
    voxel_stats->last_later_free_frame = std::max(voxel_stats->last_later_free_frame, frame_order);
    voxel_stats->last_later_free_seen_frame = frame_order;
    if (stats) {
      ++stats->temporal_later_free_votes;
    }
  }

  void record_later_range_visibility(
    const RangeVisibility visibility,
    const int frame_order,
    VoxelStats * voxel_stats,
    CleanerStats * stats) const
  {
    if (!enable_temporal_obstacle_recheck_ || frame_order <= voxel_stats->last_frame) {
      return;
    }

    if (visibility == RangeVisibility::Free) {
      ++voxel_stats->later_range_image_free_count;
      record_later_free_frame(voxel_stats, frame_order, stats);
    } else if (visibility == RangeVisibility::Observed) {
      ++voxel_stats->later_observed_count;
      if (stats) {
        ++stats->temporal_later_observed_votes;
      }
    } else if (visibility == RangeVisibility::Occluded) {
      ++voxel_stats->later_occluded_count;
      if (stats) {
        ++stats->temporal_later_occluded_votes;
      }
    } else {
      ++voxel_stats->later_unknown_count;
      if (stats) {
        ++stats->temporal_later_unknown_votes;
      }
    }
  }

  void accumulate_pairwise_visibility(
    const RangeVisibility visibility,
    const bool target_frame_hit,
    VoxelStats * voxel_stats,
    CleanerStats * stats) const
  {
    if (!enable_pairwise_visibility_) {
      return;
    }

    // 双向互删只在共同可见区域生效：
    // - 目标帧也 hit 同一体素，视为 A_hit && B_hit，保护为固定障碍；
    // - 目标帧没 hit，且该位置在目标帧 range image 前方为空，才记为 A_hit && B_free。
    if (target_frame_hit && visibility != RangeVisibility::Unknown) {
      ++voxel_stats->pairwise_observed_count;
      if (stats) {
        ++stats->pairwise_observed_votes;
      }
      return;
    }

    if (visibility == RangeVisibility::Observed) {
      ++voxel_stats->pairwise_observed_count;
      if (stats) {
        ++stats->pairwise_observed_votes;
      }
    } else if (visibility == RangeVisibility::Free) {
      ++voxel_stats->pairwise_free_count;
      if (stats) {
        ++stats->pairwise_free_votes;
      }
    } else if (visibility == RangeVisibility::Occluded) {
      ++voxel_stats->pairwise_occluded_count;
      if (stats) {
        ++stats->pairwise_occluded_votes;
      }
    } else {
      ++voxel_stats->pairwise_unknown_count;
      if (stats) {
        ++stats->pairwise_unknown_votes;
      }
    }
  }

  void accumulate_range_image_visibility(
    const std::vector<PoseRecord> & poses,
    std::unordered_map<VoxelKey, VoxelStats, VoxelKeyHash> * voxels,
    CleanerStats * stats) const
  {
    if (!enable_range_image_visibility_ || voxels->empty()) {
      return;
    }

    const auto range_images = build_range_images(poses, stats);
    const double min_distance_sq =
      range_image_visibility_min_distance_m_ * range_image_visibility_min_distance_m_;
    const double max_distance_sq =
      range_image_visibility_max_distance_m_ * range_image_visibility_max_distance_m_;

    for (std::size_t frame_order = 0; frame_order < poses.size(); ++frame_order) {
      const auto & pose = poses[frame_order];
      const auto & image = range_images[frame_order];
      const Eigen::Quaterniond inverse_rotation = pose.rotation.conjugate();
      for (auto & [key, voxel_stats] : *voxels) {
        const Point center = voxel_center(key);
        const Eigen::Vector3d center_map = point_to_vector(center);
        const double distance_sq = (center_map - pose.translation).squaredNorm();
        if (distance_sq < min_distance_sq || distance_sq > max_distance_sq) {
          continue;
        }

        const Eigen::Vector3d local_point = inverse_rotation * (center_map - pose.translation);
        const RangeVisibility visibility = classify_range_visibility(local_point, image);
        const bool target_frame_hit = voxel_hit_in_frame(voxel_stats, static_cast<int>(frame_order));
        record_later_range_visibility(visibility, static_cast<int>(frame_order), &voxel_stats, stats);
        accumulate_pairwise_visibility(visibility, target_frame_hit, &voxel_stats, stats);
        if (visibility == RangeVisibility::Observed) {
          ++voxel_stats.range_image_observed_count;
          if (stats) {
            ++stats->range_image_observed_votes;
          }
        } else if (visibility == RangeVisibility::Free) {
          ++voxel_stats.range_image_free_count;
          if (stats) {
            ++stats->range_image_free_votes;
          }
        } else if (visibility == RangeVisibility::Occluded) {
          ++voxel_stats.range_image_occluded_count;
          if (stats) {
            ++stats->range_image_occluded_votes;
          }
        } else {
          ++voxel_stats.range_image_unknown_count;
          if (stats) {
            ++stats->range_image_unknown_votes;
          }
        }
        if (stats) {
          ++stats->range_image_projection_tests;
        }
      }

      if ((frame_order + 1) % 50 == 0 || frame_order + 1 == poses.size()) {
        RCLCPP_INFO(
          get_logger(),
          "Accumulated range-image visibility from %zu/%zu keyframes, tests=%zu observed=%zu free=%zu "
          "occluded=%zu unknown=%zu",
          frame_order + 1, poses.size(), stats ? stats->range_image_projection_tests : 0,
          stats ? stats->range_image_observed_votes : 0, stats ? stats->range_image_free_votes : 0,
          stats ? stats->range_image_occluded_votes : 0, stats ? stats->range_image_unknown_votes : 0);
      }
    }
  }

  std::size_t trace_free_space_ray(
    const Eigen::Vector3d & origin,
    const Eigen::Vector3d & endpoint,
    const int frame_order,
    std::unordered_map<VoxelKey, VoxelStats, VoxelKeyHash> * voxels) const
  {
    Eigen::Vector3d ray = endpoint - origin;
    const double range = ray.norm();
    const double trace_length =
      std::min(range - ray_tracing_free_vote_margin_m_, ray_tracing_max_range_m_);
    if (!std::isfinite(range) || trace_length <= 0.0) {
      return 0;
    }

    const Eigen::Vector3d direction = ray / range;
    VoxelKey current = voxel_key(origin);

    std::array<int, 3> step{0, 0, 0};
    std::array<double, 3> t_max;
    std::array<double, 3> t_delta;
    t_max.fill(std::numeric_limits<double>::infinity());
    t_delta.fill(std::numeric_limits<double>::infinity());

    for (int axis = 0; axis < 3; ++axis) {
      const double dir = direction[axis];
      if (std::abs(dir) < 1e-9) {
        continue;
      }
      step[axis] = dir > 0.0 ? 1 : -1;
      const int key_value = key_axis_value(current, axis);
      const double boundary =
        (static_cast<double>(key_value) + (step[axis] > 0 ? 1.0 : 0.0)) * leaf_for_axis(axis);
      t_max[axis] = (boundary - origin[axis]) / dir;
      if (t_max[axis] < 0.0) {
        t_max[axis] = 0.0;
      }
      t_delta[axis] = leaf_for_axis(axis) / std::abs(dir);
    }

    std::size_t votes = 0;
    for (int steps = 0; steps < ray_tracing_max_steps_per_ray_; ++steps) {
      int axis = 0;
      if (t_max[1] < t_max[axis]) {
        axis = 1;
      }
      if (t_max[2] < t_max[axis]) {
        axis = 2;
      }
      if (!std::isfinite(t_max[axis]) || t_max[axis] > trace_length) {
        break;
      }

      set_key_axis_value(&current, axis, key_axis_value(current, axis) + step[axis]);
      t_max[axis] += t_delta[axis];

      auto it = voxels->find(current);
      if (it == voxels->end()) {
        continue;
      }
      VoxelStats & stats = it->second;
      if (stats.last_seen_frame == frame_order || stats.last_free_seen_frame == frame_order) {
        continue;
      }
      ++stats.free_observation_count;
      if (frame_order > stats.last_frame) {
        ++stats.later_ray_free_count;
        record_later_free_frame(&stats, frame_order, nullptr);
      }
      stats.last_free_seen_frame = frame_order;
      ++votes;
    }
    return votes;
  }

  bool has_range_image_evidence(const VoxelStats & stats) const
  {
    return enable_range_image_visibility_ && use_range_image_for_classification_ &&
           (stats.range_image_observed_count + stats.range_image_free_count +
           stats.range_image_occluded_count + stats.range_image_unknown_count) > 0;
  }

  bool has_pairwise_evidence(const VoxelStats & stats) const
  {
    return enable_pairwise_visibility_ && use_pairwise_for_classification_ &&
           (stats.pairwise_observed_count + stats.pairwise_free_count +
           stats.pairwise_occluded_count + stats.pairwise_unknown_count) > 0;
  }

  int effective_observed_count(const VoxelStats & stats) const
  {
    int observed_count = stats.hit_frame_count;
    if (has_range_image_evidence(stats)) {
      observed_count = std::max(observed_count, stats.range_image_observed_count);
    }
    if (has_pairwise_evidence(stats)) {
      observed_count = std::max(observed_count, stats.pairwise_observed_count);
    }
    return observed_count;
  }

  int effective_free_count(const VoxelStats & stats) const
  {
    int free_count = stats.free_observation_count;
    if (has_range_image_evidence(stats)) {
      free_count = std::max(free_count, stats.range_image_free_count);
    }
    if (has_pairwise_evidence(stats)) {
      free_count = std::max(free_count, stats.pairwise_free_count);
    }
    return free_count;
  }

  int effective_occluded_count(const VoxelStats & stats) const
  {
    int occluded_count = stats.occluded_observation_count;
    if (has_range_image_evidence(stats)) {
      occluded_count = std::max(occluded_count, stats.range_image_occluded_count);
    }
    if (has_pairwise_evidence(stats)) {
      occluded_count = std::max(occluded_count, stats.pairwise_occluded_count);
    }
    return occluded_count;
  }

  TemporalObstacleState temporal_obstacle_state(const VoxelStats & stats) const
  {
    const int span = stats.last_frame >= stats.first_frame ?
      (stats.last_frame - stats.first_frame + 1) : 0;
    if (stats.hit_frame_count <= temporal_temp_max_hit_frames_ ||
      span <= temporal_temp_max_observation_span_)
    {
      return TemporalObstacleState::TempObstacle;
    }
    if (stats.hit_frame_count >= temporal_static_confirm_hit_frames_ &&
      span >= temporal_static_confirm_observation_span_)
    {
      return TemporalObstacleState::StaticObstacle;
    }
    return TemporalObstacleState::StaticCandidate;
  }

  int temporal_delete_threshold(const TemporalObstacleState state) const
  {
    if (state == TemporalObstacleState::TempObstacle) {
      return temporal_temp_delete_min_later_free_;
    }
    if (state == TemporalObstacleState::StaticCandidate) {
      return temporal_static_candidate_delete_min_later_free_;
    }
    return temporal_static_delete_min_later_free_;
  }

  bool has_temporal_later_free_delete_evidence(
    const VoxelStats & stats,
    const TemporalObstacleState state) const
  {
    if (!enable_temporal_obstacle_recheck_ || !use_temporal_recheck_for_classification_) {
      return false;
    }
    if (stats.later_free_count < temporal_delete_threshold(state)) {
      return false;
    }
    const int later_visible_count = stats.later_free_count + stats.later_observed_count;
    const double later_free_ratio = later_visible_count > 0 ?
      static_cast<double>(stats.later_free_count) / static_cast<double>(later_visible_count) : 0.0;
    return later_free_ratio >= temporal_delete_min_later_free_ratio_;
  }

  std::string temporal_delete_reason(const TemporalObstacleState state) const
  {
    if (state == TemporalObstacleState::TempObstacle) {
      return "temporal_temp_rechecked_free";
    }
    if (state == TemporalObstacleState::StaticCandidate) {
      return "temporal_static_candidate_rechecked_free";
    }
    return "temporal_static_rechecked_free";
  }

  ClassifiedVoxel classify_voxel(const VoxelStats & stats) const
  {
    ClassifiedVoxel result;
    const TemporalObstacleState temporal_state = temporal_obstacle_state(stats);
    result.temporal_state = temporal_state_to_string(temporal_state);
    const int span = stats.last_frame >= stats.first_frame ?
      (stats.last_frame - stats.first_frame + 1) : 0;
    const int observed_count = effective_observed_count(stats);
    const int free_count = effective_free_count(stats);
    const int occluded_count = effective_occluded_count(stats);
    const int visible_count = observed_count + free_count;
    const bool range_evidence = has_range_image_evidence(stats);
    const bool pairwise_evidence = has_pairwise_evidence(stats);
    const double free_ratio = visible_count > 0 ?
      static_cast<double>(free_count) / static_cast<double>(visible_count) : 0.0;
    const double observed_ratio = visible_count > 0 ?
      static_cast<double>(observed_count) / static_cast<double>(visible_count) : 0.0;
    const double occlusion_ratio = visible_count + occluded_count > 0 ?
      static_cast<double>(occluded_count) / static_cast<double>(visible_count + occluded_count) : 0.0;
    const int pairwise_visible_count = stats.pairwise_observed_count + stats.pairwise_free_count;
    const double pairwise_free_ratio = pairwise_visible_count > 0 ?
      static_cast<double>(stats.pairwise_free_count) / static_cast<double>(pairwise_visible_count) : 0.0;
    const double pairwise_observed_ratio = pairwise_visible_count > 0 ?
      static_cast<double>(stats.pairwise_observed_count) / static_cast<double>(pairwise_visible_count) : 0.0;
    const double pairwise_occlusion_ratio = pairwise_visible_count + stats.pairwise_occluded_count > 0 ?
      static_cast<double>(stats.pairwise_occluded_count) /
      static_cast<double>(pairwise_visible_count + stats.pairwise_occluded_count) : 0.0;
    const bool pairwise_free_space_evidence = pairwise_evidence &&
      pairwise_visible_count >= pairwise_min_visible_observations_for_removal_ &&
      pairwise_free_ratio >= pairwise_dynamic_free_ratio_ &&
      pairwise_observed_ratio <= pairwise_dynamic_max_observed_ratio_ &&
      pairwise_occlusion_ratio < pairwise_occlusion_keep_ratio_;

    if (static_cast<int>(stats.point_count) < min_points_per_voxel_) {
      ++result.dynamic_score;
    }
    if (observed_count <= max_dynamic_hit_frames_) {
      ++result.dynamic_score;
    }
    if (span <= max_dynamic_observation_span_) {
      ++result.dynamic_score;
    }
    if (stats.max_consecutive_hits <= max_dynamic_consecutive_hits_ &&
      stats.max_consecutive_hits == stats.hit_frame_count)
    {
      ++result.dynamic_score;
    }
    if (range_evidence) {
      if (visible_count >= range_image_min_visible_observations_for_removal_ &&
        free_ratio >= range_image_dynamic_free_ratio_ &&
        observed_ratio <= range_image_dynamic_max_observed_ratio_ &&
        occlusion_ratio < range_image_occlusion_keep_ratio_)
      {
        ++result.dynamic_score;
      }
    } else if (free_count > observed_count + 1) {
      ++result.dynamic_score;
    }
    if (pairwise_free_space_evidence) {
      ++result.dynamic_score;
    }

    if (observed_count >= min_static_hit_frames_) {
      ++result.static_score;
    }
    if (span >= min_static_observation_span_) {
      ++result.static_score;
    }
    if (static_cast<int>(stats.point_count) >= min_static_points_per_voxel_) {
      ++result.static_score;
    }
    if (range_evidence && visible_count > 0 && observed_ratio >= range_image_static_observed_ratio_) {
      ++result.static_score;
    }
    if (occluded_count > free_count || occlusion_ratio >= range_image_occlusion_keep_ratio_) {
      ++result.static_score;
    }
    if (pairwise_evidence && pairwise_visible_count > 0 &&
      pairwise_observed_ratio >= pairwise_static_observed_ratio_)
    {
      ++result.static_score;
    }
    if (pairwise_evidence &&
      (stats.pairwise_observed_count > stats.pairwise_free_count ||
      pairwise_occlusion_ratio >= pairwise_occlusion_keep_ratio_))
    {
      ++result.static_score;
    }

    if (has_temporal_later_free_delete_evidence(stats, temporal_state)) {
      result.klass = VoxelClass::Dynamic;
      result.reason = temporal_delete_reason(temporal_state);
      ++result.dynamic_score;
      return result;
    }

    const bool dynamic_candidate = result.dynamic_score >= min_dynamic_score_ &&
      result.static_score < min_static_score_to_keep_;
    const bool range_free_space_evidence = range_evidence ?
      (visible_count >= range_image_min_visible_observations_for_removal_ &&
      free_ratio >= range_image_dynamic_free_ratio_ &&
      observed_ratio <= range_image_dynamic_max_observed_ratio_ &&
      occlusion_ratio < range_image_occlusion_keep_ratio_) :
      (free_count >= min_free_observations_for_removal_ && free_count > 0);
    const bool has_free_space_evidence = pairwise_free_space_evidence || range_free_space_evidence;
    if (dynamic_candidate && (!require_visibility_evidence_for_removal_ || has_free_space_evidence)) {
      result.klass = VoxelClass::Dynamic;
      if (pairwise_free_space_evidence) {
        result.reason = "short_lived_with_pairwise_free_space";
      } else if (range_evidence && range_free_space_evidence) {
        result.reason = "short_lived_with_range_image_free_space";
      } else {
        result.reason = has_free_space_evidence ? "short_lived_with_free_space" :
          "short_lived_visibility_not_required";
      }
    } else if (dynamic_candidate) {
      result.klass = VoxelClass::Uncertain;
      if (pairwise_evidence && pairwise_occlusion_ratio >= pairwise_occlusion_keep_ratio_) {
        result.reason = "short_lived_pairwise_occluded_kept";
      } else if (pairwise_evidence && pairwise_visible_count < pairwise_min_visible_observations_for_removal_) {
        result.reason = "short_lived_insufficient_pairwise_common_visibility";
      } else if (range_evidence && occlusion_ratio >= range_image_occlusion_keep_ratio_) {
        result.reason = "short_lived_occluded_kept";
      } else if (range_evidence && visible_count < range_image_min_visible_observations_for_removal_) {
        result.reason = "short_lived_insufficient_range_image_evidence";
      } else {
        result.reason = "short_lived_no_free_space_evidence";
      }
    } else {
      result.klass = VoxelClass::Static;
      result.reason = "persistent_or_uncertain";
    }
    return result;
  }

  VoxelProbability compute_voxel_probability(const VoxelStats & stats) const
  {
    VoxelProbability probability;
    const int observed_count = effective_observed_count(stats);
    const int free_count = effective_free_count(stats);
    const int occluded_count = effective_occluded_count(stats);
    probability.observed_count =
      observed_count + free_count + occluded_count +
      (has_range_image_evidence(stats) ? stats.range_image_unknown_count : 0);

    const double hit = static_cast<double>(observed_count);
    const double free = static_cast<double>(free_count);
    const double denom = hit + free + occupancy_prior_hits_ + occupancy_prior_free_;
    probability.occupancy_probability =
      denom > 0.0 ? clamp01((hit + occupancy_prior_hits_) / denom) : 0.5;

    const int span = stats.last_frame >= stats.first_frame ?
      (stats.last_frame - stats.first_frame + 1) : 0;
    const double hit_score = clamp01(
      static_cast<double>(stats.hit_frame_count) / static_cast<double>(min_static_hit_frames_));
    const double span_score = clamp01(
      static_cast<double>(span) / static_cast<double>(probability_stability_reference_frames_));
    const double consecutive_score = clamp01(
      static_cast<double>(stats.max_consecutive_hits) / static_cast<double>(min_static_hit_frames_));
    const double density_score = clamp01(
      static_cast<double>(stats.point_count) / static_cast<double>(min_static_points_per_voxel_));
    const double free_ratio = (hit + free) > 0.0 ? clamp01(free / (hit + free)) : 0.0;
    const double occlusion_protection = has_range_image_evidence(stats) ?
      clamp01(static_cast<double>(occluded_count) /
      static_cast<double>(std::max(1, observed_count + free_count + occluded_count))) : 0.0;

    // stability_score 是诊断分数：稳定命中越多越高，被射线穿空越多越低。
    probability.stability_score = clamp01(
      0.35 * probability.occupancy_probability +
      0.25 * hit_score +
      0.20 * span_score +
      0.10 * consecutive_score +
      0.10 * density_score -
      0.25 * free_ratio +
      0.10 * occlusion_protection);
    return probability;
  }

  std::unordered_map<VoxelKey, ClassifiedVoxel, VoxelKeyHash> classify_voxels(
    const std::unordered_map<VoxelKey, VoxelStats, VoxelKeyHash> & voxels,
    CleanerStats * stats) const
  {
    std::unordered_map<VoxelKey, ClassifiedVoxel, VoxelKeyHash> classified;
    classified.reserve(voxels.size());
    for (const auto & [key, voxel_stats] : voxels) {
      classified.emplace(key, classify_voxel(voxel_stats));
    }
    if (preserve_thin_static_) {
      preserve_thin_components(voxels, &classified, stats);
    }
    return classified;
  }

  std::vector<VoxelKey> dynamic_neighbors(const VoxelKey & key) const
  {
    std::vector<VoxelKey> out;
    out.reserve(26);
    for (int dx = -1; dx <= 1; ++dx) {
      for (int dy = -1; dy <= 1; ++dy) {
        for (int dz = -1; dz <= 1; ++dz) {
          if (dx == 0 && dy == 0 && dz == 0) {
            continue;
          }
          out.push_back(VoxelKey{key.x + dx, key.y + dy, key.z + dz});
        }
      }
    }
    return out;
  }

  void preserve_thin_components(
    const std::unordered_map<VoxelKey, VoxelStats, VoxelKeyHash> & voxels,
    std::unordered_map<VoxelKey, ClassifiedVoxel, VoxelKeyHash> * classified,
    CleanerStats * stats) const
  {
    std::unordered_map<VoxelKey, bool, VoxelKeyHash> visited;
    visited.reserve(classified->size());
    std::queue<VoxelKey> queue;
    std::vector<VoxelKey> component;

    for (const auto & [start_key, start_class] : *classified) {
      if (start_class.klass != VoxelClass::Dynamic || visited[start_key]) {
        continue;
      }

      component.clear();
      queue.push(start_key);
      visited[start_key] = true;
      int min_x = start_key.x;
      int max_x = start_key.x;
      int min_y = start_key.y;
      int max_y = start_key.y;
      int min_z = start_key.z;
      int max_z = start_key.z;

      while (!queue.empty()) {
        const VoxelKey key = queue.front();
        queue.pop();
        component.push_back(key);
        min_x = std::min(min_x, key.x);
        max_x = std::max(max_x, key.x);
        min_y = std::min(min_y, key.y);
        max_y = std::max(max_y, key.y);
        min_z = std::min(min_z, key.z);
        max_z = std::max(max_z, key.z);

        for (const auto & next : dynamic_neighbors(key)) {
          const auto next_class = classified->find(next);
          if (next_class == classified->end() || next_class->second.klass != VoxelClass::Dynamic ||
            visited[next])
          {
            continue;
          }
          visited[next] = true;
          queue.push(next);
        }
      }

      const int min_values[3] = {min_x, min_y, min_z};
      const int max_values[3] = {max_x, max_y, max_z};
      const double extent_a =
        (max_values[horizontal_axes_[0]] - min_values[horizontal_axes_[0]] + 1) *
        leaf_for_axis(horizontal_axes_[0]);
      const double extent_b =
        (max_values[horizontal_axes_[1]] - min_values[horizontal_axes_[1]] + 1) *
        leaf_for_axis(horizontal_axes_[1]);
      const double horizontal_length = std::max(extent_a, extent_b);
      const double vertical_extent =
        (max_values[up_axis_] - min_values[up_axis_] + 1) * leaf_for_axis(up_axis_);

      if (horizontal_length >= preserve_long_component_length_ &&
        vertical_extent <= preserve_thin_max_vertical_extent_)
      {
        for (const auto & key : component) {
          auto it = classified->find(key);
          if (it != classified->end()) {
            it->second.klass = VoxelClass::Static;
            it->second.reason = "preserved_thin_component";
            if (stats) {
              ++stats->preserved_component_voxels;
            }
          }
        }
      }
    }

    (void)voxels;
  }

  bool is_dynamic_point(
    const Point & point,
    const GroundMap & ground_map,
    const GroundPlane & global_ground,
    const std::unordered_map<VoxelKey, ClassifiedVoxel, VoxelKeyHash> & classified) const
  {
    const float ground = local_ground_value(point, ground_map, global_ground);
    const double h = height_above_ground(point, ground);
    if (h < object_min_height_ || h > object_max_height_) {
      return false;
    }
    if (!enable_dynamic_point_removal_) {
      return false;
    }
    const auto it = classified.find(voxel_key(point));
    return it != classified.end() && it->second.klass == VoxelClass::Dynamic;
  }

  ClassifiedVoxel classify_point_for_debug(
    const Point & point,
    const GroundMap & ground_map,
    const GroundPlane & global_ground,
    const std::unordered_map<VoxelKey, ClassifiedVoxel, VoxelKeyHash> & classified) const
  {
    const float ground = local_ground_value(point, ground_map, global_ground);
    const double h = height_above_ground(point, ground);
    if (h < object_min_height_ || h > object_max_height_) {
      return ClassifiedVoxel{VoxelClass::Static, 0, 0, "outside_object_height"};
    }

    const auto it = classified.find(voxel_key(point));
    if (it == classified.end()) {
      return ClassifiedVoxel{VoxelClass::Static, 0, 0, "not_object_voxel"};
    }
    return it->second;
  }

  bool is_red_or_yellow_candidate_point(
    const Point & point,
    const GroundMap & ground_map,
    const GroundPlane & global_ground,
    const std::unordered_map<VoxelKey, ClassifiedVoxel, VoxelKeyHash> & classified) const
  {
    const float ground = local_ground_value(point, ground_map, global_ground);
    const double h = height_above_ground(point, ground);
    if (h < object_min_height_ || h > object_max_height_) {
      return false;
    }

    const auto it = classified.find(voxel_key(point));
    if (it == classified.end()) {
      return false;
    }

    // 仅过滤彩色调试图里的红色 dynamic 和黄色 uncertain；地面与青色保护结构都保留。
    return it->second.klass == VoxelClass::Dynamic || it->second.klass == VoxelClass::Uncertain;
  }

  ColorPoint make_colored_point(const Point & point, const ClassifiedVoxel & classified) const
  {
    ColorPoint color_point;
    color_point.x = point.x;
    color_point.y = point.y;
    color_point.z = point.z;

    // 红色：可删除动态候选；黄色：证据不足的不确定候选；青色：被细长结构保护的候选；灰色：普通静态。
    if (classified.klass == VoxelClass::Dynamic) {
      color_point.r = 255;
      color_point.g = 32;
      color_point.b = 32;
    } else if (classified.klass == VoxelClass::Uncertain) {
      color_point.r = 255;
      color_point.g = 210;
      color_point.b = 32;
    } else if (classified.reason == "preserved_thin_component") {
      color_point.r = 40;
      color_point.g = 220;
      color_point.b = 255;
    } else {
      color_point.r = 180;
      color_point.g = 180;
      color_point.b = 180;
    }
    return color_point;
  }

  ColorPoint make_probability_point(
    const VoxelKey & key,
    const VoxelProbability & probability,
    const ClassifiedVoxel & classified) const
  {
    const auto center = voxel_center(key);
    ColorPoint color_point;
    color_point.x = center.x;
    color_point.y = center.y;
    color_point.z = center.z;

    if (classified.klass == VoxelClass::Dynamic) {
      color_point.r = 255;
      color_point.g = 32;
      color_point.b = 32;
    } else if (classified.klass == VoxelClass::Uncertain) {
      color_point.r = 255;
      color_point.g = 210;
      color_point.b = 32;
    } else if (classified.reason == "preserved_thin_component") {
      color_point.r = 40;
      color_point.g = 220;
      color_point.b = 255;
    } else {
      const double stability = clamp01(probability.stability_score);
      const double occupancy = clamp01(probability.occupancy_probability);
      color_point.r = static_cast<std::uint8_t>(std::round(255.0 * (1.0 - stability)));
      color_point.g = static_cast<std::uint8_t>(std::round(255.0 * stability));
      color_point.b = static_cast<std::uint8_t>(std::round(96.0 * (1.0 - occupancy)));
    }
    return color_point;
  }

  void write_colored_debug_map(
    const std::vector<PoseRecord> & poses,
    const GroundMap & ground_map,
    const GroundPlane & global_ground,
    const std::unordered_map<VoxelKey, ClassifiedVoxel, VoxelKeyHash> & classified,
    const std::filesystem::path & colored_path) const
  {
    if (colored_path.empty()) {
      return;
    }

    ColorCloud colored_cloud;
    std::unordered_set<VoxelKey, VoxelKeyHash> seen;
    for (const auto & pose : poses) {
      const auto cloud = load_filtered_keyframe(pose, nullptr);
      for (const auto & point : cloud.points) {
        if (!dedup_emit(point, &seen)) {
          continue;
        }
        colored_cloud.push_back(
          make_colored_point(point, classify_point_for_debug(point, ground_map, global_ground, classified)));
      }
    }
    colored_cloud.width = static_cast<std::uint32_t>(colored_cloud.size());
    colored_cloud.height = 1;
    colored_cloud.is_dense = false;

    pcl::PCDWriter writer;
    ensure_parent_dir(colored_path);
    if (writer.write<ColorPoint>(colored_path.string(), colored_cloud, binary_output_) != 0) {
      throw std::runtime_error("failed to write colored dynamic debug map: " + colored_path.string());
    }
  }

  std::size_t write_probability_outputs(
    const std::filesystem::path & probability_pcd_path,
    const std::filesystem::path & probability_csv_path,
    const std::unordered_map<VoxelKey, VoxelStats, VoxelKeyHash> & voxels,
    const std::unordered_map<VoxelKey, ClassifiedVoxel, VoxelKeyHash> & classified) const
  {
    if (probability_pcd_path.empty() && probability_csv_path.empty()) {
      return 0;
    }

    ColorCloud probability_cloud;
    const bool write_pcd = !probability_pcd_path.empty();
    if (write_pcd) {
      probability_cloud.reserve(voxels.size());
    }

    std::ofstream csv;
    if (!probability_csv_path.empty()) {
      ensure_parent_dir(probability_csv_path);
      csv.open(probability_csv_path);
      if (!csv) {
        throw std::runtime_error("failed to open probability csv: " + probability_csv_path.string());
      }
      csv << std::fixed << std::setprecision(6);
      csv <<
        "ix,iy,iz,center_x,center_y,center_z,point_count,hit_count,effective_observed_count,"
        "effective_free_count,effective_occluded_count,unknown_count,ray_free_count,"
        "ri_observed_count,ri_free_count,ri_occluded_count,ri_unknown_count,visible_count,"
        "free_ratio,observed_ratio,occlusion_ratio,pairwise_observed_count,pairwise_free_count,"
        "pairwise_occluded_count,pairwise_unknown_count,pairwise_visible_count,pairwise_free_ratio,"
        "pairwise_observed_ratio,pairwise_occlusion_ratio,temporal_state,later_free_count,"
        "later_ray_free_count,later_range_image_free_count,later_observed_count,later_occluded_count,"
        "later_unknown_count,later_visible_count,later_free_ratio,first_later_free_frame,last_later_free_frame,"
        "evidence_count,first_frame,last_frame,"
        "span,max_consecutive_hits,min_height,max_height,mean_height,occupancy_probability,stability_score,"
        "dynamic_score,static_score,class,reason\n";
    }

    std::size_t output_voxels = 0;
    for (const auto & [key, stats] : voxels) {
      const auto probability = compute_voxel_probability(stats);
      if (probability.observed_count < probability_map_min_observations_) {
        continue;
      }

      ClassifiedVoxel classified_voxel;
      const auto class_it = classified.find(key);
      if (class_it != classified.end()) {
        classified_voxel = class_it->second;
      }

      if (write_pcd) {
        probability_cloud.push_back(make_probability_point(key, probability, classified_voxel));
      }

      if (csv) {
        const auto center = voxel_center(key);
        const int span = stats.last_frame >= stats.first_frame ?
          (stats.last_frame - stats.first_frame + 1) : 0;
        const double mean_height = stats.point_count > 0 ?
          stats.sum_height / static_cast<double>(stats.point_count) : 0.0;
        const int observed_count = effective_observed_count(stats);
        const int free_count = effective_free_count(stats);
        const int occluded_count = effective_occluded_count(stats);
        const int unknown_count = has_range_image_evidence(stats) ? stats.range_image_unknown_count : 0;
        const int visible_count = observed_count + free_count;
        const double free_ratio = visible_count > 0 ?
          static_cast<double>(free_count) / static_cast<double>(visible_count) : 0.0;
        const double observed_ratio = visible_count > 0 ?
          static_cast<double>(observed_count) / static_cast<double>(visible_count) : 0.0;
        const double occlusion_ratio = visible_count + occluded_count > 0 ?
          static_cast<double>(occluded_count) / static_cast<double>(visible_count + occluded_count) : 0.0;
        const int pairwise_visible_count = stats.pairwise_observed_count + stats.pairwise_free_count;
        const double pairwise_free_ratio = pairwise_visible_count > 0 ?
          static_cast<double>(stats.pairwise_free_count) / static_cast<double>(pairwise_visible_count) : 0.0;
        const double pairwise_observed_ratio = pairwise_visible_count > 0 ?
          static_cast<double>(stats.pairwise_observed_count) / static_cast<double>(pairwise_visible_count) : 0.0;
        const double pairwise_occlusion_ratio = pairwise_visible_count + stats.pairwise_occluded_count > 0 ?
          static_cast<double>(stats.pairwise_occluded_count) /
          static_cast<double>(pairwise_visible_count + stats.pairwise_occluded_count) : 0.0;
        const int later_visible_count = stats.later_free_count + stats.later_observed_count;
        const double later_free_ratio = later_visible_count > 0 ?
          static_cast<double>(stats.later_free_count) / static_cast<double>(later_visible_count) : 0.0;
        const int first_later_free_frame = stats.first_later_free_frame == std::numeric_limits<int>::max() ?
          -1 : stats.first_later_free_frame;
        csv << key.x << ',' << key.y << ',' << key.z << ','
            << center.x << ',' << center.y << ',' << center.z << ','
            << stats.point_count << ',' << stats.hit_frame_count << ','
            << observed_count << ',' << free_count << ',' << occluded_count << ',' << unknown_count << ','
            << stats.free_observation_count << ',' << stats.range_image_observed_count << ','
            << stats.range_image_free_count << ',' << stats.range_image_occluded_count << ','
            << stats.range_image_unknown_count << ',' << visible_count << ','
            << free_ratio << ',' << observed_ratio << ',' << occlusion_ratio << ','
            << stats.pairwise_observed_count << ',' << stats.pairwise_free_count << ','
            << stats.pairwise_occluded_count << ',' << stats.pairwise_unknown_count << ','
            << pairwise_visible_count << ',' << pairwise_free_ratio << ','
            << pairwise_observed_ratio << ',' << pairwise_occlusion_ratio << ','
            << classified_voxel.temporal_state << ','
            << stats.later_free_count << ',' << stats.later_ray_free_count << ','
            << stats.later_range_image_free_count << ',' << stats.later_observed_count << ','
            << stats.later_occluded_count << ',' << stats.later_unknown_count << ','
            << later_visible_count << ',' << later_free_ratio << ','
            << first_later_free_frame << ',' << stats.last_later_free_frame << ','
            << probability.observed_count << ',' << stats.first_frame << ',' << stats.last_frame << ',' << span << ','
            << stats.max_consecutive_hits << ',' << stats.min_height << ',' << stats.max_height << ','
            << mean_height << ',' << probability.occupancy_probability << ','
            << probability.stability_score << ',' << classified_voxel.dynamic_score << ','
            << classified_voxel.static_score << ',' << class_to_string(classified_voxel.klass) << ','
            << classified_voxel.reason << '\n';
      }
      ++output_voxels;
    }

    if (write_pcd) {
      probability_cloud.width = static_cast<std::uint32_t>(probability_cloud.size());
      probability_cloud.height = 1;
      probability_cloud.is_dense = false;

      pcl::PCDWriter writer;
      ensure_parent_dir(probability_pcd_path);
      if (probability_cloud.empty()) {
        write_empty_rgb_pcd(probability_pcd_path);
      } else if (writer.write<ColorPoint>(probability_pcd_path.string(), probability_cloud, binary_output_) != 0) {
        throw std::runtime_error("failed to write voxel probability map: " + probability_pcd_path.string());
      }
    }
    return output_voxels;
  }

  std::size_t write_red_yellow_removed_map(
    const std::vector<PoseRecord> & poses,
    const GroundMap & ground_map,
    const GroundPlane & global_ground,
    const std::unordered_map<VoxelKey, ClassifiedVoxel, VoxelKeyHash> & classified,
    const std::filesystem::path & output_path) const
  {
    if (output_path.empty()) {
      return 0;
    }

    Cloud kept_cloud;
    std::unordered_set<VoxelKey, VoxelKeyHash> seen;
    std::size_t removed_points = 0;
    for (const auto & pose : poses) {
      const auto cloud = load_filtered_keyframe(pose, nullptr);
      for (const auto & point : cloud.points) {
        if (is_red_or_yellow_candidate_point(point, ground_map, global_ground, classified)) {
          ++removed_points;
          continue;
        }
        if (!dedup_emit(point, &seen)) {
          continue;
        }
        kept_cloud.push_back(point);
      }
    }
    kept_cloud.width = static_cast<std::uint32_t>(kept_cloud.size());
    kept_cloud.height = 1;
    kept_cloud.is_dense = false;

    pcl::PCDWriter writer;
    ensure_parent_dir(output_path);
    if (writer.write<Point>(output_path.string(), kept_cloud, binary_output_) != 0) {
      throw std::runtime_error("failed to write red/yellow removed map: " + output_path.string());
    }
    return removed_points;
  }

  void write_outputs(
    const std::vector<PoseRecord> & poses,
    const GroundMap & ground_map,
    const GroundPlane & global_ground,
    const std::unordered_map<VoxelKey, ClassifiedVoxel, VoxelKeyHash> & classified,
    const std::filesystem::path & static_path,
    const std::filesystem::path & dynamic_path,
    CleanerStats * stats) const
  {
    Cloud static_cloud;
    Cloud dynamic_cloud;
    std::unordered_set<VoxelKey, VoxelKeyHash> static_seen;
    std::unordered_set<VoxelKey, VoxelKeyHash> dynamic_seen;

    for (std::size_t frame_order = 0; frame_order < poses.size(); ++frame_order) {
      const auto cloud = load_filtered_keyframe(poses[frame_order], nullptr);
      for (const auto & point : cloud.points) {
        if (is_dynamic_point(point, ground_map, global_ground, classified)) {
          if (!dedup_emit(point, &dynamic_seen)) {
            continue;
          }
          dynamic_cloud.push_back(point);
          if (stats) {
            ++stats->dynamic_points;
          }
        } else {
          if (!dedup_emit(point, &static_seen)) {
            continue;
          }
          static_cloud.push_back(point);
          if (stats) {
            ++stats->static_points;
          }
        }
      }
    }
    static_cloud.width = static_cast<std::uint32_t>(static_cloud.size());
    static_cloud.height = 1;
    static_cloud.is_dense = false;
    dynamic_cloud.width = static_cast<std::uint32_t>(dynamic_cloud.size());
    dynamic_cloud.height = 1;
    dynamic_cloud.is_dense = false;

    pcl::PCDWriter writer;
    ensure_parent_dir(static_path);
    if (writer.write<Point>(static_path.string(), static_cloud, binary_output_) != 0) {
      throw std::runtime_error("failed to write static cleaned map: " + static_path.string());
    }

    if (!dynamic_path.empty()) {
      ensure_parent_dir(dynamic_path);
      if (dynamic_cloud.empty()) {
        write_empty_point_pcd(dynamic_path);
      } else if (writer.write<Point>(dynamic_path.string(), dynamic_cloud, binary_output_) != 0) {
        throw std::runtime_error("failed to write removed dynamic map: " + dynamic_path.string());
      }
    }
  }

  void write_debug_csv(
    const std::filesystem::path & csv_path,
    const std::unordered_map<VoxelKey, VoxelStats, VoxelKeyHash> & voxels,
    const std::unordered_map<VoxelKey, ClassifiedVoxel, VoxelKeyHash> & classified) const
  {
    if (csv_path.empty()) {
      return;
    }

    ensure_parent_dir(csv_path);
    std::ofstream out(csv_path);
    if (!out) {
      throw std::runtime_error("failed to open debug csv: " + csv_path.string());
    }
    out <<
      "ix,iy,iz,center_x,center_y,center_z,point_count,hit_frame_count,first_frame,last_frame,"
      "span,max_consecutive_hits,min_height,max_height,mean_height,free_observations,"
      "occluded_observations,ri_observed_count,ri_free_count,ri_occluded_count,ri_unknown_count,"
      "pairwise_observed_count,pairwise_free_count,pairwise_occluded_count,pairwise_unknown_count,"
      "pairwise_visible_count,pairwise_free_ratio,pairwise_observed_ratio,pairwise_occlusion_ratio,"
      "temporal_state,later_free_count,later_ray_free_count,later_range_image_free_count,"
      "later_observed_count,later_occluded_count,later_unknown_count,later_visible_count,later_free_ratio,"
      "first_later_free_frame,last_later_free_frame,"
      "effective_observed_count,effective_free_count,effective_occluded_count,dynamic_score,"
      "static_score,class,reason\n";

    for (const auto & [key, stats] : voxels) {
      const auto center = voxel_center(key);
      const auto class_it = classified.find(key);
      ClassifiedVoxel result;
      if (class_it != classified.end()) {
        result = class_it->second;
      }
      const int span = stats.last_frame >= stats.first_frame ?
        (stats.last_frame - stats.first_frame + 1) : 0;
      const double mean_height = stats.point_count > 0 ?
        stats.sum_height / static_cast<double>(stats.point_count) : 0.0;
      const int observed_count = effective_observed_count(stats);
      const int free_count = effective_free_count(stats);
      const int occluded_count = effective_occluded_count(stats);
      const int pairwise_visible_count = stats.pairwise_observed_count + stats.pairwise_free_count;
      const double pairwise_free_ratio = pairwise_visible_count > 0 ?
        static_cast<double>(stats.pairwise_free_count) / static_cast<double>(pairwise_visible_count) : 0.0;
      const double pairwise_observed_ratio = pairwise_visible_count > 0 ?
        static_cast<double>(stats.pairwise_observed_count) / static_cast<double>(pairwise_visible_count) : 0.0;
      const double pairwise_occlusion_ratio = pairwise_visible_count + stats.pairwise_occluded_count > 0 ?
        static_cast<double>(stats.pairwise_occluded_count) /
        static_cast<double>(pairwise_visible_count + stats.pairwise_occluded_count) : 0.0;
      const int later_visible_count = stats.later_free_count + stats.later_observed_count;
      const double later_free_ratio = later_visible_count > 0 ?
        static_cast<double>(stats.later_free_count) / static_cast<double>(later_visible_count) : 0.0;
      const int first_later_free_frame = stats.first_later_free_frame == std::numeric_limits<int>::max() ?
        -1 : stats.first_later_free_frame;
      out << key.x << ',' << key.y << ',' << key.z << ','
          << center.x << ',' << center.y << ',' << center.z << ','
          << stats.point_count << ',' << stats.hit_frame_count << ','
          << stats.first_frame << ',' << stats.last_frame << ',' << span << ','
          << stats.max_consecutive_hits << ',' << stats.min_height << ',' << stats.max_height << ','
          << mean_height << ',' << stats.free_observation_count << ','
          << stats.occluded_observation_count << ',' << stats.range_image_observed_count << ','
          << stats.range_image_free_count << ',' << stats.range_image_occluded_count << ','
          << stats.range_image_unknown_count << ','
          << stats.pairwise_observed_count << ',' << stats.pairwise_free_count << ','
          << stats.pairwise_occluded_count << ',' << stats.pairwise_unknown_count << ','
          << pairwise_visible_count << ',' << pairwise_free_ratio << ','
          << pairwise_observed_ratio << ',' << pairwise_occlusion_ratio << ','
          << result.temporal_state << ','
          << stats.later_free_count << ',' << stats.later_ray_free_count << ','
          << stats.later_range_image_free_count << ',' << stats.later_observed_count << ','
          << stats.later_occluded_count << ',' << stats.later_unknown_count << ','
          << later_visible_count << ',' << later_free_ratio << ','
          << first_later_free_frame << ',' << stats.last_later_free_frame << ','
          << observed_count << ',' << free_count << ','
          << occluded_count << ',' << result.dynamic_score << ',' << result.static_score << ','
          << class_to_string(result.klass) << ','
          << result.reason << '\n';
    }
  }

  void clean()
  {
    const auto session_dir = std::filesystem::path(session_dir_);
    const auto poses_path = resolve_poses_path(session_dir, poses_file_);
    const auto static_path = resolve_output_path(poses_path, output_static_pcd_);
    const auto dynamic_path = output_dynamic_pcd_.empty() ?
      std::filesystem::path{} : resolve_output_path(poses_path, output_dynamic_pcd_);
    const auto colored_path = output_colored_debug_pcd_.empty() ?
      std::filesystem::path{} : resolve_output_path(poses_path, output_colored_debug_pcd_);
    const auto red_yellow_removed_path = output_red_yellow_removed_pcd_.empty() ?
      std::filesystem::path{} : resolve_output_path(poses_path, output_red_yellow_removed_pcd_);
    const auto debug_path = output_debug_csv_.empty() ?
      std::filesystem::path{} : resolve_output_path(poses_path, output_debug_csv_);
    const auto probability_pcd_path = output_probability_pcd_.empty() ?
      std::filesystem::path{} : resolve_output_path(poses_path, output_probability_pcd_);
    const auto probability_csv_path = output_probability_csv_.empty() ?
      std::filesystem::path{} : resolve_output_path(poses_path, output_probability_csv_);

    const auto poses = load_poses(poses_path);
    if (poses.empty()) {
      throw std::runtime_error("poses file has no keyframe records: " + poses_path.string());
    }

    CleanerStats stats;
    RCLCPP_INFO(
      get_logger(), "Cleaning dynamic map from %zu keyframes in %s using %s",
      poses.size(), poses_path.parent_path().string().c_str(), poses_file_.c_str());

    const GroundPlane global_ground = estimate_global_ground(poses, &stats);
    RCLCPP_INFO(
      get_logger(),
      "Global ground estimate on %s axis: %.3f source=%s samples=%zu ransac_inliers=%zu "
      "ratio=%.3f mean_residual=%.3f",
      up_axis_name_.c_str(), global_ground.representative_up, global_ground.source.c_str(), stats.floor_samples,
      stats.floor_ransac_inliers, global_ground.inlier_ratio, global_ground.mean_abs_residual);

    const GroundMap ground_map = build_ground_map(poses, global_ground, &stats);
    RCLCPP_INFO(
      get_logger(), "Local ground map: resolution=%.3f cells=%zu seed_points=%zu",
      local_ground_resolution_, ground_map.cells.size(), stats.ground_seed_points);

    std::unordered_map<VoxelKey, VoxelStats, VoxelKeyHash> voxels;
    accumulate_object_evidence(poses, ground_map, global_ground, &voxels, &stats);
    accumulate_visibility_evidence(poses, &voxels);
    accumulate_range_image_visibility(poses, &voxels, &stats);

    auto classified = classify_voxels(voxels, &stats);
    write_debug_csv(debug_path, voxels, classified);
    const std::size_t probability_voxels =
      write_probability_outputs(probability_pcd_path, probability_csv_path, voxels, classified);
    write_outputs(poses, ground_map, global_ground, classified, static_path, dynamic_path, &stats);
    const std::size_t red_yellow_removed_points =
      write_red_yellow_removed_map(poses, ground_map, global_ground, classified, red_yellow_removed_path);
    write_colored_debug_map(poses, ground_map, global_ground, classified, colored_path);

    std::size_t dynamic_voxels = 0;
    std::size_t uncertain_voxels = 0;
    for (const auto & [key, result] : classified) {
      (void)key;
      if (result.klass == VoxelClass::Dynamic) {
        ++dynamic_voxels;
      } else if (result.klass == VoxelClass::Uncertain) {
        ++uncertain_voxels;
      }
    }

    RCLCPP_INFO(
      get_logger(),
      "Wrote cleaned map: %s static_points=%zu dynamic_points=%zu object_voxels=%zu dynamic_voxels=%zu "
      "uncertain_voxels=%zu preserved_component_voxels=%zu input=%zu finite_removed=%zu "
      "local_range_removed=%zu world_bounds_removed=%zu",
      static_path.string().c_str(), stats.static_points, stats.dynamic_points, voxels.size(), dynamic_voxels,
      uncertain_voxels, stats.preserved_component_voxels, stats.input_points, stats.finite_removed,
      stats.local_range_removed, stats.world_bounds_removed);
    if (enable_range_image_visibility_) {
      RCLCPP_INFO(
        get_logger(),
        "Range image visibility summary: valid_bins=%zu tests=%zu observed=%zu free=%zu occluded=%zu "
        "unknown=%zu",
        stats.range_image_valid_bins, stats.range_image_projection_tests, stats.range_image_observed_votes,
        stats.range_image_free_votes, stats.range_image_occluded_votes, stats.range_image_unknown_votes);
    }
    if (enable_pairwise_visibility_) {
      RCLCPP_INFO(
        get_logger(),
        "Pairwise visibility summary: observed=%zu free=%zu occluded=%zu unknown=%zu",
        stats.pairwise_observed_votes, stats.pairwise_free_votes, stats.pairwise_occluded_votes,
        stats.pairwise_unknown_votes);
    }
    if (enable_temporal_obstacle_recheck_) {
      RCLCPP_INFO(
        get_logger(),
        "Temporal recheck summary: later_free=%zu later_observed=%zu later_occluded=%zu later_unknown=%zu",
        stats.temporal_later_free_votes, stats.temporal_later_observed_votes,
        stats.temporal_later_occluded_votes, stats.temporal_later_unknown_votes);
    }
    if (!enable_dynamic_point_removal_ && dynamic_voxels > 0) {
      RCLCPP_WARN(
        get_logger(),
        "Dynamic point removal is disabled. %zu dynamic candidate voxels are kept in the cleaned map; "
        "inspect dynamic_voxels.csv / removed_dynamic preview settings before enabling removal.",
        dynamic_voxels);
    }
    if (!dynamic_path.empty()) {
      RCLCPP_INFO(get_logger(), "Wrote removed dynamic points: %s", dynamic_path.string().c_str());
    }
    if (!colored_path.empty()) {
      RCLCPP_INFO(get_logger(), "Wrote colored dynamic debug map: %s", colored_path.string().c_str());
    }
    if (!red_yellow_removed_path.empty()) {
      RCLCPP_INFO(
        get_logger(), "Wrote red/yellow candidate removed map: %s removed_points=%zu",
        red_yellow_removed_path.string().c_str(), red_yellow_removed_points);
    }
    if (!probability_pcd_path.empty()) {
      RCLCPP_INFO(
        get_logger(), "Wrote voxel probability map: %s probability_voxels=%zu",
        probability_pcd_path.string().c_str(), probability_voxels);
    }
    if (!probability_csv_path.empty()) {
      RCLCPP_INFO(get_logger(), "Wrote voxel probability CSV: %s", probability_csv_path.string().c_str());
    }
    if (!debug_path.empty()) {
      RCLCPP_INFO(get_logger(), "Wrote voxel debug CSV: %s", debug_path.string().c_str());
    }
  }

  std::string session_dir_;
  std::string poses_file_;
  std::string output_static_pcd_;
  std::string output_dynamic_pcd_;
  std::string output_colored_debug_pcd_;
  std::string output_red_yellow_removed_pcd_;
  std::string output_debug_csv_;
  std::string output_probability_pcd_;
  std::string output_probability_csv_;
  bool binary_output_{true};
  bool clean_on_start_{true};

  bool enable_local_range_filter_{true};
  double min_point_range_m_{0.5};
  double max_point_range_m_{80.0};
  bool enable_world_bounds_filter_{false};
  double world_min_x_m_{-1000.0};
  double world_max_x_m_{1000.0};
  double world_min_y_m_{-1000.0};
  double world_max_y_m_{1000.0};
  double world_min_z_m_{-1000.0};
  double world_max_z_m_{1000.0};

  std::string up_axis_name_{"y"};
  int up_axis_{1};
  std::array<int, 2> horizontal_axes_{0, 2};
  double up_sign_{1.0};
  bool floor_is_low_{true};
  double floor_global_quantile_{0.03};
  int floor_sample_stride_{5};
  bool enable_ransac_floor_plane_{true};
  int floor_ransac_iterations_{300};
  double floor_ransac_distance_m_{0.06};
  double floor_ransac_max_tilt_deg_{8.0};
  int floor_ransac_min_inliers_{1000};
  double floor_ransac_min_inlier_ratio_{0.02};
  double floor_ransac_height_gate_m_{0.50};
  double local_ground_resolution_{0.25};
  double local_ground_quantile_{0.15};
  int local_ground_min_points_{4};
  int local_ground_search_radius_{2};
  double ground_seed_min_height_{-0.30};
  double ground_seed_max_height_{0.35};

  double voxel_size_xy_{0.10};
  double voxel_size_z_{0.10};
  double output_dedup_leaf_size_{0.05};
  double object_min_height_{0.05};
  double object_max_height_{2.50};
  int min_points_per_voxel_{3};

  int min_dynamic_score_{2};
  int max_dynamic_hit_frames_{4};
  int max_dynamic_observation_span_{12};
  int max_dynamic_consecutive_hits_{5};
  bool enable_dynamic_point_removal_{false};
  bool require_visibility_evidence_for_removal_{true};
  int min_free_observations_for_removal_{5};
  int min_static_score_to_keep_{4};
  int min_static_hit_frames_{5};
  int min_static_observation_span_{14};
  int min_static_points_per_voxel_{16};
  double occupancy_prior_hits_{1.0};
  double occupancy_prior_free_{1.0};
  int probability_stability_reference_frames_{8};
  int probability_map_min_observations_{1};

  bool enable_range_image_visibility_{true};
  bool use_range_image_for_classification_{true};
  int range_image_azimuth_bins_{720};
  int range_image_elevation_bins_{128};
  double range_image_azimuth_min_deg_{-180.0};
  double range_image_azimuth_max_deg_{180.0};
  double range_image_elevation_min_deg_{-90.0};
  double range_image_elevation_max_deg_{90.0};
  double range_image_min_range_m_{0.5};
  double range_image_max_range_m_{60.0};
  double range_image_free_margin_m_{0.25};
  double range_image_surface_thickness_m_{0.20};
  double range_image_occluded_margin_m_{0.25};
  int range_image_neighbor_radius_{1};
  int range_image_min_valid_neighbors_{1};
  double range_image_visibility_min_distance_m_{0.5};
  double range_image_visibility_max_distance_m_{15.0};
  int range_image_min_visible_observations_for_removal_{2};
  double range_image_dynamic_free_ratio_{0.45};
  double range_image_dynamic_max_observed_ratio_{0.40};
  double range_image_static_observed_ratio_{0.70};
  double range_image_occlusion_keep_ratio_{0.70};

  bool enable_pairwise_visibility_{true};
  bool use_pairwise_for_classification_{true};
  int pairwise_min_visible_observations_for_removal_{2};
  double pairwise_dynamic_free_ratio_{0.45};
  double pairwise_dynamic_max_observed_ratio_{0.40};
  double pairwise_static_observed_ratio_{0.70};
  double pairwise_occlusion_keep_ratio_{0.70};

  bool enable_temporal_obstacle_recheck_{true};
  bool use_temporal_recheck_for_classification_{true};
  int temporal_temp_max_hit_frames_{4};
  int temporal_temp_max_observation_span_{12};
  int temporal_static_confirm_hit_frames_{8};
  int temporal_static_confirm_observation_span_{20};
  int temporal_temp_delete_min_later_free_{1};
  int temporal_static_candidate_delete_min_later_free_{2};
  int temporal_static_delete_min_later_free_{5};
  double temporal_delete_min_later_free_ratio_{0.55};

  bool preserve_thin_static_{true};
  double preserve_long_component_length_{0.30};
  double preserve_thin_max_vertical_extent_{0.30};

  bool enable_ray_tracing_visibility_{true};
  double ray_tracing_max_range_m_{80.0};
  double ray_tracing_free_vote_margin_m_{1.0};
  int ray_tracing_point_stride_{10};
  int ray_tracing_max_steps_per_ray_{2000};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<DynamicMapCleanerNode>();
  rclcpp::shutdown();
  return 0;
}
