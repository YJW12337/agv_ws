#include <pcl/common/transforms.h>
#include <pcl/filters/radius_outlier_removal.h>
#include <pcl/filters/statistical_outlier_removal.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/search/kdtree.h>
#include <pcl/segmentation/extract_clusters.h>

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

constexpr int kInvalidClusterId = -1;

enum class CellState
{
  Unknown,
  Free,
  Occupied,
};

struct PoseRecord
{
  std::size_t index{0};
  double stamp{0.0};
  std::filesystem::path pcd_path;
  Eigen::Vector3d translation{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond rotation{Eigen::Quaterniond::Identity()};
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

struct GroundMap
{
  double resolution{0.25};
  std::unordered_map<long long, float> cells;
};

struct BuildStats
{
  std::size_t input_points{0};
  std::size_t finite_removed{0};
  std::size_t local_range_removed{0};
  std::size_t world_bounds_removed{0};
  std::size_t map_points{0};
  std::size_t floor_samples{0};
  std::size_t floor_ransac_inliers{0};
  std::size_t ground_seed_points{0};
  std::size_t cropped_points{0};
  std::size_t ground_points{0};
  std::size_t obstacle_candidate_points{0};
  std::size_t kept_obstacle_cluster_points{0};
  std::size_t sor_outlier_removed{0};
  std::size_t radius_outlier_removed{0};
  std::size_t probability_rows{0};
  std::size_t probability_rows_used{0};
};

struct ClusterInfo
{
  int id{kInvalidClusterId};
  int point_count{0};
  double extent{0.0};
  float min_height{std::numeric_limits<float>::infinity()};
  float max_height{-std::numeric_limits<float>::infinity()};
  bool kept{false};
};

struct CellData
{
  int point_count{0};
  int ground_point_count{0};
  int obstacle_candidate_count{0};
  int obstacle_cluster_point_count{0};
  int probability_static_obstacle_votes{0};
  int probability_dynamic_or_uncertain_votes{0};
  int probability_unknown_votes{0};

  float ground_h{std::numeric_limits<float>::quiet_NaN()};
  float min_height{std::numeric_limits<float>::infinity()};
  float max_height{-std::numeric_limits<float>::infinity()};
  float mean_height{std::numeric_limits<float>::quiet_NaN()};
  float height_p10{std::numeric_limits<float>::quiet_NaN()};
  float height_median{std::numeric_limits<float>::quiet_NaN()};
  float height_p90{std::numeric_limits<float>::quiet_NaN()};
  float obstacle_z_min{std::numeric_limits<float>::quiet_NaN()};

  double unknown_ratio_sum{0.0};
  int unknown_ratio_count{0};
  CellState state{CellState::Unknown};
  std::string reason{"unclassified"};
  bool ground_cluster_trusted{false};
};

struct Grid
{
  double resolution{0.05};
  double origin_x{0.0};
  double origin_y{0.0};
  int width{0};
  int height{0};
  std::vector<CellData> cells;

  int index(const int x, const int y) const { return y * width + x; }

  bool inside(const int x, const int y) const
  {
    return x >= 0 && y >= 0 && x < width && y < height;
  }
};

struct GroundClusterStats
{
  std::size_t candidate_cells{0};
  std::size_t components{0};
  std::size_t largest_component_cells{0};
  std::size_t trusted_cells{0};
  std::size_t demoted_to_unknown{0};
};

std::filesystem::path resolve_path(
  const std::filesystem::path & base_dir, const std::filesystem::path & raw_path)
{
  if (raw_path.empty() || raw_path.is_absolute()) {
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
  const std::filesystem::path & session_dir, const std::string & output_path)
{
  return resolve_path(session_dir, output_path);
}

Eigen::Affine3f pose_to_affine(const PoseRecord & pose)
{
  Eigen::Affine3f transform = Eigen::Affine3f::Identity();
  transform.linear() = pose.rotation.cast<float>().toRotationMatrix();
  transform.translation() = pose.translation.cast<float>();
  return transform;
}

Eigen::Vector3d point_to_vector(const Point & point)
{
  return Eigen::Vector3d{point.x, point.y, point.z};
}

std::vector<std::string> split_csv_line(const std::string & line)
{
  std::vector<std::string> fields;
  std::string field;
  std::stringstream ss(line);
  while (std::getline(ss, field, ',')) {
    fields.push_back(field);
  }
  return fields;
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
  throw std::runtime_error("axis name must be x, y, or z");
}

std::string axis_name(const int axis)
{
  if (axis == 0) {
    return "x";
  }
  if (axis == 1) {
    return "y";
  }
  return "z";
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

void set_coordinate(Point * point, const int axis, const float value)
{
  if (axis == 0) {
    point->x = value;
  } else if (axis == 1) {
    point->y = value;
  } else {
    point->z = value;
  }
}

bool has_finite_xyz(const Point & point)
{
  return std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z);
}

double quantile(std::vector<float> values, double q)
{
  if (values.empty()) {
    return 0.0;
  }
  q = std::clamp(q, 0.0, 1.0);
  const auto nth = static_cast<std::size_t>(std::round(q * static_cast<double>(values.size() - 1)));
  std::nth_element(values.begin(), values.begin() + nth, values.end());
  return values[nth];
}

std::string basename_for_yaml(const std::string & path)
{
  return std::filesystem::path(path).filename().string();
}

void ensure_parent_dir(const std::filesystem::path & path)
{
  const auto parent = path.parent_path();
  if (!parent.empty()) {
    std::filesystem::create_directories(parent);
  }
}

void write_pgm(
  const std::filesystem::path & path,
  const int width,
  const int height,
  const std::vector<unsigned char> & pixels)
{
  ensure_parent_dir(path);
  std::ofstream out(path, std::ios::binary);
  if (!out) {
    throw std::runtime_error("failed to open " + path.string());
  }
  out << "P5\n" << width << " " << height << "\n255\n";
  for (int y = height - 1; y >= 0; --y) {
    const auto offset = static_cast<std::size_t>(y * width);
    out.write(reinterpret_cast<const char *>(pixels.data() + offset), width);
  }
}

void write_nav2_yaml(
  const std::filesystem::path & yaml_path,
  const std::filesystem::path & image_path,
  const Grid & grid,
  const std::string & mode,
  const double occupied_thresh,
  const double free_thresh)
{
  ensure_parent_dir(yaml_path);
  std::ofstream out(yaml_path);
  if (!out) {
    throw std::runtime_error("failed to open " + yaml_path.string());
  }
  out << "image: " << basename_for_yaml(image_path.string()) << "\n";
  out << "mode: " << mode << "\n";
  out << "resolution: " << grid.resolution << "\n";
  out << "origin: [" << grid.origin_x << ", " << grid.origin_y << ", 0.0]\n";
  out << "negate: 0\n";
  out << "occupied_thresh: " << occupied_thresh << "\n";
  out << "free_thresh: " << free_thresh << "\n";
}

std::string cell_state_name(const CellState state)
{
  if (state == CellState::Free) {
    return "FREE_TRAVERSABLE";
  }
  if (state == CellState::Occupied) {
    return "OCCUPIED_OBSTACLE";
  }
  return "UNKNOWN";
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

}  // namespace

class ElevationMapBuilderNode final : public rclcpp::Node
{
public:
  ElevationMapBuilderNode()
  : Node("elevation_map_builder_node")
  {
    declare_parameters();
    validate_parameters();

    if (build_on_start_) {
      build();
    }
  }

private:
  void declare_parameters()
  {
    session_dir_ = declare_parameter<std::string>("session_dir", "mapping_session");
    poses_file_ = declare_parameter<std::string>("poses_file", "poses_optimized.txt");
    input_pcd_ = declare_parameter<std::string>("input_pcd", "cleaned_corrected_map.pcd");
    input_probability_csv_ = declare_parameter<std::string>("input_probability_csv", "voxel_probability_map.csv");
    output_cropped_pcd_ = declare_parameter<std::string>("output_cropped_pcd", "elevation_cropped_map.pcd");
    output_elevation_csv_ = declare_parameter<std::string>("output_elevation_csv", "elevation_map.csv");
    output_elevation_image_ = declare_parameter<std::string>("output_elevation_image", "elevation_map.pgm");
    output_state_image_ = declare_parameter<std::string>("output_state_image", "elevation_state_debug.pgm");
    output_static_map_image_ =
      declare_parameter<std::string>("output_static_map_image", "elevation_nav2_static_map.pgm");
    output_static_map_yaml_ =
      declare_parameter<std::string>("output_static_map_yaml", "elevation_nav2_static_map.yaml");
    output_costmap_image_ = declare_parameter<std::string>("output_costmap_image", "elevation_costmap.pgm");
    output_costmap_yaml_ = declare_parameter<std::string>("output_costmap_yaml", "elevation_costmap.yaml");
    binary_output_ = declare_parameter<bool>("binary_output", true);
    build_on_start_ = declare_parameter<bool>("build_on_start", true);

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
    forward_axis_name_ = declare_parameter<std::string>("source_forward_axis", "z");
    left_axis_name_ = declare_parameter<std::string>("source_left_axis", "x");
    up_sign_ = declare_parameter<double>("up_sign", 1.0);
    forward_sign_ = declare_parameter<double>("forward_sign", 1.0);
    left_sign_ = declare_parameter<double>("left_sign", 1.0);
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

    height_crop_min_ = declare_parameter<double>("height_crop_min", -0.20);
    height_crop_max_ = declare_parameter<double>("height_crop_max", 0.60);
    ground_band_min_ = declare_parameter<double>("ground_band_min", -0.06);
    ground_band_max_ = declare_parameter<double>("ground_band_max", 0.08);
    obstacle_candidate_min_height_ = declare_parameter<double>("obstacle_candidate_min_height", 0.05);
    obstacle_candidate_max_height_ = declare_parameter<double>("obstacle_candidate_max_height", 0.60);
    obstacle_min_height_ = declare_parameter<double>("obstacle_min_height", 0.15);

    enable_statistical_outlier_filter_ = declare_parameter<bool>("enable_statistical_outlier_filter", true);
    sor_mean_k_ = declare_parameter<int>("sor_mean_k", 10);
    sor_stddev_mul_thresh_ = declare_parameter<double>("sor_stddev_mul_thresh", 2.0);
    enable_radius_outlier_filter_ = declare_parameter<bool>("enable_radius_outlier_filter", false);
    radius_outlier_search_ = declare_parameter<double>("radius_outlier_search", 0.18);
    radius_outlier_min_neighbors_ = declare_parameter<int>("radius_outlier_min_neighbors", 3);

    obstacle_cluster_tolerance_ = declare_parameter<double>("obstacle_cluster_tolerance", 0.25);
    obstacle_cluster_leaf_size_ = declare_parameter<double>("obstacle_cluster_leaf_size", 0.08);
    min_obstacle_cluster_points_ = declare_parameter<int>("min_obstacle_cluster_points", 12);
    min_obstacle_cluster_extent_ = declare_parameter<double>("min_obstacle_cluster_extent", 0.20);
    min_obstacle_points_per_cell_ = declare_parameter<int>("min_obstacle_points_per_cell", 1);
    obstacle_cluster_requires_cell_height_ = declare_parameter<bool>("obstacle_cluster_requires_cell_height", true);

    map_resolution_ = declare_parameter<double>("map_resolution", 0.05);
    map_padding_ = declare_parameter<double>("map_padding", 5.0);
    min_map_size_x_ = declare_parameter<double>("min_map_size_x", 20.0);
    min_map_size_y_ = declare_parameter<double>("min_map_size_y", 20.0);
    unknown_background_ = declare_parameter<bool>("unknown_background", true);
    nav2_unknown_gray_ = declare_parameter<int>("nav2_unknown_gray", 127);
    nav2_occupied_thresh_ = declare_parameter<double>("nav2_occupied_thresh", 0.65);
    nav2_free_thresh_ = declare_parameter<double>("nav2_free_thresh", 0.25);
    min_ground_points_per_cell_ = declare_parameter<int>("min_ground_points_per_cell", 1);
    free_max_obstacle_candidate_points_ = declare_parameter<int>("free_max_obstacle_candidate_points", 1);
    prefer_ground_over_unknown_ = declare_parameter<bool>("prefer_ground_over_unknown", true);
    ground_unknown_max_height_ = declare_parameter<double>("ground_unknown_max_height", obstacle_min_height_);
    enable_ground_cluster_filter_ = declare_parameter<bool>("enable_ground_cluster_filter", true);
    ground_cluster_connectivity_ = declare_parameter<int>("ground_cluster_connectivity", 8);
    ground_cluster_max_height_diff_ = declare_parameter<double>("ground_cluster_max_height_diff", 0.08);
    ground_cluster_min_cells_ = declare_parameter<int>("ground_cluster_min_cells", 20);
    ground_cluster_min_area_m2_ = declare_parameter<double>("ground_cluster_min_area_m2", 0.10);
    keep_largest_ground_cluster_ = declare_parameter<bool>("keep_largest_ground_cluster", true);
    max_step_height_ = declare_parameter<double>("max_step_height", 0.18);
    occupied_neighbor_radius_ = declare_parameter<int>("occupied_neighbor_radius", 1);
    occupied_min_neighbors_ = declare_parameter<int>("occupied_min_neighbors", 1);
    occupied_min_component_cells_ = declare_parameter<int>("occupied_min_component_cells", 6);
    occupied_min_component_length_ = declare_parameter<double>("occupied_min_component_length", 0.30);

    use_probability_csv_ = declare_parameter<bool>("use_probability_csv", true);
    probability_obstacle_threshold_ = declare_parameter<double>("probability_obstacle_threshold", 0.65);
    probability_stability_threshold_ = declare_parameter<double>("probability_stability_threshold", 0.55);
    probability_unknown_ratio_threshold_ = declare_parameter<double>("probability_unknown_ratio_threshold", 0.60);
    min_probability_obstacle_votes_ = declare_parameter<int>("min_probability_obstacle_votes", 1);
    probability_obstacle_requires_geometry_ = declare_parameter<bool>("probability_obstacle_requires_geometry", true);

    enable_free_connectivity_check_ = declare_parameter<bool>("enable_free_connectivity_check", false);
    use_first_pose_as_free_seed_ = declare_parameter<bool>("use_first_pose_as_free_seed", true);
    free_seed_x_ = declare_parameter<double>("free_seed_x", std::numeric_limits<double>::quiet_NaN());
    free_seed_y_ = declare_parameter<double>("free_seed_y", std::numeric_limits<double>::quiet_NaN());
    free_seed_search_radius_m_ = declare_parameter<double>("free_seed_search_radius_m", 2.0);
    enable_unknown_hole_filling_ = declare_parameter<bool>("enable_unknown_hole_filling", true);
    max_unknown_hole_cells_ = declare_parameter<int>("max_unknown_hole_cells", 20);

    static_map_inflate_radius_m_ = declare_parameter<double>("static_map_inflate_radius_m", 0.0);
    costmap_inflation_radius_m_ = declare_parameter<double>("costmap_inflation_radius_m", 0.30);
  }

  void validate_parameters()
  {
    up_axis_ = axis_index(up_axis_name_);
    forward_axis_ = axis_index(forward_axis_name_);
    left_axis_ = axis_index(left_axis_name_);
    if (up_axis_ == forward_axis_ || up_axis_ == left_axis_ || forward_axis_ == left_axis_) {
      throw std::runtime_error("source_up_axis/source_forward_axis/source_left_axis must be distinct");
    }
    if (std::abs(up_sign_) < 1e-9 || std::abs(forward_sign_) < 1e-9 || std::abs(left_sign_) < 1e-9) {
      throw std::runtime_error("axis signs must be non-zero");
    }

    if (min_point_range_m_ < 0.0 || max_point_range_m_ <= min_point_range_m_) {
      throw std::runtime_error("point range filter requires 0 <= min_point_range_m < max_point_range_m");
    }
    if (world_min_x_m_ >= world_max_x_m_ || world_min_y_m_ >= world_max_y_m_ ||
      world_min_z_m_ >= world_max_z_m_)
    {
      throw std::runtime_error("world bounds require min < max for x/y/z");
    }
    if (floor_sample_stride_ <= 0 || floor_ransac_iterations_ < 0 || floor_ransac_distance_m_ <= 0.0) {
      throw std::runtime_error("floor RANSAC parameters are invalid");
    }
    if (local_ground_resolution_ <= 0.0 || local_ground_min_points_ <= 0 || local_ground_search_radius_ < 0) {
      throw std::runtime_error("local ground parameters are invalid");
    }
    if (height_crop_max_ <= height_crop_min_ || obstacle_candidate_max_height_ <= obstacle_candidate_min_height_) {
      throw std::runtime_error("height crop/candidate ranges require min < max");
    }
    if (ground_band_max_ <= ground_band_min_) {
      throw std::runtime_error("ground band range requires ground_band_min < ground_band_max");
    }
    if (sor_mean_k_ <= 1 || sor_stddev_mul_thresh_ <= 0.0) {
      throw std::runtime_error("statistical outlier filter requires sor_mean_k > 1 and sor_stddev_mul_thresh > 0");
    }
    if (radius_outlier_search_ <= 0.0 || radius_outlier_min_neighbors_ < 1) {
      throw std::runtime_error("radius outlier filter parameters are invalid");
    }
    if (map_resolution_ <= 0.0 || map_padding_ < 0.0) {
      throw std::runtime_error("map_resolution must be > 0 and map_padding must be >= 0");
    }
    if (nav2_unknown_gray_ < 1 || nav2_unknown_gray_ > 253 ||
      nav2_free_thresh_ <= 0.0 || nav2_occupied_thresh_ >= 1.0 ||
      nav2_free_thresh_ >= nav2_occupied_thresh_)
    {
      throw std::runtime_error(
              "Nav2 thresholds require 0 < nav2_free_thresh < nav2_occupied_thresh < 1 "
              "and nav2_unknown_gray in [1, 253]");
    }
    const double unknown_occ = (255.0 - static_cast<double>(nav2_unknown_gray_)) / 255.0;
    if (unknown_background_ && (unknown_occ <= nav2_free_thresh_ || unknown_occ >= nav2_occupied_thresh_)) {
      throw std::runtime_error(
              "nav2_unknown_gray must map between nav2_free_thresh and nav2_occupied_thresh");
    }
    if (obstacle_cluster_tolerance_ <= 0.0 || obstacle_cluster_leaf_size_ < 0.0 ||
      min_obstacle_cluster_points_ <= 0)
    {
      throw std::runtime_error("obstacle cluster parameters are invalid");
    }
    if (ground_cluster_connectivity_ != 4 && ground_cluster_connectivity_ != 8) {
      throw std::runtime_error("ground_cluster_connectivity must be 4 or 8");
    }
    if (ground_unknown_max_height_ < ground_band_max_) {
      throw std::runtime_error("ground_unknown_max_height must be >= ground_band_max");
    }
    if (ground_cluster_max_height_diff_ < 0.0 || ground_cluster_min_cells_ < 1 ||
      ground_cluster_min_area_m2_ < 0.0)
    {
      throw std::runtime_error("ground cluster parameters are invalid");
    }
    if (occupied_neighbor_radius_ < 0 || occupied_min_neighbors_ < 0 ||
      occupied_min_component_cells_ < 0 || occupied_min_component_length_ < 0.0)
    {
      throw std::runtime_error("occupied cleanup parameters are invalid");
    }
    if (costmap_inflation_radius_m_ < 0.0 || static_map_inflate_radius_m_ < 0.0) {
      throw std::runtime_error("inflation radii must be >= 0");
    }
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

  Cloud load_input_pcd(const std::filesystem::path & path, BuildStats * stats) const
  {
    Cloud raw;
    if (pcl::io::loadPCDFile<Point>(path.string(), raw) != 0) {
      throw std::runtime_error("failed to load input PCD: " + path.string());
    }

    Cloud output;
    output.reserve(raw.size());
    for (const auto & point : raw.points) {
      if (!has_finite_xyz(point)) {
        if (stats) {
          ++stats->finite_removed;
        }
        continue;
      }
      if (!pass_world_bounds_filter(point)) {
        if (stats) {
          ++stats->world_bounds_removed;
        }
        continue;
      }
      output.push_back(point);
    }
    output.width = static_cast<std::uint32_t>(output.size());
    output.height = 1;
    output.is_dense = false;
    if (stats) {
      stats->input_points += raw.size();
      stats->map_points += output.size();
    }
    return output;
  }

  Cloud load_keyframe_map(const std::vector<PoseRecord> & poses, BuildStats * stats) const
  {
    Cloud map;
    std::size_t loaded = 0;
    for (const auto & pose : poses) {
      Cloud keyframe;
      if (pcl::io::loadPCDFile<Point>(pose.pcd_path.string(), keyframe) != 0) {
        throw std::runtime_error("failed to load valid keyframe PCD: " + pose.pcd_path.string());
      }

      Cloud local_filtered;
      local_filtered.reserve(keyframe.size());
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
        local_filtered.push_back(point);
      }
      local_filtered.width = static_cast<std::uint32_t>(local_filtered.size());
      local_filtered.height = 1;
      local_filtered.is_dense = false;

      Cloud transformed;
      pcl::transformPointCloudWithNormals(local_filtered, transformed, pose_to_affine(pose));
      for (const auto & point : transformed.points) {
        if (pass_world_bounds_filter(point)) {
          map.push_back(point);
        } else if (stats) {
          ++stats->world_bounds_removed;
        }
      }

      if (stats) {
        stats->input_points += keyframe.size();
      }
      ++loaded;
      if (loaded % 50 == 0 || loaded == poses.size()) {
        RCLCPP_INFO(
          get_logger(), "Loaded %zu/%zu keyframes for elevation map, kept=%zu",
          loaded, poses.size(), map.size());
      }
    }
    map.width = static_cast<std::uint32_t>(map.size());
    map.height = 1;
    map.is_dense = false;
    if (stats) {
      stats->map_points = map.size();
    }
    return map;
  }

  double signed_up_value(const Point & point) const
  {
    return up_sign_ * static_cast<double>(coordinate(point, up_axis_));
  }

  double map_x_value(const Point & point) const
  {
    return forward_sign_ * static_cast<double>(coordinate(point, forward_axis_));
  }

  double map_y_value(const Point & point) const
  {
    return left_sign_ * static_cast<double>(coordinate(point, left_axis_));
  }

  double pose_map_x(const PoseRecord & pose) const
  {
    return forward_sign_ * pose.translation[forward_axis_];
  }

  double pose_map_y(const PoseRecord & pose) const
  {
    return left_sign_ * pose.translation[left_axis_];
  }

  Point point_from_map_xy(const double map_x, const double map_y) const
  {
    Point point;
    set_coordinate(&point, forward_axis_, static_cast<float>(map_x / forward_sign_));
    set_coordinate(&point, left_axis_, static_cast<float>(map_y / left_sign_));
    set_coordinate(&point, up_axis_, 0.0F);
    return point;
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
    if (up_samples.empty()) {
      throw std::runtime_error("cannot estimate ground: no finite height samples");
    }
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

      // 只接收低侧平面，避免把天花板或高平台误选成地面。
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

  GroundPlane estimate_global_ground(const Cloud & cloud, BuildStats * stats) const
  {
    std::vector<Eigen::Vector3d> point_samples;
    std::vector<float> up_samples;
    point_samples.reserve(cloud.size() / static_cast<std::size_t>(floor_sample_stride_) + 1);
    up_samples.reserve(point_samples.capacity());
    std::size_t sample_counter = 0;
    for (const auto & point : cloud.points) {
      if ((sample_counter++ % static_cast<std::size_t>(floor_sample_stride_)) == 0) {
        point_samples.push_back(point_to_vector(point));
        up_samples.push_back(static_cast<float>(signed_up_value(point)));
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

  long long pack_cell(const int x, const int y) const
  {
    return (static_cast<long long>(x) << 32) ^ static_cast<unsigned int>(y);
  }

  std::pair<int, int> ground_cell_indices_from_xy(const double x, const double y) const
  {
    return {
      static_cast<int>(std::floor(x / local_ground_resolution_)),
      static_cast<int>(std::floor(y / local_ground_resolution_))};
  }

  std::pair<int, int> ground_cell_indices(const Point & point) const
  {
    return ground_cell_indices_from_xy(map_x_value(point), map_y_value(point));
  }

  long long ground_cell_key(const Point & point) const
  {
    const auto [x, y] = ground_cell_indices(point);
    return pack_cell(x, y);
  }

  GroundMap build_ground_map(const Cloud & cloud, const GroundPlane & global_ground, BuildStats * stats) const
  {
    std::unordered_map<long long, std::vector<float>> buckets;
    buckets.reserve(cloud.size() / 4 + 1);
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

    GroundMap ground;
    ground.resolution = local_ground_resolution_;
    ground.cells.reserve(buckets.size());
    const double q = floor_is_low_ ? local_ground_quantile_ : (1.0 - local_ground_quantile_);
    for (auto & [key, values] : buckets) {
      if (static_cast<int>(values.size()) < local_ground_min_points_) {
        continue;
      }
      ground.cells[key] = static_cast<float>(quantile(std::move(values), q));
    }
    return ground;
  }

  float local_ground_value_from_xy(
    const double x,
    const double y,
    const GroundMap & ground_map,
    const GroundPlane & global_ground) const
  {
    const auto [base_x, base_y] = ground_cell_indices_from_xy(x, y);
    for (int radius = 0; radius <= local_ground_search_radius_; ++radius) {
      float sum = 0.0F;
      int count = 0;
      for (int dx = -radius; dx <= radius; ++dx) {
        for (int dy = -radius; dy <= radius; ++dy) {
          const auto it = ground_map.cells.find(pack_cell(base_x + dx, base_y + dy));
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

    Point point = point_from_map_xy(x, y);
    return static_cast<float>(global_ground_value(point, global_ground));
  }

  float local_ground_value(const Point & point, const GroundMap & ground_map, const GroundPlane & global_ground)
    const
  {
    return local_ground_value_from_xy(
      map_x_value(point),
      map_y_value(point),
      ground_map,
      global_ground);
  }

  Grid make_grid(const Cloud & cloud) const
  {
    double min_x = std::numeric_limits<double>::infinity();
    double min_y = std::numeric_limits<double>::infinity();
    double max_x = -std::numeric_limits<double>::infinity();
    double max_y = -std::numeric_limits<double>::infinity();
    for (const auto & point : cloud.points) {
      const double x = map_x_value(point);
      const double y = map_y_value(point);
      min_x = std::min(min_x, x);
      min_y = std::min(min_y, y);
      max_x = std::max(max_x, x);
      max_y = std::max(max_y, y);
    }
    if (!std::isfinite(min_x) || !std::isfinite(min_y)) {
      throw std::runtime_error("cannot build grid from empty cloud");
    }

    min_x -= map_padding_;
    min_y -= map_padding_;
    max_x += map_padding_;
    max_y += map_padding_;

    if (max_x - min_x < min_map_size_x_) {
      const double center = 0.5 * (min_x + max_x);
      min_x = center - 0.5 * min_map_size_x_;
      max_x = center + 0.5 * min_map_size_x_;
    }
    if (max_y - min_y < min_map_size_y_) {
      const double center = 0.5 * (min_y + max_y);
      min_y = center - 0.5 * min_map_size_y_;
      max_y = center + 0.5 * min_map_size_y_;
    }

    Grid grid;
    grid.resolution = map_resolution_;
    grid.origin_x = min_x;
    grid.origin_y = min_y;
    grid.width = std::max(1, static_cast<int>(std::ceil((max_x - min_x) / grid.resolution)));
    grid.height = std::max(1, static_cast<int>(std::ceil((max_y - min_y) / grid.resolution)));
    grid.cells.resize(static_cast<std::size_t>(grid.width * grid.height));
    return grid;
  }

  bool point_to_cell(const Grid & grid, const Point & point, int * cell_x, int * cell_y) const
  {
    const double x = map_x_value(point);
    const double y = map_y_value(point);
    *cell_x = static_cast<int>(std::floor((x - grid.origin_x) / grid.resolution));
    *cell_y = static_cast<int>(std::floor((y - grid.origin_y) / grid.resolution));
    return grid.inside(*cell_x, *cell_y);
  }

  Cloud apply_mild_outlier_filter(const Cloud & input, BuildStats * stats) const
  {
    Cloud output = input;
    if (enable_statistical_outlier_filter_ &&
      output.size() >= static_cast<std::size_t>(sor_mean_k_))
    {
      const auto before = output.size();
      pcl::StatisticalOutlierRemoval<Point> sor;
      sor.setInputCloud(std::make_shared<Cloud>(output));
      sor.setMeanK(sor_mean_k_);
      sor.setStddevMulThresh(sor_stddev_mul_thresh_);
      Cloud filtered;
      sor.filter(filtered);
      filtered.width = static_cast<std::uint32_t>(filtered.size());
      filtered.height = 1;
      filtered.is_dense = false;
      if (stats && filtered.size() <= before) {
        stats->sor_outlier_removed += before - filtered.size();
      }
      output = std::move(filtered);
    }

    if (enable_radius_outlier_filter_ &&
      output.size() >= static_cast<std::size_t>(radius_outlier_min_neighbors_ + 1))
    {
      const auto before = output.size();
      pcl::RadiusOutlierRemoval<Point> radius;
      radius.setInputCloud(std::make_shared<Cloud>(output));
      radius.setRadiusSearch(radius_outlier_search_);
      radius.setMinNeighborsInRadius(radius_outlier_min_neighbors_);
      Cloud filtered;
      radius.filter(filtered);
      filtered.width = static_cast<std::uint32_t>(filtered.size());
      filtered.height = 1;
      filtered.is_dense = false;
      if (stats && filtered.size() <= before) {
        stats->radius_outlier_removed += before - filtered.size();
      }
      output = std::move(filtered);
    }

    output.width = static_cast<std::uint32_t>(output.size());
    output.height = 1;
    output.is_dense = false;
    return output;
  }

  Cloud crop_and_split_points(
    const Cloud & cloud,
    const GroundMap & ground_map,
    const GroundPlane & global_ground,
    Cloud * obstacle_candidates,
    std::vector<float> * obstacle_candidate_heights,
    BuildStats * stats) const
  {
    Cloud cropped;
    cropped.reserve(cloud.size());
    const bool collect_obstacles = obstacle_candidates != nullptr && obstacle_candidate_heights != nullptr;
    if (collect_obstacles) {
      obstacle_candidates->clear();
      obstacle_candidates->reserve(cloud.size() / 5 + 1);
      obstacle_candidate_heights->clear();
      obstacle_candidate_heights->reserve(cloud.size() / 5 + 1);
    }

    for (const auto & point : cloud.points) {
      const float ground = local_ground_value(point, ground_map, global_ground);
      const double h = height_above_ground(point, ground);
      if (h < height_crop_min_ || h > height_crop_max_) {
        continue;
      }
      cropped.push_back(point);
      if (h >= ground_band_min_ && h <= ground_band_max_ && stats) {
        ++stats->ground_points;
      }
      if (collect_obstacles && h >= obstacle_candidate_min_height_ && h <= obstacle_candidate_max_height_) {
        obstacle_candidates->push_back(point);
        obstacle_candidate_heights->push_back(static_cast<float>(h));
      }
    }

    cropped.width = static_cast<std::uint32_t>(cropped.size());
    cropped.height = 1;
    cropped.is_dense = false;
    if (collect_obstacles) {
      obstacle_candidates->width = static_cast<std::uint32_t>(obstacle_candidates->size());
      obstacle_candidates->height = 1;
      obstacle_candidates->is_dense = false;
    }
    if (stats) {
      stats->cropped_points = cropped.size();
      stats->obstacle_candidate_points = collect_obstacles ? obstacle_candidates->size() : 0;
    }
    return cropped;
  }

  std::vector<int> cluster_obstacle_candidates(
    const Cloud & obstacle_candidates,
    const std::vector<float> & obstacle_candidate_heights,
    std::vector<ClusterInfo> * clusters,
    BuildStats * stats) const
  {
    std::vector<int> cluster_by_point(obstacle_candidates.size(), kInvalidClusterId);
    clusters->clear();
    if (obstacle_candidates.empty()) {
      return cluster_by_point;
    }

    auto obstacle_cloud = std::make_shared<Cloud>(obstacle_candidates);
    auto tree = std::make_shared<pcl::search::KdTree<Point>>();
    tree->setInputCloud(obstacle_cloud);

    std::vector<pcl::PointIndices> extracted;
    pcl::EuclideanClusterExtraction<Point> extractor;
    extractor.setClusterTolerance(obstacle_cluster_tolerance_);
    extractor.setMinClusterSize(1);
    extractor.setMaxClusterSize(static_cast<int>(obstacle_candidates.size()));
    extractor.setSearchMethod(tree);
    extractor.setInputCloud(obstacle_cloud);
    extractor.extract(extracted);

    clusters->reserve(extracted.size());
    for (const auto & cluster : extracted) {
      ClusterInfo info;
      info.id = static_cast<int>(clusters->size());
      info.point_count = static_cast<int>(cluster.indices.size());
      Point min_pt;
      Point max_pt;
      min_pt.x = min_pt.y = min_pt.z = std::numeric_limits<float>::infinity();
      max_pt.x = max_pt.y = max_pt.z = -std::numeric_limits<float>::infinity();
      for (const int idx : cluster.indices) {
        const auto & point = obstacle_candidates.points[static_cast<std::size_t>(idx)];
        min_pt.x = std::min(min_pt.x, point.x);
        min_pt.y = std::min(min_pt.y, point.y);
        min_pt.z = std::min(min_pt.z, point.z);
        max_pt.x = std::max(max_pt.x, point.x);
        max_pt.y = std::max(max_pt.y, point.y);
        max_pt.z = std::max(max_pt.z, point.z);
        const float h = obstacle_candidate_heights[static_cast<std::size_t>(idx)];
        info.min_height = std::min(info.min_height, h);
        info.max_height = std::max(info.max_height, h);
      }
      const double dx = static_cast<double>(max_pt.x) - min_pt.x;
      const double dy = static_cast<double>(max_pt.y) - min_pt.y;
      const double dz = static_cast<double>(max_pt.z) - min_pt.z;
      info.extent = std::sqrt(dx * dx + dy * dy + dz * dz);
      info.kept =
        (info.point_count >= min_obstacle_cluster_points_ || info.extent >= min_obstacle_cluster_extent_) &&
        info.max_height >= obstacle_min_height_;

      for (const int idx : cluster.indices) {
        cluster_by_point[static_cast<std::size_t>(idx)] = info.id;
        if (info.kept && stats) {
          ++stats->kept_obstacle_cluster_points;
        }
      }
      clusters->push_back(info);
    }
    return cluster_by_point;
  }

  Cloud make_cluster_candidate_cloud(
    const Cloud & obstacle_candidates,
    const GroundMap & ground_map,
    const GroundPlane & global_ground,
    std::vector<float> * cluster_heights) const
  {
    Cloud cluster_cloud;
    if (obstacle_cluster_leaf_size_ > 0.0 && !obstacle_candidates.empty()) {
      pcl::VoxelGrid<Point> voxel;
      voxel.setInputCloud(std::make_shared<Cloud>(obstacle_candidates));
      voxel.setLeafSize(
        static_cast<float>(obstacle_cluster_leaf_size_),
        static_cast<float>(obstacle_cluster_leaf_size_),
        static_cast<float>(obstacle_cluster_leaf_size_));
      voxel.filter(cluster_cloud);
    } else {
      cluster_cloud = obstacle_candidates;
    }

    cluster_cloud.width = static_cast<std::uint32_t>(cluster_cloud.size());
    cluster_cloud.height = 1;
    cluster_cloud.is_dense = false;
    cluster_heights->clear();
    cluster_heights->reserve(cluster_cloud.size());
    for (const auto & point : cluster_cloud.points) {
      const float ground = local_ground_value(point, ground_map, global_ground);
      cluster_heights->push_back(static_cast<float>(height_above_ground(point, ground)));
    }
    return cluster_cloud;
  }

  void fill_grid(
    Grid * grid,
    const Cloud & cropped,
    const Cloud & obstacle_candidates,
    const std::vector<float> & obstacle_candidate_heights,
    const std::vector<int> & cluster_by_point,
    const std::vector<ClusterInfo> & clusters,
    const GroundMap & ground_map,
    const GroundPlane & global_ground,
    std::unordered_map<int, std::vector<float>> * height_samples) const
  {
    height_samples->clear();
    height_samples->reserve(cropped.size() / 4 + 1);

    for (const auto & point : cropped.points) {
      int cell_x = 0;
      int cell_y = 0;
      if (!point_to_cell(*grid, point, &cell_x, &cell_y)) {
        continue;
      }
      const int idx = grid->index(cell_x, cell_y);
      auto & cell = grid->cells[static_cast<std::size_t>(idx)];
      const float ground = local_ground_value(point, ground_map, global_ground);
      const float height = static_cast<float>(height_above_ground(point, ground));
      const float signed_up = static_cast<float>(signed_up_value(point));

      ++cell.point_count;
      cell.ground_h = ground;
      cell.min_height = std::min(cell.min_height, height);
      cell.max_height = std::max(cell.max_height, height);
      (*height_samples)[idx].push_back(height);
      if (height >= ground_band_min_ && height <= ground_band_max_) {
        ++cell.ground_point_count;
      }
      if (height >= obstacle_candidate_min_height_ && height <= obstacle_candidate_max_height_) {
        ++cell.obstacle_candidate_count;
        if (!std::isfinite(cell.obstacle_z_min)) {
          cell.obstacle_z_min = signed_up;
        } else {
          cell.obstacle_z_min = std::min(cell.obstacle_z_min, signed_up);
        }
      }
    }

    for (std::size_t i = 0; i < obstacle_candidates.size(); ++i) {
      const int cluster_id = cluster_by_point[i];
      if (cluster_id == kInvalidClusterId || !clusters[static_cast<std::size_t>(cluster_id)].kept) {
        continue;
      }
      int cell_x = 0;
      int cell_y = 0;
      if (!point_to_cell(*grid, obstacle_candidates.points[i], &cell_x, &cell_y)) {
        continue;
      }
      auto & cell = grid->cells[static_cast<std::size_t>(grid->index(cell_x, cell_y))];
      ++cell.obstacle_cluster_point_count;
      const float signed_up = static_cast<float>(signed_up_value(obstacle_candidates.points[i]));
      if (!std::isfinite(cell.obstacle_z_min)) {
        cell.obstacle_z_min = signed_up;
      } else {
        cell.obstacle_z_min = std::min(cell.obstacle_z_min, signed_up);
      }
      (void)obstacle_candidate_heights;
    }

    for (auto & [idx, samples] : *height_samples) {
      auto & cell = grid->cells[static_cast<std::size_t>(idx)];
      double sum = 0.0;
      for (const float value : samples) {
        sum += value;
      }
      cell.mean_height = static_cast<float>(sum / static_cast<double>(samples.size()));
      cell.height_p10 = static_cast<float>(quantile(samples, 0.10));
      cell.height_median = static_cast<float>(quantile(samples, 0.50));
      cell.height_p90 = static_cast<float>(quantile(samples, 0.90));
    }

    for (int y = 0; y < grid->height; ++y) {
      for (int x = 0; x < grid->width; ++x) {
        auto & cell = grid->cells[static_cast<std::size_t>(grid->index(x, y))];
        if (std::isfinite(cell.ground_h)) {
          continue;
        }
        const double wx = grid->origin_x + (x + 0.5) * grid->resolution;
        const double wy = grid->origin_y + (y + 0.5) * grid->resolution;
        cell.ground_h = local_ground_value_from_xy(wx, wy, ground_map, global_ground);
      }
    }
  }

  int header_index(const std::vector<std::string> & header, const std::string & name) const
  {
    for (std::size_t i = 0; i < header.size(); ++i) {
      if (header[i] == name) {
        return static_cast<int>(i);
      }
    }
    return -1;
  }

  double field_double(const std::vector<std::string> & fields, const int idx, const double fallback) const
  {
    if (idx < 0 || static_cast<std::size_t>(idx) >= fields.size()) {
      return fallback;
    }
    try {
      return std::stod(fields[static_cast<std::size_t>(idx)]);
    } catch (const std::exception &) {
      return fallback;
    }
  }

  std::string field_string(const std::vector<std::string> & fields, const int idx) const
  {
    if (idx < 0 || static_cast<std::size_t>(idx) >= fields.size()) {
      return {};
    }
    return fields[static_cast<std::size_t>(idx)];
  }

  void apply_probability_csv(
    Grid * grid,
    const GroundMap & ground_map,
    const GroundPlane & global_ground,
    const std::filesystem::path & probability_csv_path,
    BuildStats * stats) const
  {
    if (!use_probability_csv_ || probability_csv_path.empty() || !std::filesystem::exists(probability_csv_path)) {
      return;
    }

    std::ifstream in(probability_csv_path);
    if (!in) {
      throw std::runtime_error("failed to open probability CSV: " + probability_csv_path.string());
    }

    std::string line;
    if (!std::getline(in, line)) {
      return;
    }
    const auto header = split_csv_line(line);
    const int center_x_idx = header_index(header, "center_x");
    const int center_y_idx = header_index(header, "center_y");
    const int center_z_idx = header_index(header, "center_z");
    const int unknown_idx = header_index(header, "unknown_count");
    const int evidence_idx = header_index(header, "evidence_count");
    const int occupancy_idx = header_index(header, "occupancy_probability");
    const int stability_idx = header_index(header, "stability_score");
    const int class_idx = header_index(header, "class");

    while (std::getline(in, line)) {
      if (line.empty()) {
        continue;
      }
      const auto fields = split_csv_line(line);
      Point center;
      center.x = static_cast<float>(field_double(fields, center_x_idx, std::numeric_limits<double>::quiet_NaN()));
      center.y = static_cast<float>(field_double(fields, center_y_idx, std::numeric_limits<double>::quiet_NaN()));
      center.z = static_cast<float>(field_double(fields, center_z_idx, std::numeric_limits<double>::quiet_NaN()));
      if (!has_finite_xyz(center)) {
        continue;
      }
      if (stats) {
        ++stats->probability_rows;
      }
      const float ground = local_ground_value(center, ground_map, global_ground);
      const double h = height_above_ground(center, ground);
      if (h < obstacle_candidate_min_height_ || h > obstacle_candidate_max_height_) {
        continue;
      }

      int cell_x = 0;
      int cell_y = 0;
      if (!point_to_cell(*grid, center, &cell_x, &cell_y)) {
        continue;
      }
      auto & cell = grid->cells[static_cast<std::size_t>(grid->index(cell_x, cell_y))];
      const double occupancy = field_double(fields, occupancy_idx, 0.5);
      const double stability = field_double(fields, stability_idx, 0.0);
      const double unknown = field_double(fields, unknown_idx, 0.0);
      const double evidence = std::max(1.0, field_double(fields, evidence_idx, 1.0));
      const double unknown_ratio = std::clamp(unknown / evidence, 0.0, 1.0);
      const std::string klass = field_string(fields, class_idx);
      cell.unknown_ratio_sum += unknown_ratio;
      ++cell.unknown_ratio_count;
      if (unknown_ratio >= probability_unknown_ratio_threshold_) {
        ++cell.probability_unknown_votes;
      }
      if (klass == "static" && occupancy >= probability_obstacle_threshold_ &&
        stability >= probability_stability_threshold_)
      {
        ++cell.probability_static_obstacle_votes;
      } else if (klass == "dynamic" || klass == "uncertain") {
        ++cell.probability_dynamic_or_uncertain_votes;
      }
      if (stats) {
        ++stats->probability_rows_used;
      }
    }
  }

  bool has_cell_obstacle_height(const CellData & cell) const
  {
    return std::isfinite(cell.max_height) && cell.max_height >= obstacle_min_height_;
  }

  bool has_obstacle_cluster_support(const CellData & cell) const
  {
    if (cell.obstacle_cluster_point_count < min_obstacle_points_per_cell_) {
      return false;
    }
    return !obstacle_cluster_requires_cell_height_ || has_cell_obstacle_height(cell);
  }

  bool has_probability_obstacle_support(const CellData & cell) const
  {
    if (cell.probability_static_obstacle_votes < min_probability_obstacle_votes_) {
      return false;
    }
    if (!probability_obstacle_requires_geometry_) {
      return true;
    }
    return cell.point_count > 0 && cell.obstacle_candidate_count > 0 && has_cell_obstacle_height(cell);
  }

  bool has_high_confidence_obstacle(const CellData & cell) const
  {
    return has_obstacle_cluster_support(cell) || has_probability_obstacle_support(cell);
  }

  bool has_stable_ground(const CellData & cell) const
  {
    return cell.ground_point_count >= min_ground_points_per_cell_ && std::isfinite(cell.ground_h);
  }

  double average_unknown_ratio(const CellData & cell) const
  {
    if (cell.unknown_ratio_count <= 0) {
      return 0.0;
    }
    return cell.unknown_ratio_sum / static_cast<double>(cell.unknown_ratio_count);
  }

  void classify_cells(Grid * grid) const
  {
    for (auto & cell : grid->cells) {
      if (has_high_confidence_obstacle(cell)) {
        cell.state = CellState::Occupied;
        cell.reason = has_obstacle_cluster_support(cell) ?
          "obstacle_cluster" : "probability_static_obstacle";
        continue;
      }

      if (has_stable_ground(cell) &&
        cell.obstacle_candidate_count <= free_max_obstacle_candidate_points_ &&
        cell.probability_static_obstacle_votes == 0 &&
        cell.probability_unknown_votes == 0 &&
        cell.probability_dynamic_or_uncertain_votes == 0)
      {
        cell.state = CellState::Free;
        cell.reason = "stable_ground_no_obstacle";
        continue;
      }

      cell.state = CellState::Unknown;
      if (cell.probability_static_obstacle_votes > 0) {
        cell.reason = "probability_static_unconfirmed";
      } else if (cell.obstacle_cluster_point_count >= min_obstacle_points_per_cell_) {
        cell.reason = "obstacle_cluster_low_cell_height";
      } else if (cell.point_count <= 0) {
        cell.reason = "no_points";
      } else if (!has_stable_ground(cell)) {
        cell.reason = "insufficient_ground";
      } else if (cell.probability_unknown_votes > 0) {
        cell.reason = "probability_unknown";
      } else if (cell.probability_dynamic_or_uncertain_votes > 0) {
        cell.reason = "dynamic_or_uncertain_aux";
      } else {
        cell.reason = "low_confidence";
      }
    }

    std::vector<int> step_cells;
    for (int y = 0; y < grid->height; ++y) {
      for (int x = 0; x < grid->width; ++x) {
        const int idx = grid->index(x, y);
        const auto & cell = grid->cells[static_cast<std::size_t>(idx)];
        if (cell.state != CellState::Free || !has_stable_ground(cell)) {
          continue;
        }
        for (int dy = -1; dy <= 1; ++dy) {
          for (int dx = -1; dx <= 1; ++dx) {
            if ((dx == 0 && dy == 0) || !grid->inside(x + dx, y + dy)) {
              continue;
            }
            const auto & other = grid->cells[static_cast<std::size_t>(grid->index(x + dx, y + dy))];
            if (!has_stable_ground(other)) {
              continue;
            }
            if (std::abs(static_cast<double>(other.ground_h) - cell.ground_h) > max_step_height_) {
              step_cells.push_back(idx);
              dx = 2;
              dy = 2;
            }
          }
        }
      }
    }
    for (const int idx : step_cells) {
      auto & cell = grid->cells[static_cast<std::size_t>(idx)];
      cell.state = CellState::Occupied;
      cell.reason = "step_height_diff";
    }
  }

  std::size_t remove_sparse_occupied_cells(Grid * grid) const
  {
    if (occupied_neighbor_radius_ <= 0 && occupied_min_neighbors_ <= 0) {
      return 0;
    }

    std::vector<bool> keep(grid->cells.size(), false);
    for (int y = 0; y < grid->height; ++y) {
      for (int x = 0; x < grid->width; ++x) {
        const int idx = grid->index(x, y);
        const auto & cell = grid->cells[static_cast<std::size_t>(idx)];
        if (cell.state != CellState::Occupied) {
          continue;
        }
        int neighbors = 0;
        for (int dy = -occupied_neighbor_radius_; dy <= occupied_neighbor_radius_; ++dy) {
          for (int dx = -occupied_neighbor_radius_; dx <= occupied_neighbor_radius_; ++dx) {
            if ((dx == 0 && dy == 0) || !grid->inside(x + dx, y + dy)) {
              continue;
            }
            if (grid->cells[static_cast<std::size_t>(grid->index(x + dx, y + dy))].state ==
              CellState::Occupied)
            {
              ++neighbors;
            }
          }
        }
        keep[static_cast<std::size_t>(idx)] =
          neighbors >= occupied_min_neighbors_ || cell.probability_static_obstacle_votes > 0;
      }
    }

    std::size_t removed = 0;
    for (std::size_t i = 0; i < grid->cells.size(); ++i) {
      if (grid->cells[i].state == CellState::Occupied && !keep[i]) {
        grid->cells[i].state = CellState::Unknown;
        grid->cells[i].reason = "sparse_obstacle_to_unknown";
        ++removed;
      }
    }
    return removed;
  }

  std::size_t remove_small_occupied_components(Grid * grid) const
  {
    if (occupied_min_component_cells_ <= 1) {
      return 0;
    }

    std::vector<unsigned char> visited(grid->cells.size(), 0);
    std::vector<int> stack;
    std::vector<int> component;
    std::size_t removed = 0;
    for (int start_y = 0; start_y < grid->height; ++start_y) {
      for (int start_x = 0; start_x < grid->width; ++start_x) {
        const int start = grid->index(start_x, start_y);
        if (visited[static_cast<std::size_t>(start)] ||
          grid->cells[static_cast<std::size_t>(start)].state != CellState::Occupied)
        {
          continue;
        }

        stack.clear();
        component.clear();
        int min_x = start_x;
        int max_x = start_x;
        int min_y = start_y;
        int max_y = start_y;
        bool has_probability_obstacle = false;
        stack.push_back(start);
        visited[static_cast<std::size_t>(start)] = 1;
        while (!stack.empty()) {
          const int idx = stack.back();
          stack.pop_back();
          component.push_back(idx);
          const int x = idx % grid->width;
          const int y = idx / grid->width;
          min_x = std::min(min_x, x);
          max_x = std::max(max_x, x);
          min_y = std::min(min_y, y);
          max_y = std::max(max_y, y);
          has_probability_obstacle =
            has_probability_obstacle || grid->cells[static_cast<std::size_t>(idx)].probability_static_obstacle_votes > 0;
          for (int dy = -1; dy <= 1; ++dy) {
            for (int dx = -1; dx <= 1; ++dx) {
              if ((dx == 0 && dy == 0) || !grid->inside(x + dx, y + dy)) {
                continue;
              }
              const int next = grid->index(x + dx, y + dy);
              if (!visited[static_cast<std::size_t>(next)] &&
                grid->cells[static_cast<std::size_t>(next)].state == CellState::Occupied)
              {
                visited[static_cast<std::size_t>(next)] = 1;
                stack.push_back(next);
              }
            }
          }
        }

        const double span_x = (max_x - min_x + 1) * grid->resolution;
        const double span_y = (max_y - min_y + 1) * grid->resolution;
        const double component_length = std::max(span_x, span_y);
        const bool enough_cells = static_cast<int>(component.size()) >= occupied_min_component_cells_;
        const bool long_enough = component_length >= occupied_min_component_length_;
        if (!enough_cells && !long_enough && !has_probability_obstacle) {
          for (const int idx : component) {
            grid->cells[static_cast<std::size_t>(idx)].state = CellState::Unknown;
            grid->cells[static_cast<std::size_t>(idx)].reason = "small_obstacle_component_to_unknown";
          }
          removed += component.size();
        }
      }
    }
    return removed;
  }

  bool is_ground_cluster_candidate(const CellData & cell) const
  {
    return cell.state == CellState::Free && has_stable_ground(cell) && std::isfinite(cell.ground_h);
  }

  GroundClusterStats filter_ground_components(Grid * grid) const
  {
    GroundClusterStats stats;
    if (!enable_ground_cluster_filter_) {
      for (auto & cell : grid->cells) {
        if (is_ground_cluster_candidate(cell)) {
          cell.ground_cluster_trusted = true;
          ++stats.candidate_cells;
          ++stats.trusted_cells;
        }
      }
      return stats;
    }

    std::vector<unsigned char> visited(grid->cells.size(), 0);
    std::vector<unsigned char> keep(grid->cells.size(), 0);
    std::vector<int> stack;
    std::vector<int> component;
    std::vector<int> largest_component;
    const bool use_diagonal = ground_cluster_connectivity_ == 8;

    for (int start_y = 0; start_y < grid->height; ++start_y) {
      for (int start_x = 0; start_x < grid->width; ++start_x) {
        const int start = grid->index(start_x, start_y);
        if (visited[static_cast<std::size_t>(start)] ||
          !is_ground_cluster_candidate(grid->cells[static_cast<std::size_t>(start)]))
        {
          continue;
        }

        stack.clear();
        component.clear();
        stack.push_back(start);
        visited[static_cast<std::size_t>(start)] = 1;
        while (!stack.empty()) {
          const int idx = stack.back();
          stack.pop_back();
          component.push_back(idx);
          const int x = idx % grid->width;
          const int y = idx / grid->width;
          const auto & cell = grid->cells[static_cast<std::size_t>(idx)];
          for (int dy = -1; dy <= 1; ++dy) {
            for (int dx = -1; dx <= 1; ++dx) {
              if (dx == 0 && dy == 0) {
                continue;
              }
              if (!use_diagonal && std::abs(dx) + std::abs(dy) != 1) {
                continue;
              }
              if (!grid->inside(x + dx, y + dy)) {
                continue;
              }
              const int next = grid->index(x + dx, y + dy);
              if (visited[static_cast<std::size_t>(next)] ||
                !is_ground_cluster_candidate(grid->cells[static_cast<std::size_t>(next)]))
              {
                continue;
              }
              const auto & other = grid->cells[static_cast<std::size_t>(next)];
              if (std::abs(static_cast<double>(other.ground_h) - cell.ground_h) > ground_cluster_max_height_diff_) {
                continue;
              }
              visited[static_cast<std::size_t>(next)] = 1;
              stack.push_back(next);
            }
          }
        }

        ++stats.components;
        stats.candidate_cells += component.size();
        if (component.size() > largest_component.size()) {
          largest_component = component;
        }

        const double component_area = component.size() * grid->resolution * grid->resolution;
        const bool enough_cells = static_cast<int>(component.size()) >= ground_cluster_min_cells_;
        const bool enough_area = component_area >= ground_cluster_min_area_m2_;
        if (enough_cells && enough_area) {
          for (const int idx : component) {
            keep[static_cast<std::size_t>(idx)] = 1;
          }
        }
      }
    }

    stats.largest_component_cells = largest_component.size();
    if (keep_largest_ground_cluster_) {
      for (const int idx : largest_component) {
        keep[static_cast<std::size_t>(idx)] = 1;
      }
    }

    for (std::size_t i = 0; i < grid->cells.size(); ++i) {
      auto & cell = grid->cells[i];
      if (cell.state != CellState::Free) {
        continue;
      }
      if (keep[i]) {
        cell.ground_cluster_trusted = true;
        ++stats.trusted_cells;
      } else {
        // 地面层缺少可靠连通证据时，只把 free 保守降为 unknown，不删除点云。
        cell.state = CellState::Unknown;
        cell.reason = "ground_cluster_to_unknown";
        ++stats.demoted_to_unknown;
      }
    }

    return stats;
  }

  bool can_prefer_ground_as_free(const CellData & cell) const
  {
    return cell.state == CellState::Unknown &&
           has_stable_ground(cell) &&
           cell.point_count > 0 &&
           std::isfinite(cell.max_height) &&
           cell.max_height <= ground_unknown_max_height_;
  }

  std::size_t promote_ground_unknown_to_free(Grid * grid) const
  {
    if (!prefer_ground_over_unknown_) {
      return 0;
    }

    std::size_t promoted = 0;
    for (auto & cell : grid->cells) {
      if (!can_prefer_ground_as_free(cell)) {
        continue;
      }
      cell.state = CellState::Free;
      cell.reason = "stable_ground_preferred_over_unknown";
      ++promoted;
    }
    return promoted;
  }

  int nearest_free_seed(const Grid & grid, int seed_x, int seed_y) const
  {
    if (!grid.inside(seed_x, seed_y)) {
      return -1;
    }
    const int max_radius = std::max(0, static_cast<int>(std::ceil(free_seed_search_radius_m_ / grid.resolution)));
    for (int radius = 0; radius <= max_radius; ++radius) {
      for (int dy = -radius; dy <= radius; ++dy) {
        for (int dx = -radius; dx <= radius; ++dx) {
          if (std::max(std::abs(dx), std::abs(dy)) != radius) {
            continue;
          }
          const int x = seed_x + dx;
          const int y = seed_y + dy;
          if (!grid.inside(x, y)) {
            continue;
          }
          const int idx = grid.index(x, y);
          if (grid.cells[static_cast<std::size_t>(idx)].state == CellState::Free) {
            return idx;
          }
        }
      }
    }
    return -1;
  }

  std::size_t enforce_free_connectivity(Grid * grid, const std::vector<PoseRecord> & poses) const
  {
    if (!enable_free_connectivity_check_) {
      return 0;
    }

    double seed_x = free_seed_x_;
    double seed_y = free_seed_y_;
    if ((!std::isfinite(seed_x) || !std::isfinite(seed_y)) && use_first_pose_as_free_seed_ && !poses.empty()) {
      seed_x = pose_map_x(poses.front());
      seed_y = pose_map_y(poses.front());
    }
    if (!std::isfinite(seed_x) || !std::isfinite(seed_y)) {
      RCLCPP_WARN(get_logger(), "Free connectivity check skipped: no finite free seed.");
      return 0;
    }

    const int seed_cell_x = static_cast<int>(std::floor((seed_x - grid->origin_x) / grid->resolution));
    const int seed_cell_y = static_cast<int>(std::floor((seed_y - grid->origin_y) / grid->resolution));
    const int seed_idx = nearest_free_seed(*grid, seed_cell_x, seed_cell_y);
    if (seed_idx < 0) {
      RCLCPP_WARN(get_logger(), "Free connectivity check skipped: no free seed cell near configured seed.");
      return 0;
    }

    std::vector<unsigned char> visited(grid->cells.size(), 0);
    std::queue<int> queue;
    visited[static_cast<std::size_t>(seed_idx)] = 1;
    queue.push(seed_idx);
    while (!queue.empty()) {
      const int idx = queue.front();
      queue.pop();
      const int x = idx % grid->width;
      const int y = idx / grid->width;
      for (int dy = -1; dy <= 1; ++dy) {
        for (int dx = -1; dx <= 1; ++dx) {
          if ((dx == 0 && dy == 0) || !grid->inside(x + dx, y + dy)) {
            continue;
          }
          const int next = grid->index(x + dx, y + dy);
          if (visited[static_cast<std::size_t>(next)] ||
            grid->cells[static_cast<std::size_t>(next)].state != CellState::Free)
          {
            continue;
          }
          visited[static_cast<std::size_t>(next)] = 1;
          queue.push(next);
        }
      }
    }

    std::size_t changed = 0;
    for (std::size_t i = 0; i < grid->cells.size(); ++i) {
      if (grid->cells[i].state == CellState::Free && !visited[i]) {
        grid->cells[i].state = CellState::Unknown;
        grid->cells[i].reason = "disconnected_free_island";
        ++changed;
      }
    }
    return changed;
  }

  std::size_t fill_small_unknown_holes(Grid * grid) const
  {
    if (!enable_unknown_hole_filling_ || max_unknown_hole_cells_ <= 0) {
      return 0;
    }

    std::vector<unsigned char> visited(grid->cells.size(), 0);
    std::vector<int> stack;
    std::vector<int> component;
    std::size_t filled = 0;
    for (int start_y = 0; start_y < grid->height; ++start_y) {
      for (int start_x = 0; start_x < grid->width; ++start_x) {
        const int start = grid->index(start_x, start_y);
        if (visited[static_cast<std::size_t>(start)] ||
          grid->cells[static_cast<std::size_t>(start)].state != CellState::Unknown)
        {
          continue;
        }

        stack.clear();
        component.clear();
        bool touches_boundary = false;
        bool surrounded_by_free = true;
        bool has_obstacle_evidence = false;
        bool has_ground_cluster_reject = false;
        stack.push_back(start);
        visited[static_cast<std::size_t>(start)] = 1;
        while (!stack.empty()) {
          const int idx = stack.back();
          stack.pop_back();
          component.push_back(idx);
          const int x = idx % grid->width;
          const int y = idx / grid->width;
          touches_boundary = touches_boundary || x == 0 || y == 0 || x == grid->width - 1 || y == grid->height - 1;
          const auto & cell = grid->cells[static_cast<std::size_t>(idx)];
          has_obstacle_evidence = has_obstacle_evidence || cell.obstacle_candidate_count > 0 ||
            cell.probability_static_obstacle_votes > 0;
          has_ground_cluster_reject = has_ground_cluster_reject || cell.reason == "ground_cluster_to_unknown";

          for (int dy = -1; dy <= 1; ++dy) {
            for (int dx = -1; dx <= 1; ++dx) {
              if ((dx == 0 && dy == 0) || !grid->inside(x + dx, y + dy)) {
                continue;
              }
              const int next = grid->index(x + dx, y + dy);
              const auto & next_cell = grid->cells[static_cast<std::size_t>(next)];
              if (next_cell.state == CellState::Unknown) {
                if (!visited[static_cast<std::size_t>(next)]) {
                  visited[static_cast<std::size_t>(next)] = 1;
                  stack.push_back(next);
                }
              } else if (next_cell.state != CellState::Free) {
                surrounded_by_free = false;
              }
            }
          }
        }

        if (!touches_boundary && surrounded_by_free && !has_obstacle_evidence && !has_ground_cluster_reject &&
          static_cast<int>(component.size()) <= max_unknown_hole_cells_)
        {
          for (const int idx : component) {
            grid->cells[static_cast<std::size_t>(idx)].state = CellState::Free;
            grid->cells[static_cast<std::size_t>(idx)].reason = "small_unknown_hole_filled";
          }
          filled += component.size();
        }
      }
    }
    return filled;
  }

  std::vector<unsigned char> state_pixels(const Grid & grid, const double inflate_radius_m) const
  {
    std::vector<bool> occupied(grid.cells.size(), false);
    for (std::size_t i = 0; i < grid.cells.size(); ++i) {
      occupied[i] = grid.cells[i].state == CellState::Occupied;
    }

    const int radius = std::max(0, static_cast<int>(std::ceil(inflate_radius_m / grid.resolution)));
    if (radius > 0) {
      std::vector<bool> inflated = occupied;
      for (int y = 0; y < grid.height; ++y) {
        for (int x = 0; x < grid.width; ++x) {
          if (!occupied[static_cast<std::size_t>(grid.index(x, y))]) {
            continue;
          }
          for (int dy = -radius; dy <= radius; ++dy) {
            for (int dx = -radius; dx <= radius; ++dx) {
              if (dx * dx + dy * dy <= radius * radius && grid.inside(x + dx, y + dy)) {
                inflated[static_cast<std::size_t>(grid.index(x + dx, y + dy))] = true;
              }
            }
          }
        }
      }
      occupied.swap(inflated);
    }

    const auto unknown_pixel = static_cast<unsigned char>(unknown_background_ ? nav2_unknown_gray_ : 254);
    std::vector<unsigned char> pixels(grid.cells.size(), unknown_pixel);
    for (std::size_t i = 0; i < grid.cells.size(); ++i) {
      if (occupied[i]) {
        pixels[i] = 0;
      } else if (grid.cells[i].state == CellState::Free) {
        pixels[i] = 254;
      } else {
        pixels[i] = unknown_pixel;
      }
    }
    return pixels;
  }

  std::vector<unsigned char> elevation_pixels(const Grid & grid) const
  {
    std::vector<unsigned char> pixels(grid.cells.size(), 0);
    const double norm = std::max(height_crop_max_, 1e-3);
    for (std::size_t i = 0; i < grid.cells.size(); ++i) {
      const auto & cell = grid.cells[i];
      if (cell.point_count <= 0 || !std::isfinite(cell.height_median)) {
        continue;
      }
      const double value = std::clamp(static_cast<double>(cell.height_median) / norm, 0.0, 1.0);
      pixels[i] = static_cast<unsigned char>(std::clamp(std::round(32.0 + value * 223.0), 0.0, 255.0));
    }
    return pixels;
  }

  std::vector<unsigned char> costmap_pixels(const Grid & grid) const
  {
    std::vector<int> cost(grid.cells.size(), 0);
    for (std::size_t i = 0; i < grid.cells.size(); ++i) {
      if (grid.cells[i].state == CellState::Unknown && unknown_background_) {
        cost[i] = -1;
      }
    }

    const int radius = std::max(0, static_cast<int>(std::ceil(costmap_inflation_radius_m_ / grid.resolution)));
    for (int y = 0; y < grid.height; ++y) {
      for (int x = 0; x < grid.width; ++x) {
        if (grid.cells[static_cast<std::size_t>(grid.index(x, y))].state != CellState::Occupied) {
          continue;
        }
        for (int dy = -radius; dy <= radius; ++dy) {
          for (int dx = -radius; dx <= radius; ++dx) {
            if (!grid.inside(x + dx, y + dy)) {
              continue;
            }
            const double dist = std::sqrt(dx * dx + dy * dy) * grid.resolution;
            if (dist > costmap_inflation_radius_m_) {
              continue;
            }
            const int value = radius == 0 ? 100 :
              static_cast<int>(std::round(100.0 * (1.0 - dist / std::max(costmap_inflation_radius_m_, 1e-6))));
            const int nidx = grid.index(x + dx, y + dy);
            cost[static_cast<std::size_t>(nidx)] =
              std::max(cost[static_cast<std::size_t>(nidx)], std::max(value, 1));
          }
        }
      }
    }

    std::vector<unsigned char> pixels(grid.cells.size(), 254);
    for (std::size_t i = 0; i < cost.size(); ++i) {
      if (cost[i] < 0) {
        pixels[i] = 205;
      } else {
        pixels[i] = static_cast<unsigned char>(std::clamp(254 - std::round(cost[i] * 2.54), 0.0, 254.0));
      }
    }
    return pixels;
  }

  void write_elevation_csv(const std::filesystem::path & path, const Grid & grid) const
  {
    ensure_parent_dir(path);
    std::ofstream out(path);
    if (!out) {
      throw std::runtime_error("failed to open elevation CSV: " + path.string());
    }
    out << std::fixed << std::setprecision(6);
    out <<
      "ix,iy,map_x,map_y" <<
      ",state,reason,ground_h,point_count,ground_point_count,ground_cluster_trusted,obstacle_candidate_count,"
      "obstacle_cluster_point_count,prob_static_obstacle_votes,prob_dynamic_or_uncertain_votes,"
      "prob_unknown_votes,prob_unknown_ratio,min_height,max_height,mean_height,height_p10,"
      "height_median,height_p90,obstacle_z_min\n";

    for (int y = 0; y < grid.height; ++y) {
      for (int x = 0; x < grid.width; ++x) {
        const int idx = grid.index(x, y);
        const auto & cell = grid.cells[static_cast<std::size_t>(idx)];
        if (cell.point_count <= 0 && cell.state == CellState::Unknown) {
          continue;
        }
        const double wx = grid.origin_x + (x + 0.5) * grid.resolution;
        const double wy = grid.origin_y + (y + 0.5) * grid.resolution;
        out << x << ',' << y << ',' << wx << ',' << wy << ','
            << cell_state_name(cell.state) << ',' << cell.reason << ','
            << cell.ground_h << ',' << cell.point_count << ',' << cell.ground_point_count << ','
            << cell.ground_cluster_trusted << ',' << cell.obstacle_candidate_count << ','
            << cell.obstacle_cluster_point_count << ','
            << cell.probability_static_obstacle_votes << ',' << cell.probability_dynamic_or_uncertain_votes << ','
            << cell.probability_unknown_votes << ',' << average_unknown_ratio(cell) << ','
            << cell.min_height << ',' << cell.max_height << ',' << cell.mean_height << ','
            << cell.height_p10 << ',' << cell.height_median << ',' << cell.height_p90 << ','
            << cell.obstacle_z_min << '\n';
      }
    }
  }

  void write_pcd_cloud(const std::filesystem::path & path, const Cloud & cloud) const
  {
    if (path.empty()) {
      return;
    }
    ensure_parent_dir(path);
    pcl::PCDWriter writer;
    if (writer.write<Point>(path.string(), cloud, binary_output_) != 0) {
      throw std::runtime_error("failed to write cropped elevation PCD: " + path.string());
    }
  }

  void build()
  {
    const auto session_dir = std::filesystem::path(session_dir_);
    const auto poses_path = resolve_poses_path(session_dir, poses_file_);
    const auto input_pcd_path = input_pcd_.empty() ? std::filesystem::path{} :
      resolve_output_path(session_dir, input_pcd_);
    const auto probability_csv_path = input_probability_csv_.empty() ? std::filesystem::path{} :
      resolve_output_path(session_dir, input_probability_csv_);
    const auto cropped_pcd_path = output_cropped_pcd_.empty() ? std::filesystem::path{} :
      resolve_output_path(session_dir, output_cropped_pcd_);

    std::vector<PoseRecord> poses;
    if (std::filesystem::exists(poses_path)) {
      poses = load_poses(poses_path);
    }

    BuildStats stats;
    Cloud map_cloud;
    if (!input_pcd_path.empty()) {
      RCLCPP_INFO(get_logger(), "Building elevation map from input PCD: %s", input_pcd_path.string().c_str());
      map_cloud = load_input_pcd(input_pcd_path, &stats);
    } else {
      if (poses.empty()) {
        throw std::runtime_error("poses file has no keyframe records: " + poses_path.string());
      }
      RCLCPP_INFO(
        get_logger(), "Building elevation map from %zu keyframes in %s",
        poses.size(), poses_path.parent_path().string().c_str());
      map_cloud = load_keyframe_map(poses, &stats);
    }

    if (map_cloud.empty()) {
      throw std::runtime_error("no points available for elevation map");
    }

    const GroundPlane global_ground = estimate_global_ground(map_cloud, &stats);
    RCLCPP_INFO(
      get_logger(),
      "Global ground on %s axis: %.3f source=%s samples=%zu ransac_inliers=%zu ratio=%.3f residual=%.3f",
      up_axis_name_.c_str(), global_ground.representative_up, global_ground.source.c_str(),
      stats.floor_samples, stats.floor_ransac_inliers, global_ground.inlier_ratio, global_ground.mean_abs_residual);

    const GroundMap ground_map = build_ground_map(map_cloud, global_ground, &stats);
    RCLCPP_INFO(
      get_logger(), "Local ground map: resolution=%.3f cells=%zu seed_points=%zu",
      ground_map.resolution, ground_map.cells.size(), stats.ground_seed_points);

    Cloud cropped_raw = crop_and_split_points(
      map_cloud, ground_map, global_ground, nullptr, nullptr, nullptr);
    if (cropped_raw.empty()) {
      throw std::runtime_error("height crop removed all points; loosen height_crop_min/max");
    }

    const std::size_t cropped_before_outlier_filter = cropped_raw.size();
    Cloud filtered_cropped = apply_mild_outlier_filter(cropped_raw, &stats);
    if (filtered_cropped.empty()) {
      throw std::runtime_error("outlier filters removed all cropped points; loosen outlier filter parameters");
    }

    Cloud obstacle_candidates;
    std::vector<float> obstacle_candidate_heights;
    Cloud cropped = crop_and_split_points(
      filtered_cropped, ground_map, global_ground, &obstacle_candidates, &obstacle_candidate_heights, &stats);
    if (cropped.empty()) {
      throw std::runtime_error("filtered height crop has no points; loosen height/outlier filter parameters");
    }
    write_pcd_cloud(cropped_pcd_path, cropped);

    std::vector<float> cluster_candidate_heights;
    Cloud cluster_candidates = make_cluster_candidate_cloud(
      obstacle_candidates, ground_map, global_ground, &cluster_candidate_heights);
    std::vector<ClusterInfo> clusters;
    const auto cluster_by_point = cluster_obstacle_candidates(
      cluster_candidates, cluster_candidate_heights, &clusters, &stats);
    const auto kept_clusters = std::count_if(
      clusters.begin(), clusters.end(), [](const ClusterInfo & cluster) { return cluster.kept; });
    RCLCPP_INFO(
      get_logger(),
      "Height crop raw=%zu filtered=%zu, sor_removed=%zu, radius_removed=%zu, ground_points=%zu, "
      "obstacle_candidates=%zu, cluster_input=%zu, obstacle_clusters=%zu kept=%zu",
      cropped_before_outlier_filter, stats.cropped_points, stats.sor_outlier_removed,
      stats.radius_outlier_removed, stats.ground_points, stats.obstacle_candidate_points,
      cluster_candidates.size(), clusters.size(),
      static_cast<std::size_t>(kept_clusters));

    Grid grid = make_grid(cropped);
    std::unordered_map<int, std::vector<float>> height_samples;
    fill_grid(
      &grid, cropped, cluster_candidates, cluster_candidate_heights, cluster_by_point, clusters,
      ground_map, global_ground, &height_samples);

    apply_probability_csv(&grid, ground_map, global_ground, probability_csv_path, &stats);
    if (stats.probability_rows > 0) {
      RCLCPP_INFO(
        get_logger(), "Applied probability CSV: rows=%zu used=%zu path=%s",
        stats.probability_rows, stats.probability_rows_used, probability_csv_path.string().c_str());
    }

    classify_cells(&grid);
    const std::size_t sparse_removed = remove_sparse_occupied_cells(&grid);
    const std::size_t components_removed = remove_small_occupied_components(&grid);
    const GroundClusterStats ground_cluster_stats = filter_ground_components(&grid);
    const std::size_t ground_unknown_promoted = promote_ground_unknown_to_free(&grid);
    const std::size_t disconnected_free = enforce_free_connectivity(&grid, poses);
    const std::size_t holes_filled = fill_small_unknown_holes(&grid);

    const auto free_cells = std::count_if(
      grid.cells.begin(), grid.cells.end(), [](const CellData & cell) { return cell.state == CellState::Free; });
    const auto occupied_cells = std::count_if(
      grid.cells.begin(), grid.cells.end(), [](const CellData & cell) { return cell.state == CellState::Occupied; });
    const auto unknown_cells = grid.cells.size() - static_cast<std::size_t>(free_cells) -
      static_cast<std::size_t>(occupied_cells);

    RCLCPP_INFO(
      get_logger(),
      "Grid: %dx%d resolution=%.3f origin=(%.3f, %.3f) map_axes=(x=%s*%.1f,y=%s*%.1f,up=%s*%.1f) "
      "free=%zu occupied=%zu unknown=%zu",
      grid.width, grid.height, grid.resolution, grid.origin_x, grid.origin_y,
      axis_name(forward_axis_).c_str(), forward_sign_, axis_name(left_axis_).c_str(), left_sign_,
      axis_name(up_axis_).c_str(), up_sign_,
      static_cast<std::size_t>(free_cells), static_cast<std::size_t>(occupied_cells), unknown_cells);
    RCLCPP_INFO(
      get_logger(),
      "Postprocess: sparse_obstacles_to_unknown=%zu small_components_to_unknown=%zu disconnected_free_to_unknown=%zu "
      "unknown_holes_filled=%zu",
      sparse_removed, components_removed, disconnected_free, holes_filled);
    RCLCPP_INFO(
      get_logger(),
      "Ground connectivity: candidates=%zu components=%zu largest=%zu trusted=%zu demoted_to_unknown=%zu",
      ground_cluster_stats.candidate_cells, ground_cluster_stats.components,
      ground_cluster_stats.largest_component_cells, ground_cluster_stats.trusted_cells,
      ground_cluster_stats.demoted_to_unknown);
    RCLCPP_INFO(
      get_logger(), "Ground preference: unknown_to_free=%zu max_height=%.3f",
      ground_unknown_promoted, ground_unknown_max_height_);

    const auto elevation_csv_path = resolve_output_path(session_dir, output_elevation_csv_);
    const auto elevation_image_path = resolve_output_path(session_dir, output_elevation_image_);
    const auto state_image_path = resolve_output_path(session_dir, output_state_image_);
    const auto static_map_image_path = resolve_output_path(session_dir, output_static_map_image_);
    const auto static_map_yaml_path = resolve_output_path(session_dir, output_static_map_yaml_);
    const auto costmap_image_path = resolve_output_path(session_dir, output_costmap_image_);
    const auto costmap_yaml_path = resolve_output_path(session_dir, output_costmap_yaml_);

    write_elevation_csv(elevation_csv_path, grid);
    write_pgm(elevation_image_path, grid.width, grid.height, elevation_pixels(grid));
    write_pgm(state_image_path, grid.width, grid.height, state_pixels(grid, 0.0));
    write_pgm(static_map_image_path, grid.width, grid.height, state_pixels(grid, static_map_inflate_radius_m_));
    write_nav2_yaml(
      static_map_yaml_path, static_map_image_path, grid, "trinary",
      nav2_occupied_thresh_, nav2_free_thresh_);
    write_pgm(costmap_image_path, grid.width, grid.height, costmap_pixels(grid));
    write_nav2_yaml(
      costmap_yaml_path, costmap_image_path, grid, "scale",
      nav2_occupied_thresh_, nav2_free_thresh_);

    RCLCPP_INFO(get_logger(), "Saved elevation CSV: %s", elevation_csv_path.string().c_str());
    if (!cropped_pcd_path.empty()) {
      RCLCPP_INFO(
        get_logger(), "Saved height-cropped PCD: %s points=%zu",
        cropped_pcd_path.string().c_str(), cropped.size());
    }
    RCLCPP_INFO(get_logger(), "Saved elevation preview: %s", elevation_image_path.string().c_str());
    RCLCPP_INFO(get_logger(), "Saved state debug image: %s", state_image_path.string().c_str());
    RCLCPP_INFO(
      get_logger(), "Saved Nav2 static map: %s and %s",
      static_map_yaml_path.string().c_str(), static_map_image_path.string().c_str());
    RCLCPP_INFO(
      get_logger(), "Saved offline costmap preview: %s and %s",
      costmap_yaml_path.string().c_str(), costmap_image_path.string().c_str());
  }

  std::string session_dir_;
  std::string poses_file_;
  std::string input_pcd_;
  std::string input_probability_csv_;
  std::string output_cropped_pcd_;
  std::string output_elevation_csv_;
  std::string output_elevation_image_;
  std::string output_state_image_;
  std::string output_static_map_image_;
  std::string output_static_map_yaml_;
  std::string output_costmap_image_;
  std::string output_costmap_yaml_;
  bool binary_output_{true};
  bool build_on_start_{true};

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
  std::string forward_axis_name_{"z"};
  std::string left_axis_name_{"x"};
  int up_axis_{1};
  int forward_axis_{2};
  int left_axis_{0};
  double up_sign_{1.0};
  double forward_sign_{1.0};
  double left_sign_{1.0};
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

  double height_crop_min_{-0.20};
  double height_crop_max_{0.60};
  double ground_band_min_{-0.06};
  double ground_band_max_{0.08};
  double obstacle_candidate_min_height_{0.05};
  double obstacle_candidate_max_height_{0.60};
  double obstacle_min_height_{0.15};
  bool enable_statistical_outlier_filter_{true};
  int sor_mean_k_{10};
  double sor_stddev_mul_thresh_{2.0};
  bool enable_radius_outlier_filter_{false};
  double radius_outlier_search_{0.18};
  int radius_outlier_min_neighbors_{3};
  double obstacle_cluster_tolerance_{0.25};
  double obstacle_cluster_leaf_size_{0.08};
  int min_obstacle_cluster_points_{12};
  double min_obstacle_cluster_extent_{0.20};
  int min_obstacle_points_per_cell_{1};
  bool obstacle_cluster_requires_cell_height_{true};

  double map_resolution_{0.05};
  double map_padding_{5.0};
  double min_map_size_x_{20.0};
  double min_map_size_y_{20.0};
  bool unknown_background_{true};
  int nav2_unknown_gray_{127};
  double nav2_occupied_thresh_{0.65};
  double nav2_free_thresh_{0.25};
  int min_ground_points_per_cell_{1};
  int free_max_obstacle_candidate_points_{1};
  bool prefer_ground_over_unknown_{true};
  double ground_unknown_max_height_{0.15};
  bool enable_ground_cluster_filter_{true};
  int ground_cluster_connectivity_{8};
  double ground_cluster_max_height_diff_{0.08};
  int ground_cluster_min_cells_{20};
  double ground_cluster_min_area_m2_{0.10};
  bool keep_largest_ground_cluster_{true};
  double max_step_height_{0.18};
  int occupied_neighbor_radius_{1};
  int occupied_min_neighbors_{1};
  int occupied_min_component_cells_{6};
  double occupied_min_component_length_{0.30};

  bool use_probability_csv_{true};
  double probability_obstacle_threshold_{0.65};
  double probability_stability_threshold_{0.55};
  double probability_unknown_ratio_threshold_{0.60};
  int min_probability_obstacle_votes_{1};
  bool probability_obstacle_requires_geometry_{true};

  bool enable_free_connectivity_check_{false};
  bool use_first_pose_as_free_seed_{true};
  double free_seed_x_{std::numeric_limits<double>::quiet_NaN()};
  double free_seed_y_{std::numeric_limits<double>::quiet_NaN()};
  double free_seed_search_radius_m_{2.0};
  bool enable_unknown_hole_filling_{true};
  int max_unknown_hole_cells_{20};

  double static_map_inflate_radius_m_{0.0};
  double costmap_inflation_radius_m_{0.30};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<ElevationMapBuilderNode>();
  } catch (const std::exception & e) {
    RCLCPP_ERROR(rclcpp::get_logger("elevation_map_builder_node"), "Elevation map build failed: %s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
