#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <Eigen/Geometry>

#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp/rclcpp.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace
{
using Point = pcl::PointXYZ;
using Cloud = pcl::PointCloud<Point>;
using CellId = std::uint64_t;

constexpr double kPi = 3.14159265358979323846;

struct PoseRecord
{
  std::uint32_t id{0};
  double stamp{0.0};
  std::filesystem::path pcd_path;
  Eigen::Vector3d translation{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond rotation{Eigen::Quaterniond::Identity()};
};

struct Endpoint
{
  bool valid{false};
  double range{std::numeric_limits<double>::infinity()};
  int ix{0};
  int iy{0};
  int support{0};
};

struct CandidatePoint
{
  int ix{0};
  int iy{0};
  int bin{0};
  double map_x{0.0};
  double map_y{0.0};
  double up{0.0};
  double relative_height{0.0};
  double range{0.0};
};

struct GroundSeedCell
{
  bool valid{false};
  double height{0.0};
  double prior_error{std::numeric_limits<double>::infinity()};
  int count{0};
};

struct GroundObservation
{
  bool valid{false};
  int ix{0};
  int iy{0};
  int bin{0};
  double range{0.0};
};

enum class CellState
{
  Unknown,
  Free,
  TempObstacle,
  StaticOccupied
};

struct CellStats
{
  double log_odds{0.0};
  std::uint32_t hit_count{0};
  std::uint32_t miss_count{0};
  std::uint32_t first_update_id{0};
  std::uint32_t last_update_id{0};
  std::uint32_t last_hit_id{0};
  std::uint32_t last_free_id{0};
  std::uint32_t temp_hit_count{0};
  std::uint32_t later_free_count{0};
  CellState state{CellState::Unknown};
};

struct BuildStats
{
  std::size_t input_points{0};
  std::size_t pass_through_kept_points{0};
  std::size_t raw_ground_seed_cells{0};
  std::size_t ground_seed_cells{0};
  std::size_t ground_points{0};
  std::size_t obstacle_points{0};
  std::size_t ignored_points{0};
  std::size_t unsupported_obstacle_points{0};
  std::size_t endpoint_candidates{0};
  std::size_t endpoint_rays{0};
  std::size_t ground_free_cells{0};
  std::size_t free_updates{0};
  std::size_t hit_updates{0};
  std::size_t loaded_keyframes{0};
  std::size_t skipped_keyframes{0};
};

struct DenseGrid
{
  int width{0};
  int height{0};
  int min_ix{0};
  int min_iy{0};
  double resolution{0.05};
  double origin_x{0.0};
  double origin_y{0.0};
  std::vector<std::int8_t> occupancy;
  std::vector<unsigned char> pixels;
  std::size_t unknown_cells{0};
  std::size_t free_cells{0};
  std::size_t temp_obstacle_cells{0};
  std::size_t static_occupied_cells{0};
};

std::filesystem::path resolve_path(
  const std::filesystem::path & base_dir,
  const std::filesystem::path & raw_path)
{
  if (raw_path.empty() || raw_path.is_absolute()) {
    return raw_path;
  }
  return base_dir / raw_path;
}

std::filesystem::path resolve_output_path(
  const std::filesystem::path & session_dir,
  const std::string & output_path)
{
  return resolve_path(session_dir, output_path);
}

CellId pack_cell(const int ix, const int iy)
{
  return (static_cast<CellId>(static_cast<std::uint32_t>(ix)) << 32) |
         static_cast<std::uint32_t>(iy);
}

int unpack_x(const CellId id)
{
  return static_cast<std::int32_t>(id >> 32);
}

int unpack_y(const CellId id)
{
  return static_cast<std::int32_t>(id & 0xffffffffU);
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
  throw std::runtime_error("axis name must be x, y or z");
}

double axis_sign(const double sign)
{
  if (std::abs(sign) < 1e-9) {
    throw std::runtime_error("axis sign must be non-zero");
  }
  return sign >= 0.0 ? 1.0 : -1.0;
}

double logit(const double probability)
{
  return std::log(probability / (1.0 - probability));
}

double probability_from_log_odds(const double value)
{
  if (value >= 0.0) {
    const double exp_neg = std::exp(-value);
    return 1.0 / (1.0 + exp_neg);
  }
  const double exp_pos = std::exp(value);
  return exp_pos / (1.0 + exp_pos);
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
    throw std::runtime_error("failed to open map image: " + path.string());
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
  const DenseGrid & grid,
  const double occupied_thresh,
  const double free_thresh)
{
  ensure_parent_dir(yaml_path);
  std::ofstream out(yaml_path);
  if (!out) {
    throw std::runtime_error("failed to open map yaml: " + yaml_path.string());
  }
  out << "image: " << basename_for_yaml(image_path.string()) << "\n";
  out << "mode: trinary\n";
  out << "resolution: " << grid.resolution << "\n";
  out << "origin: [" << grid.origin_x << ", " << grid.origin_y << ", 0.0]\n";
  out << "negate: 0\n";
  out << "occupied_thresh: " << occupied_thresh << "\n";
  out << "free_thresh: " << free_thresh << "\n";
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

    pose.pcd_path = resolve_path(poses_path.parent_path(), pcd_path);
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

Cloud load_cloud(const std::filesystem::path & path)
{
  Cloud cloud;
  if (pcl::io::loadPCDFile<Point>(path.string(), cloud) != 0) {
    throw std::runtime_error("failed to load PCD: " + path.string());
  }
  return cloud;
}

std::string occupancy_value_name(const std::int8_t value)
{
  if (value == 100) {
    return "occupied";
  }
  if (value == 0) {
    return "free";
  }
  return "unknown";
}

std::string state_name(const CellState state)
{
  switch (state) {
    case CellState::Unknown:
      return "UNKNOWN";
    case CellState::Free:
      return "FREE";
    case CellState::TempObstacle:
      return "TEMP_OBSTACLE";
    case CellState::StaticOccupied:
      return "STATIC_OCCUPIED";
  }
  return "UNKNOWN";
}

}  // namespace

class RaycastOccupancyGridNode final : public rclcpp::Node
{
public:
  RaycastOccupancyGridNode()
  : Node("raycast_occupancy_grid_node")
  {
    session_dir_ = declare_parameter<std::string>("session_dir", "mapping_sessions");
    poses_file_ = declare_parameter<std::string>("poses_file", "poses_optimized.txt");
    build_on_start_ = declare_parameter<bool>("build_on_start", true);

    map_frame_ = declare_parameter<std::string>("map_frame", "map");
    map_topic_ = declare_parameter<std::string>("map_topic", "raycast_occupancy_grid");
    output_map_image_ = declare_parameter<std::string>("output_map_image", "raycast_occupancy_grid.pgm");
    output_map_yaml_ = declare_parameter<std::string>("output_map_yaml", "raycast_occupancy_grid.yaml");
    output_debug_csv_ = declare_parameter<std::string>("output_debug_csv", "raycast_occupancy_grid.csv");

    source_forward_axis_ = declare_parameter<std::string>("source_forward_axis", "z");
    source_left_axis_ = declare_parameter<std::string>("source_left_axis", "x");
    source_up_axis_ = declare_parameter<std::string>("source_up_axis", "y");
    source_forward_sign_ = declare_parameter<double>("source_forward_sign", -1.0);
    source_left_sign_ = declare_parameter<double>("source_left_sign", -1.0);
    source_up_sign_ = declare_parameter<double>("source_up_sign", 1.0);

    pass_through_max_height_relative_to_sensor_ =
      declare_parameter<double>("pass_through_max_height_relative_to_sensor", 0.10);
    ground_prior_relative_to_sensor_ = declare_parameter<double>("ground_prior_relative_to_sensor", -0.45);
    ground_seed_tolerance_m_ = declare_parameter<double>("ground_seed_tolerance_m", 0.80);
    ground_search_radius_cells_ = declare_parameter<int>("ground_search_radius_cells", 1);
    ground_seed_support_radius_cells_ = declare_parameter<int>("ground_seed_support_radius_cells", 1);
    ground_seed_min_support_cells_ = declare_parameter<int>("ground_seed_min_support_cells", 5);
    ground_min_height_above_ground_ = declare_parameter<double>("ground_min_height_above_ground", -0.06);
    ground_max_height_above_ground_ = declare_parameter<double>("ground_max_height_above_ground", 0.05);
    obstacle_min_height_above_ground_ = declare_parameter<double>("obstacle_min_height_above_ground", 0.10);
    obstacle_max_height_above_ground_ = declare_parameter<double>("obstacle_max_height_above_ground", 0.65);
    obstacle_neighbor_support_radius_cells_ = declare_parameter<int>("obstacle_neighbor_support_radius_cells", 1);
    min_obstacle_neighbor_points_ = declare_parameter<int>("min_obstacle_neighbor_points", 3);
    enable_ground_free_rays_ = declare_parameter<bool>("enable_ground_free_rays", true);
    enable_ground_cell_free_update_ = declare_parameter<bool>("enable_ground_cell_free_update", true);
    min_point_range_m_ = declare_parameter<double>("min_point_range_m", 0.30);
    max_point_range_m_ = declare_parameter<double>("max_point_range_m", 80.0);
    angle_bin_deg_ = declare_parameter<double>("angle_bin_deg", 0.50);

    map_resolution_ = declare_parameter<double>("map_resolution", 0.05);
    map_padding_m_ = declare_parameter<double>("map_padding_m", 5.0);
    min_map_size_x_m_ = declare_parameter<double>("min_map_size_x_m", 20.0);
    min_map_size_y_m_ = declare_parameter<double>("min_map_size_y_m", 20.0);

    hit_probability_ = declare_parameter<double>("hit_probability", 0.70);
    miss_probability_ = declare_parameter<double>("miss_probability", 0.40);
    min_probability_ = declare_parameter<double>("min_probability", 0.12);
    max_probability_ = declare_parameter<double>("max_probability", 0.97);
    occupied_threshold_log_odds_ = declare_parameter<double>("occupied_threshold_log_odds", 1.0);
    free_threshold_log_odds_ = declare_parameter<double>("free_threshold_log_odds", -1.0);
    nav2_unknown_gray_ = declare_parameter<int>("nav2_unknown_gray", 127);
    min_hit_count_for_occupied_ = declare_parameter<int>("min_hit_count_for_occupied", 2);
    temp_to_static_min_hits_ = declare_parameter<int>("temp_to_static_min_hits", min_hit_count_for_occupied_);
    temp_to_free_min_misses_ = declare_parameter<int>("temp_to_free_min_misses", 1);
    unknown_to_free_min_misses_ = declare_parameter<int>("unknown_to_free_min_misses", 3);
    static_to_unknown_min_misses_ = declare_parameter<int>("static_to_unknown_min_misses", 3);
    static_to_free_min_misses_ = declare_parameter<int>("static_to_free_min_misses", 7);
    output_temp_obstacles_as_occupied_ = declare_parameter<bool>("output_temp_obstacles_as_occupied", false);

    start_keyframe_id_ = declare_parameter<int>("start_keyframe_id", -1);
    end_keyframe_id_ = declare_parameter<int>("end_keyframe_id", -1);
    keyframe_stride_ = declare_parameter<int>("keyframe_stride", 1);

    validate_parameters();

    map_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>(
      map_topic_, rclcpp::QoS(1).reliable().transient_local());

    if (build_on_start_) {
      build();
    }
  }

private:
  void validate_parameters()
  {
    forward_axis_ = axis_index(source_forward_axis_);
    left_axis_ = axis_index(source_left_axis_);
    up_axis_ = axis_index(source_up_axis_);
    if (forward_axis_ == left_axis_ || forward_axis_ == up_axis_ || left_axis_ == up_axis_) {
      throw std::runtime_error("source_forward_axis/source_left_axis/source_up_axis must be distinct");
    }
    forward_sign_ = axis_sign(source_forward_sign_);
    left_sign_ = axis_sign(source_left_sign_);
    up_sign_ = axis_sign(source_up_sign_);

    if (ground_seed_tolerance_m_ <= 0.0 || ground_search_radius_cells_ < 0 ||
      ground_seed_support_radius_cells_ < 0 || ground_seed_min_support_cells_ < 1)
    {
      throw std::runtime_error("ground seed tolerance/radius/support parameters are invalid");
    }
    if (ground_min_height_above_ground_ >= ground_max_height_above_ground_) {
      throw std::runtime_error("ground height band requires min < max");
    }
    if (obstacle_min_height_above_ground_ >= obstacle_max_height_above_ground_) {
      throw std::runtime_error("obstacle height band requires min < max");
    }
    if (ground_max_height_above_ground_ > obstacle_min_height_above_ground_) {
      throw std::runtime_error("ground_max_height_above_ground must not exceed obstacle_min_height_above_ground");
    }
    if (obstacle_neighbor_support_radius_cells_ < 0 || min_obstacle_neighbor_points_ < 1) {
      throw std::runtime_error("obstacle neighbor support parameters are invalid");
    }
    if (min_point_range_m_ < 0.0 || max_point_range_m_ <= min_point_range_m_) {
      throw std::runtime_error("point range requires 0 <= min_point_range_m < max_point_range_m");
    }
    if (angle_bin_deg_ <= 0.0 || angle_bin_deg_ > 30.0) {
      throw std::runtime_error("angle_bin_deg must be in (0, 30]");
    }
    if (map_resolution_ <= 0.0 || map_padding_m_ < 0.0 ||
      min_map_size_x_m_ < 0.0 || min_map_size_y_m_ < 0.0)
    {
      throw std::runtime_error("map resolution/size parameters are invalid");
    }
    if (hit_probability_ <= 0.5 || hit_probability_ >= 1.0 ||
      miss_probability_ <= 0.0 || miss_probability_ >= 0.5)
    {
      throw std::runtime_error("hit_probability must be in (0.5, 1), miss_probability must be in (0, 0.5)");
    }
    if (min_probability_ <= 0.0 || max_probability_ >= 1.0 || min_probability_ >= max_probability_) {
      throw std::runtime_error("min_probability/max_probability require 0 < min < max < 1");
    }
    if (free_threshold_log_odds_ >= occupied_threshold_log_odds_) {
      throw std::runtime_error("log-odds thresholds require free_threshold_log_odds < occupied_threshold_log_odds");
    }
    if (nav2_unknown_gray_ < 1 || nav2_unknown_gray_ > 253) {
      throw std::runtime_error("nav2_unknown_gray must be in [1, 253]");
    }
    if (min_hit_count_for_occupied_ < 1 || temp_to_static_min_hits_ < 1 ||
      temp_to_free_min_misses_ < 1 || unknown_to_free_min_misses_ < 1 ||
      static_to_unknown_min_misses_ < 1 || static_to_free_min_misses_ < static_to_unknown_min_misses_ ||
      keyframe_stride_ < 1)
    {
      throw std::runtime_error("state machine thresholds and keyframe_stride must be positive and ordered");
    }

    hit_log_odds_ = logit(hit_probability_);
    miss_log_odds_ = logit(miss_probability_);
    min_log_odds_ = logit(min_probability_);
    max_log_odds_ = logit(max_probability_);
    angle_bin_rad_ = angle_bin_deg_ * kPi / 180.0;
    angle_bin_count_ = std::max(1, static_cast<int>(std::ceil(2.0 * kPi / angle_bin_rad_)));
  }

  double pose_map_x(const PoseRecord & pose) const
  {
    return forward_sign_ * pose.translation[forward_axis_];
  }

  double pose_map_y(const PoseRecord & pose) const
  {
    return left_sign_ * pose.translation[left_axis_];
  }

  double pose_up(const PoseRecord & pose) const
  {
    return up_sign_ * pose.translation[up_axis_];
  }

  double map_x_value(const Eigen::Vector3d & point) const
  {
    return forward_sign_ * point[forward_axis_];
  }

  double map_y_value(const Eigen::Vector3d & point) const
  {
    return left_sign_ * point[left_axis_];
  }

  double up_value(const Eigen::Vector3d & point) const
  {
    return up_sign_ * point[up_axis_];
  }

  std::pair<int, int> cell_index(const double map_x, const double map_y) const
  {
    return {
      static_cast<int>(std::floor(map_x / map_resolution_)),
      static_cast<int>(std::floor(map_y / map_resolution_))};
  }

  int angle_bin(const double angle) const
  {
    int bin = static_cast<int>(std::floor((angle + kPi) / angle_bin_rad_));
    if (bin < 0) {
      bin = 0;
    }
    if (bin >= angle_bin_count_) {
      bin = angle_bin_count_ - 1;
    }
    return bin;
  }

  void add_free_ray_cells(
    const int x0,
    const int y0,
    const int x1,
    const int y1,
    std::unordered_set<CellId> * free_cells) const
  {
    int x = x0;
    int y = y0;
    const int dx = std::abs(x1 - x0);
    const int dy = std::abs(y1 - y0);
    const int sx = x0 < x1 ? 1 : -1;
    const int sy = y0 < y1 ? 1 : -1;
    int err = dx - dy;

    while (x != x1 || y != y1) {
      const int e2 = 2 * err;
      if (e2 > -dy) {
        err -= dy;
        x += sx;
      }
      if (e2 < dx) {
        err += dx;
        y += sy;
      }
      if (x == x1 && y == y1) {
        break;
      }
      if (x != x0 || y != y0) {
        free_cells->insert(pack_cell(x, y));
      }
    }
  }

  void apply_log_odds_update(
    const CellId cell_id,
    const double delta,
    const bool hit,
    const std::uint32_t pose_id,
    std::unordered_map<CellId, CellStats> * cells) const
  {
    auto & cell = (*cells)[cell_id];
    if (cell.hit_count == 0 && cell.miss_count == 0) {
      cell.first_update_id = pose_id;
    }
    cell.last_update_id = pose_id;
    cell.log_odds = std::clamp(cell.log_odds + delta, min_log_odds_, max_log_odds_);
    if (hit) {
      ++cell.hit_count;
    } else {
      ++cell.miss_count;
    }
    apply_state_transition(&cell, hit, pose_id);
  }

  bool use_pose(const PoseRecord & pose, const std::size_t ordered_index) const
  {
    if (start_keyframe_id_ >= 0 && static_cast<int>(pose.id) < start_keyframe_id_) {
      return false;
    }
    if (end_keyframe_id_ >= 0 && static_cast<int>(pose.id) > end_keyframe_id_) {
      return false;
    }
    return ordered_index % static_cast<std::size_t>(keyframe_stride_) == 0;
  }

  int ground_seed_support_count(
    const int ix,
    const int iy,
    const std::unordered_map<CellId, GroundSeedCell> & ground_seed_cells) const
  {
    int support = 0;
    for (int dy = -ground_seed_support_radius_cells_; dy <= ground_seed_support_radius_cells_; ++dy) {
      for (int dx = -ground_seed_support_radius_cells_; dx <= ground_seed_support_radius_cells_; ++dx) {
        const auto it = ground_seed_cells.find(pack_cell(ix + dx, iy + dy));
        if (it != ground_seed_cells.end() && it->second.valid) {
          ++support;
        }
      }
    }
    return support;
  }

  std::unordered_map<CellId, GroundSeedCell> stable_ground_seed_cells(
    const std::unordered_map<CellId, GroundSeedCell> & ground_seed_cells) const
  {
    std::unordered_map<CellId, GroundSeedCell> stable;
    stable.reserve(ground_seed_cells.size());
    for (const auto & [cell_id, seed] : ground_seed_cells) {
      if (!seed.valid) {
        continue;
      }
      const int ix = unpack_x(cell_id);
      const int iy = unpack_y(cell_id);
      if (ground_seed_support_count(ix, iy, ground_seed_cells) >= ground_seed_min_support_cells_) {
        stable.emplace(cell_id, seed);
      }
    }
    return stable;
  }

  void apply_state_transition(
    CellStats * cell,
    const bool hit,
    const std::uint32_t pose_id) const
  {
    if (hit) {
      cell->last_hit_id = pose_id;
      cell->later_free_count = 0;

      if (cell->state == CellState::Unknown || cell->state == CellState::Free) {
        cell->state = CellState::TempObstacle;
        cell->temp_hit_count = 1;
      } else if (cell->state == CellState::TempObstacle) {
        ++cell->temp_hit_count;
      } else if (cell->state == CellState::StaticOccupied) {
        cell->temp_hit_count = 0;
        return;
      }

      if (cell->state == CellState::TempObstacle &&
        cell->temp_hit_count >= static_cast<std::uint32_t>(temp_to_static_min_hits_) &&
        cell->log_odds >= occupied_threshold_log_odds_)
      {
        cell->state = CellState::StaticOccupied;
        cell->temp_hit_count = 0;
        cell->later_free_count = 0;
      }
      return;
    }

    cell->last_free_id = pose_id;
    if (cell->state == CellState::Unknown) {
      if (cell->miss_count >= static_cast<std::uint32_t>(unknown_to_free_min_misses_) &&
        cell->log_odds <= free_threshold_log_odds_)
      {
        cell->state = CellState::Free;
      }
    } else if (cell->state == CellState::Free) {
      return;
    } else if (cell->state == CellState::TempObstacle) {
      ++cell->later_free_count;
      if (cell->later_free_count >= static_cast<std::uint32_t>(temp_to_free_min_misses_)) {
        cell->state = CellState::Free;
        cell->temp_hit_count = 0;
        cell->later_free_count = 0;
      }
    } else if (cell->state == CellState::StaticOccupied) {
      ++cell->later_free_count;
      if (cell->later_free_count >= static_cast<std::uint32_t>(static_to_free_min_misses_) &&
        cell->log_odds <= free_threshold_log_odds_)
      {
        cell->state = CellState::Free;
        cell->later_free_count = 0;
      } else if (cell->later_free_count >= static_cast<std::uint32_t>(static_to_unknown_min_misses_) &&
        cell->log_odds < occupied_threshold_log_odds_)
      {
        cell->state = CellState::Unknown;
      }
    }
  }

  double estimate_ground_height(
    const int ix,
    const int iy,
    const double ground_prior_up,
    const std::unordered_map<CellId, GroundSeedCell> & ground_seed_cells) const
  {
    double sum = 0.0;
    int count = 0;
    for (int dy = -ground_search_radius_cells_; dy <= ground_search_radius_cells_; ++dy) {
      for (int dx = -ground_search_radius_cells_; dx <= ground_search_radius_cells_; ++dx) {
        const auto it = ground_seed_cells.find(pack_cell(ix + dx, iy + dy));
        if (it == ground_seed_cells.end() || !it->second.valid) {
          continue;
        }
        sum += it->second.height;
        ++count;
      }
    }
    if (count == 0) {
      return ground_prior_up;
    }
    return sum / static_cast<double>(count);
  }

  int obstacle_support_count(
    const int ix,
    const int iy,
    const std::unordered_map<CellId, int> & obstacle_cell_counts) const
  {
    int support = 0;
    for (int dy = -obstacle_neighbor_support_radius_cells_;
      dy <= obstacle_neighbor_support_radius_cells_; ++dy)
    {
      for (int dx = -obstacle_neighbor_support_radius_cells_;
        dx <= obstacle_neighbor_support_radius_cells_; ++dx)
      {
        const auto it = obstacle_cell_counts.find(pack_cell(ix + dx, iy + dy));
        if (it != obstacle_cell_counts.end()) {
          support += it->second;
        }
      }
    }
    return support;
  }

  void integrate_keyframe(
    const PoseRecord & pose,
    BuildStats * stats,
    std::unordered_map<CellId, CellStats> * cells) const
  {
    const Cloud cloud = load_cloud(pose.pcd_path);
    stats->input_points += cloud.size();

    const double origin_x = pose_map_x(pose);
    const double origin_y = pose_map_y(pose);
    const double origin_up = pose_up(pose);
    const auto [origin_ix, origin_iy] = cell_index(origin_x, origin_y);
    const double ground_prior_up = origin_up + ground_prior_relative_to_sensor_;

    std::vector<CandidatePoint> candidates;
    std::unordered_map<CellId, GroundSeedCell> ground_seed_cells;

    // 第一步只做高处直通滤波：保留雷达高度以下和略高于雷达的点，用于后续地面/障碍分类。
    for (const auto & point : cloud.points) {
      if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
        continue;
      }

      const Eigen::Vector3d local_point{point.x, point.y, point.z};
      const Eigen::Vector3d world_point = pose.rotation * local_point + pose.translation;
      const double relative_height = up_value(world_point) - origin_up;
      if (relative_height > pass_through_max_height_relative_to_sensor_) {
        continue;
      }
      ++stats->pass_through_kept_points;

      const double map_x = map_x_value(world_point);
      const double map_y = map_y_value(world_point);
      const double dx = map_x - origin_x;
      const double dy = map_y - origin_y;
      const double range = std::hypot(dx, dy);
      if (range < min_point_range_m_ || range > max_point_range_m_) {
        continue;
      }

      const auto [ix, iy] = cell_index(map_x, map_y);
      candidates.push_back(CandidatePoint{
        ix,
        iy,
        angle_bin(std::atan2(dy, dx)),
        map_x,
        map_y,
        up_value(world_point),
        relative_height,
        range});

      const double prior_error = std::abs(relative_height - ground_prior_relative_to_sensor_);
      if (prior_error <= ground_seed_tolerance_m_) {
        auto & seed = ground_seed_cells[pack_cell(ix, iy)];
        ++seed.count;
        if (!seed.valid || prior_error < seed.prior_error) {
          seed.valid = true;
          seed.height = up_value(world_point);
          seed.prior_error = prior_error;
        }
      }
    }
    stats->raw_ground_seed_cells += ground_seed_cells.size();
    const auto stable_seeds = stable_ground_seed_cells(ground_seed_cells);
    stats->ground_seed_cells += stable_seeds.size();

    std::vector<CandidatePoint> obstacle_candidates;
    std::unordered_map<CellId, int> obstacle_cell_counts;
    std::unordered_map<CellId, GroundObservation> ground_observations;

    // 第二步用雷达下方地面先验和邻域 seed 估计 h_ground(x, y)，再分成 ground / obstacle / ignore。
    for (const auto & candidate : candidates) {
      const double ground_height =
        estimate_ground_height(candidate.ix, candidate.iy, ground_prior_up, stable_seeds);
      const double height_above_ground = candidate.up - ground_height;

      if (height_above_ground >= ground_min_height_above_ground_ &&
        height_above_ground <= ground_max_height_above_ground_)
      {
        ++stats->ground_points;
        const CellId cell_id = pack_cell(candidate.ix, candidate.iy);
        auto & observation = ground_observations[cell_id];
        if (!observation.valid || candidate.range < observation.range) {
          observation.valid = true;
          observation.ix = candidate.ix;
          observation.iy = candidate.iy;
          observation.bin = candidate.bin;
          observation.range = candidate.range;
        }
      } else if (height_above_ground >= obstacle_min_height_above_ground_ &&
        height_above_ground <= obstacle_max_height_above_ground_)
      {
        ++stats->obstacle_points;
        obstacle_candidates.push_back(candidate);
        ++obstacle_cell_counts[pack_cell(candidate.ix, candidate.iy)];
      } else {
        ++stats->ignored_points;
      }
    }

    std::vector<Endpoint> endpoints(static_cast<std::size_t>(angle_bin_count_));
    std::unordered_set<CellId> supported_obstacle_cells;

    // 第三步只让有邻域支持的 obstacle 参与最近端点选择，单点噪声和更远层不写 hit。
    for (const auto & candidate : obstacle_candidates) {
      const int support = obstacle_support_count(candidate.ix, candidate.iy, obstacle_cell_counts);
      if (support < min_obstacle_neighbor_points_) {
        ++stats->unsupported_obstacle_points;
        continue;
      }

      supported_obstacle_cells.insert(pack_cell(candidate.ix, candidate.iy));
      ++stats->endpoint_candidates;
      Endpoint & endpoint = endpoints[static_cast<std::size_t>(candidate.bin)];
      if (!endpoint.valid || candidate.range < endpoint.range) {
        endpoint.valid = true;
        endpoint.range = candidate.range;
        endpoint.ix = candidate.ix;
        endpoint.iy = candidate.iy;
        endpoint.support = support;
      }
    }

    std::unordered_set<CellId> free_cells;
    std::unordered_set<CellId> hit_cells;

    for (const auto & endpoint : endpoints) {
      if (!endpoint.valid) {
        continue;
      }
      hit_cells.insert(pack_cell(endpoint.ix, endpoint.iy));
      add_free_ray_cells(origin_ix, origin_iy, endpoint.ix, endpoint.iy, &free_cells);
    }

    // 第四步把 ground 作为 free 证据补充；如果同 cell 或同方向前方已有 obstacle，则 obstacle 优先。
    for (const auto & [cell_id, observation] : ground_observations) {
      if (!observation.valid || supported_obstacle_cells.find(cell_id) != supported_obstacle_cells.end()) {
        continue;
      }
      const Endpoint & blocking_endpoint = endpoints[static_cast<std::size_t>(observation.bin)];
      if (blocking_endpoint.valid && blocking_endpoint.range <= observation.range + map_resolution_ * 0.5) {
        continue;
      }

      const auto before = free_cells.size();
      if (enable_ground_free_rays_) {
        add_free_ray_cells(origin_ix, origin_iy, observation.ix, observation.iy, &free_cells);
      }
      if (enable_ground_cell_free_update_) {
        free_cells.insert(cell_id);
      }
      if (free_cells.size() > before) {
        ++stats->ground_free_cells;
      }
    }

    // 同一帧内先收集全部射线，再让 endpoint 的 occupied 证据优先于 free 证据。
    for (const CellId cell_id : free_cells) {
      if (hit_cells.find(cell_id) != hit_cells.end()) {
        continue;
      }
      apply_log_odds_update(cell_id, miss_log_odds_, false, pose.id, cells);
      ++stats->free_updates;
    }
    for (const CellId cell_id : hit_cells) {
      apply_log_odds_update(cell_id, hit_log_odds_, true, pose.id, cells);
      ++stats->hit_updates;
    }

    stats->endpoint_rays += hit_cells.size();
  }

  std::int8_t occupancy_from_state(const CellStats & stats) const
  {
    if (stats.state == CellState::StaticOccupied) {
      return 100;
    }
    if (stats.state == CellState::TempObstacle) {
      return output_temp_obstacles_as_occupied_ &&
             stats.log_odds >= occupied_threshold_log_odds_ ? 100 : -1;
    }
    if (stats.state == CellState::Free) {
      return 0;
    }
    return -1;
  }

  DenseGrid make_dense_grid(const std::unordered_map<CellId, CellStats> & cells) const
  {
    if (cells.empty()) {
      throw std::runtime_error("raycast occupancy grid has no observed cells");
    }

    int min_ix = std::numeric_limits<int>::max();
    int max_ix = std::numeric_limits<int>::lowest();
    int min_iy = std::numeric_limits<int>::max();
    int max_iy = std::numeric_limits<int>::lowest();
    for (const auto & [cell_id, unused] : cells) {
      (void)unused;
      const int ix = unpack_x(cell_id);
      const int iy = unpack_y(cell_id);
      min_ix = std::min(min_ix, ix);
      max_ix = std::max(max_ix, ix);
      min_iy = std::min(min_iy, iy);
      max_iy = std::max(max_iy, iy);
    }

    const int padding_cells = static_cast<int>(std::ceil(map_padding_m_ / map_resolution_));
    min_ix -= padding_cells;
    max_ix += padding_cells;
    min_iy -= padding_cells;
    max_iy += padding_cells;

    expand_to_min_size(&min_ix, &max_ix, min_map_size_x_m_);
    expand_to_min_size(&min_iy, &max_iy, min_map_size_y_m_);

    DenseGrid grid;
    grid.width = max_ix - min_ix + 1;
    grid.height = max_iy - min_iy + 1;
    grid.min_ix = min_ix;
    grid.min_iy = min_iy;
    grid.resolution = map_resolution_;
    grid.origin_x = static_cast<double>(min_ix) * map_resolution_;
    grid.origin_y = static_cast<double>(min_iy) * map_resolution_;
    grid.occupancy.assign(static_cast<std::size_t>(grid.width * grid.height), -1);
    grid.pixels.assign(
      static_cast<std::size_t>(grid.width * grid.height),
      static_cast<unsigned char>(nav2_unknown_gray_));

    for (const auto & [cell_id, stats] : cells) {
      const int ix = unpack_x(cell_id);
      const int iy = unpack_y(cell_id);
      const int gx = ix - grid.min_ix;
      const int gy = iy - grid.min_iy;
      if (gx < 0 || gy < 0 || gx >= grid.width || gy >= grid.height) {
        continue;
      }

      const std::int8_t occupancy = occupancy_from_state(stats);
      unsigned char pixel = static_cast<unsigned char>(nav2_unknown_gray_);
      if (stats.state == CellState::StaticOccupied) {
        ++grid.static_occupied_cells;
      } else if (stats.state == CellState::Free) {
        ++grid.free_cells;
      } else if (stats.state == CellState::TempObstacle) {
        ++grid.temp_obstacle_cells;
      } else {
        ++grid.unknown_cells;
      }

      if (occupancy == 100) {
        pixel = 0;
      } else if (occupancy == 0) {
        pixel = 254;
      }

      const auto dense_index = static_cast<std::size_t>(gy * grid.width + gx);
      grid.occupancy[dense_index] = occupancy;
      grid.pixels[dense_index] = pixel;
    }

    return grid;
  }

  void expand_to_min_size(int * min_index, int * max_index, const double min_size_m) const
  {
    const int min_cells = static_cast<int>(std::ceil(min_size_m / map_resolution_));
    const int current_cells = *max_index - *min_index + 1;
    if (current_cells >= min_cells) {
      return;
    }
    const int extra = min_cells - current_cells;
    *min_index -= extra / 2;
    *max_index += extra - extra / 2;
  }

  void write_debug_csv(
    const std::filesystem::path & path,
    const std::unordered_map<CellId, CellStats> & cells) const
  {
    if (path.empty()) {
      return;
    }
    ensure_parent_dir(path);
    std::ofstream out(path);
    if (!out) {
      throw std::runtime_error("failed to open debug csv: " + path.string());
    }
    out << "ix,iy,map_x,map_y,probability,log_odds,hit_count,miss_count,"
        << "state_machine,occupancy,first_update_id,last_update_id,last_hit_id,last_free_id,"
        << "temp_hit_count,later_free_count,occupied_threshold_log_odds,free_threshold_log_odds\n";
    out << std::fixed << std::setprecision(6);
    for (const auto & [cell_id, stats] : cells) {
      const int ix = unpack_x(cell_id);
      const int iy = unpack_y(cell_id);
      const double probability = probability_from_log_odds(stats.log_odds);
      const std::int8_t occupancy = occupancy_from_state(stats);
      out << ix << ',' << iy << ','
          << (static_cast<double>(ix) + 0.5) * map_resolution_ << ','
          << (static_cast<double>(iy) + 0.5) * map_resolution_ << ','
          << probability << ',' << stats.log_odds << ','
          << stats.hit_count << ',' << stats.miss_count << ','
          << state_name(stats.state) << ','
          << occupancy_value_name(occupancy) << ','
          << stats.first_update_id << ',' << stats.last_update_id << ','
          << stats.last_hit_id << ',' << stats.last_free_id << ','
          << stats.temp_hit_count << ',' << stats.later_free_count << ','
          << occupied_threshold_log_odds_ << ',' << free_threshold_log_odds_ << '\n';
    }
  }

  nav_msgs::msg::OccupancyGrid make_ros_map(const DenseGrid & grid)
  {
    nav_msgs::msg::OccupancyGrid msg;
    msg.header.stamp = now();
    msg.header.frame_id = map_frame_;
    msg.info.resolution = static_cast<float>(grid.resolution);
    msg.info.width = static_cast<std::uint32_t>(grid.width);
    msg.info.height = static_cast<std::uint32_t>(grid.height);
    msg.info.origin.position.x = grid.origin_x;
    msg.info.origin.position.y = grid.origin_y;
    msg.info.origin.position.z = 0.0;
    msg.info.origin.orientation.w = 1.0;
    msg.data = grid.occupancy;
    return msg;
  }

  void build()
  {
    const auto session_dir = std::filesystem::path(session_dir_);
    const auto poses = load_poses(session_dir, poses_file_);
    if (poses.empty()) {
      throw std::runtime_error("poses file has no keyframes");
    }

    RCLCPP_INFO(
      get_logger(),
      "开始离线 ray casting 栅格构建：session=%s poses=%s keyframes=%zu pass_max=%.2f ground_prior=%.2f bin=%.2fdeg",
      session_dir.string().c_str(), poses_file_.c_str(), poses.size(),
      pass_through_max_height_relative_to_sensor_, ground_prior_relative_to_sensor_, angle_bin_deg_);

    BuildStats stats;
    std::unordered_map<CellId, CellStats> cells;

    for (std::size_t i = 0; i < poses.size(); ++i) {
      const auto & pose = poses[i];
      if (!use_pose(pose, i)) {
        continue;
      }
      try {
        integrate_keyframe(pose, &stats, &cells);
        ++stats.loaded_keyframes;
      } catch (const std::exception & e) {
        ++stats.skipped_keyframes;
        RCLCPP_WARN(
          get_logger(), "跳过 keyframe %u: %s", pose.id, e.what());
      }

      if (stats.loaded_keyframes > 0 &&
        (stats.loaded_keyframes % 50 == 0 || i + 1 == poses.size()))
      {
        RCLCPP_INFO(
          get_logger(),
          "已处理 keyframes=%zu/%zu observed_cells=%zu rays=%zu",
          stats.loaded_keyframes, poses.size(), cells.size(), stats.endpoint_rays);
      }
    }

    if (stats.loaded_keyframes == 0) {
      throw std::runtime_error("no keyframes were loaded for raycast occupancy grid");
    }

    const DenseGrid grid = make_dense_grid(cells);
    const auto image_path = resolve_output_path(session_dir, output_map_image_);
    const auto yaml_path = resolve_output_path(session_dir, output_map_yaml_);
    const auto csv_path = resolve_output_path(session_dir, output_debug_csv_);

    if (!output_map_image_.empty()) {
      write_pgm(image_path, grid.width, grid.height, grid.pixels);
    }
    if (!output_map_yaml_.empty()) {
      write_nav2_yaml(
        yaml_path, image_path, grid,
        probability_from_log_odds(occupied_threshold_log_odds_),
        probability_from_log_odds(free_threshold_log_odds_));
    }
    if (!output_debug_csv_.empty()) {
      write_debug_csv(csv_path, cells);
    }

    const auto msg = make_ros_map(grid);
    map_pub_->publish(msg);

    RCLCPP_INFO(
      get_logger(),
      "完成 raycast occupancy grid: size=%dx%d origin=(%.2f, %.2f) observed_cells=%zu "
      "loaded=%zu skipped=%zu input=%zu pass_kept=%zu ground_seed_cells=%zu/%zu ground=%zu obstacle=%zu ignore=%zu "
      "unsupported_obstacle=%zu endpoint_candidates=%zu rays=%zu ground_free=%zu free_updates=%zu hit_updates=%zu "
      "state_unknown=%zu state_temp=%zu state_static=%zu state_free=%zu log_thresholds=(occ %.2f, free %.2f)",
      grid.width, grid.height, grid.origin_x, grid.origin_y, cells.size(),
      stats.loaded_keyframes, stats.skipped_keyframes, stats.input_points,
      stats.pass_through_kept_points, stats.ground_seed_cells, stats.raw_ground_seed_cells,
      stats.ground_points, stats.obstacle_points, stats.ignored_points,
      stats.unsupported_obstacle_points, stats.endpoint_candidates, stats.endpoint_rays,
      stats.ground_free_cells, stats.free_updates, stats.hit_updates,
      grid.unknown_cells, grid.temp_obstacle_cells, grid.static_occupied_cells, grid.free_cells,
      occupied_threshold_log_odds_, free_threshold_log_odds_);
    if (!output_map_yaml_.empty()) {
      RCLCPP_INFO(get_logger(), "Nav2 map yaml: %s", yaml_path.string().c_str());
    }
  }

  std::string session_dir_;
  std::string poses_file_;
  bool build_on_start_{true};

  std::string map_frame_{"map"};
  std::string map_topic_{"raycast_occupancy_grid"};
  std::string output_map_image_{"raycast_occupancy_grid.pgm"};
  std::string output_map_yaml_{"raycast_occupancy_grid.yaml"};
  std::string output_debug_csv_{"raycast_occupancy_grid.csv"};

  std::string source_forward_axis_{"z"};
  std::string source_left_axis_{"x"};
  std::string source_up_axis_{"y"};
  double source_forward_sign_{-1.0};
  double source_left_sign_{-1.0};
  double source_up_sign_{1.0};
  int forward_axis_{2};
  int left_axis_{0};
  int up_axis_{1};
  double forward_sign_{-1.0};
  double left_sign_{-1.0};
  double up_sign_{1.0};

  double pass_through_max_height_relative_to_sensor_{0.10};
  double ground_prior_relative_to_sensor_{-0.45};
  double ground_seed_tolerance_m_{0.80};
  int ground_search_radius_cells_{1};
  int ground_seed_support_radius_cells_{1};
  int ground_seed_min_support_cells_{5};
  double ground_min_height_above_ground_{-0.06};
  double ground_max_height_above_ground_{0.05};
  double obstacle_min_height_above_ground_{0.10};
  double obstacle_max_height_above_ground_{0.65};
  int obstacle_neighbor_support_radius_cells_{1};
  int min_obstacle_neighbor_points_{3};
  bool enable_ground_free_rays_{true};
  bool enable_ground_cell_free_update_{true};
  double min_point_range_m_{0.30};
  double max_point_range_m_{80.0};
  double angle_bin_deg_{0.50};
  double angle_bin_rad_{0.50 * kPi / 180.0};
  int angle_bin_count_{720};

  double map_resolution_{0.05};
  double map_padding_m_{5.0};
  double min_map_size_x_m_{20.0};
  double min_map_size_y_m_{20.0};

  double hit_probability_{0.55};
  double miss_probability_{0.49};
  double min_probability_{0.12};
  double max_probability_{0.97};
  double hit_log_odds_{0.0};
  double miss_log_odds_{0.0};
  double min_log_odds_{0.0};
  double max_log_odds_{0.0};
  double occupied_threshold_log_odds_{1.0};
  double free_threshold_log_odds_{-1.0};
  int nav2_unknown_gray_{127};
  int min_hit_count_for_occupied_{2};
  int temp_to_static_min_hits_{2};
  int temp_to_free_min_misses_{1};
  int unknown_to_free_min_misses_{3};
  int static_to_unknown_min_misses_{3};
  int static_to_free_min_misses_{7};
  bool output_temp_obstacles_as_occupied_{false};

  int start_keyframe_id_{-1};
  int end_keyframe_id_{-1};
  int keyframe_stride_{1};

  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_pub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<RaycastOccupancyGridNode>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("raycast_occupancy_grid_node"), "%s", e.what());
  }
  rclcpp::shutdown();
  return 0;
}
