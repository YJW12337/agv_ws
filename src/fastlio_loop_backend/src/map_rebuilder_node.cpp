#include <pcl/common/transforms.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <Eigen/Geometry>

#include <rclcpp/rclcpp.hpp>

#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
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

struct FilterStats
{
  std::size_t input_points{0};
  std::size_t local_range_removed{0};
  std::size_t world_bounds_removed{0};
  std::size_t output_points{0};
};

struct PoseRecord
{
  std::size_t index{0};
  double stamp{0.0};
  std::filesystem::path pcd_path;
  Eigen::Vector3d translation{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond rotation{Eigen::Quaterniond::Identity()};
};

Eigen::Affine3f pose_to_affine(const PoseRecord & pose)
{
  Eigen::Affine3f transform = Eigen::Affine3f::Identity();
  transform.linear() = pose.rotation.cast<float>().toRotationMatrix();
  transform.translation() = pose.translation.cast<float>();
  return transform;
}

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
  const std::filesystem::path & poses_path, const std::string & output_pcd)
{
  return resolve_path(poses_path.parent_path(), output_pcd);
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

class MapRebuilderNode final : public rclcpp::Node
{
public:
  MapRebuilderNode()
  : Node("map_rebuilder_node")
  {
    session_dir_ = declare_parameter<std::string>("session_dir", "mapping_session");
    poses_file_ = declare_parameter<std::string>("poses_file", "poses_raw.txt");
    output_pcd_ = declare_parameter<std::string>("output_pcd", "raw_rebuild_map.pcd");
    binary_output_ = declare_parameter<bool>("binary_output", true);
    rebuild_on_start_ = declare_parameter<bool>("rebuild_on_start", true);
    enable_point_range_filter_ = declare_parameter<bool>("enable_point_range_filter", true);
    min_point_range_m_ = declare_parameter<double>("min_point_range_m", 0.0);
    max_point_range_m_ = declare_parameter<double>("max_point_range_m", 80.0);
    enable_world_bounds_filter_ = declare_parameter<bool>("enable_world_bounds_filter", false);
    world_min_x_m_ = declare_parameter<double>("world_min_x_m", -1000.0);
    world_max_x_m_ = declare_parameter<double>("world_max_x_m", 1000.0);
    world_min_y_m_ = declare_parameter<double>("world_min_y_m", -1000.0);
    world_max_y_m_ = declare_parameter<double>("world_max_y_m", 1000.0);
    world_min_z_m_ = declare_parameter<double>("world_min_z_m", -1000.0);
    world_max_z_m_ = declare_parameter<double>("world_max_z_m", 1000.0);

    validate_parameters();

    if (rebuild_on_start_) {
      rebuild();
    }
  }

private:
  void validate_parameters() const
  {
    if (min_point_range_m_ < 0.0 || max_point_range_m_ <= min_point_range_m_) {
      throw std::runtime_error("point range filter requires 0 <= min_point_range_m < max_point_range_m");
    }
    if (world_min_x_m_ >= world_max_x_m_ || world_min_y_m_ >= world_max_y_m_ ||
      world_min_z_m_ >= world_max_z_m_)
    {
      throw std::runtime_error("world bounds require min < max for x/y/z");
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
    if (!enable_point_range_filter_) {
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

  Cloud filter_local_range(const Cloud & input, FilterStats * stats) const
  {
    Cloud output;
    output.reserve(input.size());
    for (const auto & point : input.points) {
      if (pass_local_range_filter(point)) {
        output.push_back(point);
      } else if (stats) {
        ++stats->local_range_removed;
      }
    }
    output.width = static_cast<std::uint32_t>(output.size());
    output.height = 1;
    output.is_dense = true;
    return output;
  }

  Cloud filter_world_bounds(const Cloud & input, FilterStats * stats) const
  {
    Cloud output;
    output.reserve(input.size());
    for (const auto & point : input.points) {
      if (pass_world_bounds_filter(point)) {
        output.push_back(point);
      } else if (stats) {
        ++stats->world_bounds_removed;
      }
    }
    output.width = static_cast<std::uint32_t>(output.size());
    output.height = 1;
    output.is_dense = true;
    return output;
  }

  void rebuild()
  {
    const auto session_dir = std::filesystem::path(session_dir_);
    const auto poses_path = resolve_poses_path(session_dir, poses_file_);
    const auto data_dir = poses_path.parent_path();
    const auto output_path = resolve_output_path(poses_path, output_pcd_);
    const auto poses = load_poses(poses_path);
    if (poses.empty()) {
      throw std::runtime_error("poses file has no keyframe records");
    }

    RCLCPP_INFO(
      get_logger(), "Rebuilding map from %zu keyframes in %s", poses.size(), data_dir.string().c_str());

    Cloud rebuilt_map;
    std::size_t loaded_keyframes = 0;
    FilterStats stats;

    for (const auto & pose : poses) {
      Cloud keyframe;
      if (pcl::io::loadPCDFile<Point>(pose.pcd_path.string(), keyframe) != 0) {
        throw std::runtime_error("failed to load valid keyframe PCD: " + pose.pcd_path.string());
      }

      stats.input_points += keyframe.size();
      const auto range_filtered = filter_local_range(keyframe, &stats);
      Cloud transformed;
      pcl::transformPointCloudWithNormals(range_filtered, transformed, pose_to_affine(pose));
      const auto world_filtered = filter_world_bounds(transformed, &stats);
      rebuilt_map += world_filtered;

      stats.output_points += world_filtered.size();
      ++loaded_keyframes;
      if (loaded_keyframes % 50 == 0 || loaded_keyframes == poses.size()) {
        RCLCPP_INFO(
          get_logger(), "Loaded %zu/%zu keyframes, kept %zu/%zu points",
          loaded_keyframes, poses.size(), stats.output_points, stats.input_points);
      }
    }

    std::filesystem::create_directories(output_path.parent_path());
    pcl::PCDWriter writer;
    const int result = writer.write<Point>(output_path.string(), rebuilt_map, binary_output_);
    if (result != 0) {
      throw std::runtime_error("failed to write rebuilt map: " + output_path.string());
    }

    RCLCPP_INFO(
      get_logger(),
      "Wrote rebuilt map: %s (%zu keyframes, input=%zu kept=%zu local_filtered=%zu world_filtered=%zu)",
      output_path.string().c_str(), loaded_keyframes, stats.input_points, stats.output_points,
      stats.local_range_removed, stats.world_bounds_removed);
  }

  std::string session_dir_;
  std::string poses_file_;
  std::string output_pcd_;
  bool binary_output_{true};
  bool rebuild_on_start_{true};
  bool enable_point_range_filter_{true};
  double min_point_range_m_{0.0};
  double max_point_range_m_{80.0};
  bool enable_world_bounds_filter_{false};
  double world_min_x_m_{-1000.0};
  double world_max_x_m_{1000.0};
  double world_min_y_m_{-1000.0};
  double world_max_y_m_{1000.0};
  double world_min_z_m_{-1000.0};
  double world_max_z_m_{1000.0};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<MapRebuilderNode>();
  rclcpp::shutdown();
  return 0;
}
