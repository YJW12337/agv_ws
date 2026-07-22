#include <octomap/OcTree.h>

#include <pcl/common/common.h>
#include <pcl/common/point_tests.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>

#include <rclcpp/rclcpp.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <limits>
#include <stdexcept>
#include <string>

namespace
{
using Point = pcl::PointXYZ;
using Cloud = pcl::PointCloud<Point>;

struct Params
{
  std::string input_pcd{"rsairy_map_filtered_nav.pcd"};
  std::string output_binary_octomap{"rsairy_map.bt"};
  std::string output_full_octomap{"rsairy_map.ot"};

  std::string source_up_axis{"y"};
  std::string source_forward_axis{"z"};
  std::string source_left_axis{"x"};
  double up_sign{1.0};
  double forward_sign{1.0};
  double left_sign{1.0};

  double resolution{0.05};
  double voxel_leaf_size{0.0};
  bool insert_free_space{false};
  double sensor_origin_x{0.0};
  double sensor_origin_y{0.0};
  double sensor_origin_z{0.0};
  double max_range{-1.0};
  bool lazy_eval{true};

  double min_x{-1000.0};
  double max_x{1000.0};
  double min_y{-1000.0};
  double max_y{1000.0};
  double min_z{-5.0};
  double max_z{5.0};

  double prob_hit{0.70};
  double prob_miss{0.40};
  double clamping_thres_min{0.12};
  double clamping_thres_max{0.97};
  double occupancy_thres{0.50};

  bool save_binary{true};
  bool save_full{false};
};

void ensure_parent_dir(const std::string & path)
{
  const auto parent = std::filesystem::path(path).parent_path();
  if (!parent.empty()) {
    std::filesystem::create_directories(parent);
  }
}

double axis_value(const Point & p, const std::string & axis)
{
  if (axis == "x" || axis == "X") {
    return p.x;
  }
  if (axis == "y" || axis == "Y") {
    return p.y;
  }
  return p.z;
}

Point to_map_frame(const Point & p, const Params & params)
{
  Point out;
  out.x = static_cast<float>(params.forward_sign * axis_value(p, params.source_forward_axis));
  out.y = static_cast<float>(params.left_sign * axis_value(p, params.source_left_axis));
  out.z = static_cast<float>(params.up_sign * axis_value(p, params.source_up_axis));
  return out;
}

bool inside_crop_box(const Point & p, const Params & params)
{
  return p.x >= params.min_x && p.x <= params.max_x &&
         p.y >= params.min_y && p.y <= params.max_y &&
         p.z >= params.min_z && p.z <= params.max_z;
}

Cloud::Ptr voxel_downsample(const Cloud::Ptr & input, const double leaf)
{
  if (leaf <= 0.0 || input->empty()) {
    return input;
  }
  pcl::VoxelGrid<Point> voxel;
  voxel.setInputCloud(input);
  voxel.setLeafSize(static_cast<float>(leaf), static_cast<float>(leaf), static_cast<float>(leaf));
  auto output = std::make_shared<Cloud>();
  voxel.filter(*output);
  return output;
}

Params declare_and_get_params(const rclcpp::Node::SharedPtr & node)
{
  Params p;
  p.input_pcd = node->declare_parameter<std::string>("input_pcd", p.input_pcd);
  p.output_binary_octomap =
    node->declare_parameter<std::string>("output_binary_octomap", p.output_binary_octomap);
  p.output_full_octomap =
    node->declare_parameter<std::string>("output_full_octomap", p.output_full_octomap);

  p.source_up_axis = node->declare_parameter<std::string>("source_up_axis", p.source_up_axis);
  p.source_forward_axis = node->declare_parameter<std::string>("source_forward_axis", p.source_forward_axis);
  p.source_left_axis = node->declare_parameter<std::string>("source_left_axis", p.source_left_axis);
  p.up_sign = node->declare_parameter<double>("up_sign", p.up_sign);
  p.forward_sign = node->declare_parameter<double>("forward_sign", p.forward_sign);
  p.left_sign = node->declare_parameter<double>("left_sign", p.left_sign);

  p.resolution = node->declare_parameter<double>("resolution", p.resolution);
  p.voxel_leaf_size = node->declare_parameter<double>("voxel_leaf_size", p.voxel_leaf_size);
  p.insert_free_space = node->declare_parameter<bool>("insert_free_space", p.insert_free_space);
  p.sensor_origin_x = node->declare_parameter<double>("sensor_origin_x", p.sensor_origin_x);
  p.sensor_origin_y = node->declare_parameter<double>("sensor_origin_y", p.sensor_origin_y);
  p.sensor_origin_z = node->declare_parameter<double>("sensor_origin_z", p.sensor_origin_z);
  p.max_range = node->declare_parameter<double>("max_range", p.max_range);
  p.lazy_eval = node->declare_parameter<bool>("lazy_eval", p.lazy_eval);

  p.min_x = node->declare_parameter<double>("min_x", p.min_x);
  p.max_x = node->declare_parameter<double>("max_x", p.max_x);
  p.min_y = node->declare_parameter<double>("min_y", p.min_y);
  p.max_y = node->declare_parameter<double>("max_y", p.max_y);
  p.min_z = node->declare_parameter<double>("min_z", p.min_z);
  p.max_z = node->declare_parameter<double>("max_z", p.max_z);

  p.prob_hit = node->declare_parameter<double>("prob_hit", p.prob_hit);
  p.prob_miss = node->declare_parameter<double>("prob_miss", p.prob_miss);
  p.clamping_thres_min = node->declare_parameter<double>("clamping_thres_min", p.clamping_thres_min);
  p.clamping_thres_max = node->declare_parameter<double>("clamping_thres_max", p.clamping_thres_max);
  p.occupancy_thres = node->declare_parameter<double>("occupancy_thres", p.occupancy_thres);

  p.save_binary = node->declare_parameter<bool>("save_binary", p.save_binary);
  p.save_full = node->declare_parameter<bool>("save_full", p.save_full);
  return p;
}

void validate_params(const Params & params)
{
  if (params.resolution <= 0.0) {
    throw std::runtime_error("resolution must be > 0");
  }
  if (params.voxel_leaf_size < 0.0) {
    throw std::runtime_error("voxel_leaf_size must be >= 0");
  }
  if (params.min_x > params.max_x || params.min_y > params.max_y || params.min_z > params.max_z) {
    throw std::runtime_error("crop min values must be <= max values");
  }
  if (params.prob_miss <= 0.0 || params.prob_miss >= 1.0 ||
    params.prob_hit <= 0.0 || params.prob_hit >= 1.0 ||
    params.occupancy_thres <= 0.0 || params.occupancy_thres >= 1.0 ||
    params.clamping_thres_min <= 0.0 || params.clamping_thres_min >= 1.0 ||
    params.clamping_thres_max <= 0.0 || params.clamping_thres_max >= 1.0)
  {
    throw std::runtime_error("OctoMap probability parameters must be in (0, 1)");
  }
  if (params.clamping_thres_min >= params.clamping_thres_max) {
    throw std::runtime_error("clamping_thres_min must be smaller than clamping_thres_max");
  }
  if (!params.save_binary && !params.save_full) {
    throw std::runtime_error("at least one of save_binary or save_full must be true");
  }
}

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("pcd2octomap_node");

  try {
    const Params params = declare_and_get_params(node);
    validate_params(params);

    auto raw = std::make_shared<Cloud>();
    if (pcl::io::loadPCDFile<Point>(params.input_pcd, *raw) != 0) {
      RCLCPP_ERROR(node->get_logger(), "Failed to load input PCD: %s", params.input_pcd.c_str());
      rclcpp::shutdown();
      return 1;
    }

    auto map_cloud = std::make_shared<Cloud>();
    map_cloud->reserve(raw->size());
    std::size_t non_finite = 0;
    std::size_t cropped = 0;
    for (const auto & p : *raw) {
      if (!pcl::isFinite(p)) {
        ++non_finite;
        continue;
      }
      const Point map_point = to_map_frame(p, params);
      if (!inside_crop_box(map_point, params)) {
        ++cropped;
        continue;
      }
      map_cloud->push_back(map_point);
    }
    map_cloud->width = static_cast<std::uint32_t>(map_cloud->size());
    map_cloud->height = 1;
    map_cloud->is_dense = false;
    if (map_cloud->empty()) {
      RCLCPP_ERROR(node->get_logger(), "No usable points after finite/crop filtering: %s", params.input_pcd.c_str());
      rclcpp::shutdown();
      return 1;
    }

    auto insert_cloud = voxel_downsample(map_cloud, params.voxel_leaf_size);
    Point min_pt;
    Point max_pt;
    pcl::getMinMax3D(*insert_cloud, min_pt, max_pt);

    octomap::OcTree tree(params.resolution);
    tree.setProbHit(params.prob_hit);
    tree.setProbMiss(params.prob_miss);
    tree.setClampingThresMin(params.clamping_thres_min);
    tree.setClampingThresMax(params.clamping_thres_max);
    tree.setOccupancyThres(params.occupancy_thres);

    if (params.insert_free_space) {
      // 只有拥有真实单帧传感器原点时才建议启用 free-space 射线清空。
      octomap::Pointcloud scan;
      scan.reserve(insert_cloud->size());
      for (const auto & p : *insert_cloud) {
        scan.push_back(p.x, p.y, p.z);
      }
      const octomap::point3d origin(
        static_cast<float>(params.sensor_origin_x),
        static_cast<float>(params.sensor_origin_y),
        static_cast<float>(params.sensor_origin_z));
      tree.insertPointCloud(scan, origin, params.max_range, params.lazy_eval, false);
    } else {
      // 对 FAST-LIO 融合后的全局 PCD，默认只标记占据，避免用错误原点误清空真实结构。
      for (const auto & p : *insert_cloud) {
        tree.updateNode(octomap::point3d(p.x, p.y, p.z), true, params.lazy_eval);
      }
    }
    tree.updateInnerOccupancy();
    tree.prune();

    std::size_t occupied_leafs = 0;
    for (auto it = tree.begin_leafs(); it != tree.end_leafs(); ++it) {
      if (tree.isNodeOccupied(*it)) {
        ++occupied_leafs;
      }
    }

    RCLCPP_INFO(
      node->get_logger(),
      "Loaded %zu PCD points, usable=%zu, non_finite=%zu, cropped=%zu, inserted=%zu",
      raw->size(), map_cloud->size(), non_finite, cropped, insert_cloud->size());
    RCLCPP_INFO(
      node->get_logger(),
      "Axis map: PCD %s -> up(z), %s -> forward(x), %s -> left(y). bounds x[%.2f, %.2f] y[%.2f, %.2f] z[%.2f, %.2f]",
      params.source_up_axis.c_str(), params.source_forward_axis.c_str(), params.source_left_axis.c_str(),
      min_pt.x, max_pt.x, min_pt.y, max_pt.y, min_pt.z, max_pt.z);
    RCLCPP_INFO(
      node->get_logger(),
      "OctoMap: resolution=%.3f, leafs=%zu, occupied_leafs=%zu, insert_free_space=%s",
      params.resolution, tree.getNumLeafNodes(), occupied_leafs, params.insert_free_space ? "true" : "false");

    if (params.save_binary) {
      ensure_parent_dir(params.output_binary_octomap);
      if (!tree.writeBinary(params.output_binary_octomap)) {
        throw std::runtime_error("failed to write binary octomap: " + params.output_binary_octomap);
      }
      RCLCPP_INFO(node->get_logger(), "Saved binary OctoMap: %s", params.output_binary_octomap.c_str());
    }
    if (params.save_full) {
      ensure_parent_dir(params.output_full_octomap);
      if (!tree.write(params.output_full_octomap)) {
        throw std::runtime_error("failed to write full octomap: " + params.output_full_octomap);
      }
      RCLCPP_INFO(node->get_logger(), "Saved full OctoMap: %s", params.output_full_octomap.c_str());
    }
  } catch (const std::exception & e) {
    RCLCPP_ERROR(node->get_logger(), "PCD to OctoMap conversion failed: %s", e.what());
    rclcpp::shutdown();
    return 1;
  }

  rclcpp::shutdown();
  return 0;
}
