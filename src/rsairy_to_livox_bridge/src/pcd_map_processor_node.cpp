#include <pcl/common/common.h>
#include <pcl/common/point_tests.h>
#include <pcl/filters/radius_outlier_removal.h>
#include <pcl/filters/statistical_outlier_removal.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl/segmentation/extract_clusters.h>
#include <pcl/search/kdtree.h>

#include <rclcpp/rclcpp.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <limits>
#include <numeric>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

namespace
{
using Point = pcl::PointXYZ;
using Cloud = pcl::PointCloud<Point>;

struct Params
{
  std::string input_pcd{"rsairy_map.pcd"};
  std::string output_filtered_pcd{"rsairy_map_filtered_nav.pcd"};
  std::string output_elevation_csv{"rsairy_elevation_map.csv"};
  std::string output_elevation_image{"rsairy_elevation_map.pgm"};
  std::string output_costmap_image{"rsairy_costmap.pgm"};
  std::string output_costmap_yaml{"rsairy_costmap.yaml"};
  std::string output_static_map_image{"rsairy_nav2_static_map.pgm"};
  std::string output_static_map_yaml{"rsairy_nav2_static_map.yaml"};

  std::string source_up_axis{"y"};
  std::string source_forward_axis{"z"};
  std::string source_left_axis{"x"};
  double up_sign{1.0};
  double forward_sign{1.0};
  double left_sign{1.0};

  bool auto_floor_height{true};
  double floor_height{0.0};
  bool floor_is_low{true};
  double floor_global_quantile{0.03};
  double local_ground_resolution{0.25};
  double local_ground_quantile{0.15};
  int local_ground_min_points{4};

  double min_height_below_ground{-0.20};
  double max_height_above_ground{0.60};

  double ground_band_min{-0.06};
  double ground_band_max{0.08};

  double voxel_leaf_size{0.02};
  bool enable_statistical_outlier_filter{true};
  int sor_mean_k{10};
  double sor_stddev_mul_thresh{2.0};
  bool enable_radius_outlier_filter{false};
  double radius_outlier_search{0.18};
  int radius_outlier_min_neighbors{3};

  bool enable_small_cluster_filter{false};
  double cluster_tolerance{0.40};
  int min_cluster_points{20};
  double min_cluster_extent{0.25};

  bool enable_ground_cluster_filter{true};
  int ground_min_points_per_cell{1};
  int ground_cluster_connectivity{8};
  double ground_cluster_max_height_diff{0.08};
  int ground_cluster_min_cells{20};
  double ground_cluster_min_area_m2{0.10};
  bool keep_largest_ground_cluster{true};

  double map_resolution{0.05};
  double map_padding{5.0};
  double min_map_size_x{80.0};
  double min_map_size_y{80.0};
  bool unknown_background{true};
  int map_min_points_per_cell{1};

  double obstacle_min_height{0.20};
  int obstacle_min_points_per_cell{1};
  int occupied_neighbor_radius{1};
  int occupied_min_neighbors{1};
  int occupied_min_component_cells{6};
  double occupied_min_component_length{0.30};
  double max_step_height{0.18};
  double inflation_radius{0.30};
  int static_map_inflate_cells{0};
};

struct CellData
{
  int count{0};
  int ground_count{0};
  int obstacle_count{0};
  float min_z{std::numeric_limits<float>::infinity()};
  float max_z{-std::numeric_limits<float>::infinity()};
  float max_height_above_ground{-std::numeric_limits<float>::infinity()};
  double sum_height_above_ground{0.0};
  double sum_ground_z{0.0};
  int height_sample_count{0};
  float elevation{std::numeric_limits<float>::quiet_NaN()};
  float ground_z{std::numeric_limits<float>::quiet_NaN()};
  bool known{false};
  bool occupied{false};
  bool trusted_ground{false};
};

struct Grid
{
  double resolution{0.05};
  double origin_x{0.0};
  double origin_y{0.0};
  int width{0};
  int height{0};
  std::vector<CellData> cells;

  int index(const int ix, const int iy) const { return iy * width + ix; }
  bool inside(const int ix, const int iy) const
  {
    return ix >= 0 && iy >= 0 && ix < width && iy < height;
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

long long pack_cell(const int ix, const int iy)
{
  return (static_cast<long long>(ix) << 32) ^ static_cast<unsigned int>(iy);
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

void ensure_parent_dir(const std::string & path)
{
  const auto parent = std::filesystem::path(path).parent_path();
  if (!parent.empty()) {
    std::filesystem::create_directories(parent);
  }
}

void write_pgm(
  const std::string & path, const int width, const int height, const std::vector<unsigned char> & pixels)
{
  ensure_parent_dir(path);
  std::ofstream out(path, std::ios::binary);
  if (!out) {
    throw std::runtime_error("failed to open " + path);
  }
  out << "P5\n" << width << " " << height << "\n255\n";
  for (int y = height - 1; y >= 0; --y) {
    const auto offset = static_cast<std::size_t>(y * width);
    out.write(reinterpret_cast<const char *>(pixels.data() + offset), width);
  }
}

void write_nav2_yaml(
  const std::string & yaml_path,
  const std::string & image_path,
  const Grid & grid,
  const std::string & mode)
{
  ensure_parent_dir(yaml_path);
  std::ofstream out(yaml_path);
  if (!out) {
    throw std::runtime_error("failed to open " + yaml_path);
  }
  out << "image: " << basename_for_yaml(image_path) << "\n";
  out << "mode: " << mode << "\n";
  out << "resolution: " << grid.resolution << "\n";
  out << "origin: [" << grid.origin_x << ", " << grid.origin_y << ", 0.0]\n";
  out << "negate: 0\n";
  out << "occupied_thresh: 0.65\n";
  out << "free_thresh: 0.25\n";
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

Cloud::Ptr statistical_outlier_filter(const Cloud::Ptr & input, const Params & params)
{
  if (!params.enable_statistical_outlier_filter || input->size() < static_cast<std::size_t>(params.sor_mean_k)) {
    return input;
  }
  pcl::StatisticalOutlierRemoval<Point> sor;
  sor.setInputCloud(input);
  sor.setMeanK(params.sor_mean_k);
  sor.setStddevMulThresh(params.sor_stddev_mul_thresh);
  auto output = std::make_shared<Cloud>();
  sor.filter(*output);
  return output;
}

Cloud::Ptr radius_outlier_filter(const Cloud::Ptr & input, const Params & params)
{
  if (!params.enable_radius_outlier_filter ||
    input->size() < static_cast<std::size_t>(params.radius_outlier_min_neighbors + 1))
  {
    return input;
  }
  pcl::RadiusOutlierRemoval<Point> radius;
  radius.setInputCloud(input);
  radius.setRadiusSearch(params.radius_outlier_search);
  radius.setMinNeighborsInRadius(params.radius_outlier_min_neighbors);
  auto output = std::make_shared<Cloud>();
  radius.filter(*output);
  return output;
}

Cloud::Ptr small_cluster_filter(const Cloud::Ptr & input, const Params & params)
{
  if (!params.enable_small_cluster_filter ||
    input->size() < static_cast<std::size_t>(std::max(params.min_cluster_points, 3)))
  {
    return input;
  }

  auto tree = std::make_shared<pcl::search::KdTree<Point>>();
  tree->setInputCloud(input);

  std::vector<pcl::PointIndices> clusters;
  pcl::EuclideanClusterExtraction<Point> extractor;
  extractor.setClusterTolerance(params.cluster_tolerance);
  extractor.setMinClusterSize(1);
  extractor.setMaxClusterSize(static_cast<int>(input->size()));
  extractor.setSearchMethod(tree);
  extractor.setInputCloud(input);
  extractor.extract(clusters);

  auto output = std::make_shared<Cloud>();
  output->reserve(input->size());
  for (const auto & cluster : clusters) {
    Point min_pt;
    Point max_pt;
    min_pt.x = min_pt.y = min_pt.z = std::numeric_limits<float>::infinity();
    max_pt.x = max_pt.y = max_pt.z = -std::numeric_limits<float>::infinity();
    for (const int idx : cluster.indices) {
      const auto & p = (*input)[idx];
      min_pt.x = std::min(min_pt.x, p.x);
      min_pt.y = std::min(min_pt.y, p.y);
      min_pt.z = std::min(min_pt.z, p.z);
      max_pt.x = std::max(max_pt.x, p.x);
      max_pt.y = std::max(max_pt.y, p.y);
      max_pt.z = std::max(max_pt.z, p.z);
    }
    const double dx = max_pt.x - min_pt.x;
    const double dy = max_pt.y - min_pt.y;
    const double dz = max_pt.z - min_pt.z;
    const double extent = std::sqrt(dx * dx + dy * dy + dz * dz);
    const bool enough_points = static_cast<int>(cluster.indices.size()) >= params.min_cluster_points;
    const bool long_enough = extent >= params.min_cluster_extent;
    if (!enough_points && !long_enough) {
      continue;
    }
    for (const int idx : cluster.indices) {
      output->push_back((*input)[idx]);
    }
  }
  output->width = static_cast<std::uint32_t>(output->size());
  output->height = 1;
  output->is_dense = false;
  return output;
}

std::unordered_map<long long, float> build_local_ground_map(
  const Cloud::Ptr & cloud, const Params & params, const double global_floor)
{
  std::unordered_map<long long, std::vector<float>> buckets;
  buckets.reserve(cloud->size() / 3 + 1);
  const double res = params.local_ground_resolution;

  for (const auto & p : *cloud) {
    const double h = params.floor_is_low ? (p.z - global_floor) : (global_floor - p.z);
    if (h < -0.40 || h > params.max_height_above_ground + 0.40) {
      continue;
    }
    const int ix = static_cast<int>(std::floor(p.x / res));
    const int iy = static_cast<int>(std::floor(p.y / res));
    buckets[pack_cell(ix, iy)].push_back(p.z);
  }

  std::unordered_map<long long, float> ground;
  ground.reserve(buckets.size());
  for (auto & [key, values] : buckets) {
    if (static_cast<int>(values.size()) < params.local_ground_min_points) {
      continue;
    }
    const double q = params.floor_is_low ? params.local_ground_quantile : (1.0 - params.local_ground_quantile);
    ground[key] = static_cast<float>(quantile(values, q));
  }
  return ground;
}

float local_ground_z(
  const Point & p,
  const std::unordered_map<long long, float> & ground_map,
  const Params & params,
  const float global_floor)
{
  const double res = params.local_ground_resolution;
  const int cx = static_cast<int>(std::floor(p.x / res));
  const int cy = static_cast<int>(std::floor(p.y / res));
  for (int radius = 0; radius <= 2; ++radius) {
    float sum = 0.0F;
    int count = 0;
    for (int dx = -radius; dx <= radius; ++dx) {
      for (int dy = -radius; dy <= radius; ++dy) {
        const auto it = ground_map.find(pack_cell(cx + dx, cy + dy));
        if (it != ground_map.end()) {
          sum += it->second;
          ++count;
        }
      }
    }
    if (count > 0) {
      return sum / static_cast<float>(count);
    }
  }
  return global_floor;
}

double height_above_ground(const Point & p, const float ground, const Params & params)
{
  return params.floor_is_low ? (p.z - ground) : (ground - p.z);
}

Grid make_grid(const Cloud::Ptr & cloud, const Params & params)
{
  Point min_pt;
  Point max_pt;
  pcl::getMinMax3D(*cloud, min_pt, max_pt);

  double min_x = min_pt.x - params.map_padding;
  double max_x = max_pt.x + params.map_padding;
  double min_y = min_pt.y - params.map_padding;
  double max_y = max_pt.y + params.map_padding;

  const double size_x = max_x - min_x;
  const double size_y = max_y - min_y;
  if (size_x < params.min_map_size_x) {
    const double center = 0.5 * (min_x + max_x);
    min_x = center - 0.5 * params.min_map_size_x;
    max_x = center + 0.5 * params.min_map_size_x;
  }
  if (size_y < params.min_map_size_y) {
    const double center = 0.5 * (min_y + max_y);
    min_y = center - 0.5 * params.min_map_size_y;
    max_y = center + 0.5 * params.min_map_size_y;
  }

  Grid grid;
  grid.resolution = params.map_resolution;
  grid.origin_x = min_x;
  grid.origin_y = min_y;
  grid.width = std::max(1, static_cast<int>(std::ceil((max_x - min_x) / grid.resolution)));
  grid.height = std::max(1, static_cast<int>(std::ceil((max_y - min_y) / grid.resolution)));
  grid.cells.resize(static_cast<std::size_t>(grid.width * grid.height));
  return grid;
}

void fill_grid(
  Grid & grid,
  const Cloud::Ptr & cloud,
  const std::unordered_map<long long, float> & ground_map,
  const Params & params,
  const float global_floor)
{
  for (const auto & p : *cloud) {
    const int ix = static_cast<int>(std::floor((p.x - grid.origin_x) / grid.resolution));
    const int iy = static_cast<int>(std::floor((p.y - grid.origin_y) / grid.resolution));
    if (!grid.inside(ix, iy)) {
      continue;
    }
    auto & cell = grid.cells[grid.index(ix, iy)];
    ++cell.count;
    cell.min_z = std::min(cell.min_z, p.z);
    cell.max_z = std::max(cell.max_z, p.z);
    const float ground = local_ground_z(p, ground_map, params, global_floor);
    const double height = height_above_ground(p, ground, params);
    const double visible_height = std::clamp(height, 0.0, params.max_height_above_ground);
    cell.sum_height_above_ground += visible_height;
    ++cell.height_sample_count;
    cell.max_height_above_ground = std::max(cell.max_height_above_ground, static_cast<float>(visible_height));
    if (height >= params.ground_band_min && height <= params.ground_band_max) {
      ++cell.ground_count;
      cell.sum_ground_z += p.z;
    }
    if (height >= params.obstacle_min_height) {
      ++cell.obstacle_count;
    }
  }

  for (auto & cell : grid.cells) {
    if (cell.count < params.map_min_points_per_cell) {
      continue;
    }
    cell.known = true;
    cell.elevation = static_cast<float>(
      cell.height_sample_count > 0 ? cell.sum_height_above_ground / cell.height_sample_count : 0.0);
    if (cell.ground_count > 0) {
      cell.ground_z = static_cast<float>(cell.sum_ground_z / cell.ground_count);
    }
    if (cell.obstacle_count >= params.obstacle_min_points_per_cell &&
      cell.max_height_above_ground >= params.obstacle_min_height)
    {
      cell.occupied = true;
    }
  }

  std::vector<bool> step_occupied(grid.cells.size(), false);
  const int neighbor_radius = 1;
  for (int y = 0; y < grid.height; ++y) {
    for (int x = 0; x < grid.width; ++x) {
      const int idx = grid.index(x, y);
      const auto & cell = grid.cells[idx];
      if (!cell.known || cell.occupied) {
        continue;
      }
      for (int dy = -neighbor_radius; dy <= neighbor_radius; ++dy) {
        for (int dx = -neighbor_radius; dx <= neighbor_radius; ++dx) {
          if (dx == 0 && dy == 0 || !grid.inside(x + dx, y + dy)) {
            continue;
          }
          const auto & other = grid.cells[grid.index(x + dx, y + dy)];
          if (other.known && std::abs(other.elevation - cell.elevation) > params.max_step_height) {
            step_occupied[idx] = true;
          }
        }
      }
    }
  }
  for (std::size_t i = 0; i < grid.cells.size(); ++i) {
    grid.cells[i].occupied = grid.cells[i].occupied || step_occupied[i];
  }
}

std::size_t remove_sparse_occupied_cells(Grid & grid, const Params & params)
{
  std::vector<bool> keep(grid.cells.size(), false);
  std::size_t removed = 0;

  for (int y = 0; y < grid.height; ++y) {
    for (int x = 0; x < grid.width; ++x) {
      const int idx = grid.index(x, y);
      if (!grid.cells[idx].occupied) {
        continue;
      }
      int neighbors = 0;
      for (int dy = -params.occupied_neighbor_radius; dy <= params.occupied_neighbor_radius; ++dy) {
        for (int dx = -params.occupied_neighbor_radius; dx <= params.occupied_neighbor_radius; ++dx) {
          if (dx == 0 && dy == 0 || !grid.inside(x + dx, y + dy)) {
            continue;
          }
          if (grid.cells[grid.index(x + dx, y + dy)].occupied) {
            ++neighbors;
          }
        }
      }
      keep[idx] = neighbors >= params.occupied_min_neighbors;
    }
  }

  for (std::size_t i = 0; i < grid.cells.size(); ++i) {
    if (grid.cells[i].occupied && !keep[i]) {
      grid.cells[i].occupied = false;
      ++removed;
    }
  }
  return removed;
}

std::size_t remove_small_occupied_components(Grid & grid, const Params & params)
{
  if (params.occupied_min_component_cells <= 1) {
    return 0;
  }

  std::vector<unsigned char> visited(grid.cells.size(), 0);
  std::vector<int> stack;
  std::vector<int> component;
  std::size_t removed = 0;

  for (int start_y = 0; start_y < grid.height; ++start_y) {
    for (int start_x = 0; start_x < grid.width; ++start_x) {
      const int start = grid.index(start_x, start_y);
      if (visited[start] || !grid.cells[start].occupied) {
        continue;
      }

      stack.clear();
      component.clear();
      int min_x = start_x;
      int max_x = start_x;
      int min_y = start_y;
      int max_y = start_y;
      stack.push_back(start);
      visited[start] = 1;
      while (!stack.empty()) {
        const int idx = stack.back();
        stack.pop_back();
        component.push_back(idx);
        const int x = idx % grid.width;
        const int y = idx / grid.width;
        min_x = std::min(min_x, x);
        max_x = std::max(max_x, x);
        min_y = std::min(min_y, y);
        max_y = std::max(max_y, y);
        for (int dy = -1; dy <= 1; ++dy) {
          for (int dx = -1; dx <= 1; ++dx) {
            if (dx == 0 && dy == 0 || !grid.inside(x + dx, y + dy)) {
              continue;
            }
            const int next = grid.index(x + dx, y + dy);
            if (!visited[next] && grid.cells[next].occupied) {
              visited[next] = 1;
              stack.push_back(next);
            }
          }
        }
      }

      const double span_x = (max_x - min_x + 1) * grid.resolution;
      const double span_y = (max_y - min_y + 1) * grid.resolution;
      const double component_length = std::max(span_x, span_y);
      const bool enough_area = static_cast<int>(component.size()) >= params.occupied_min_component_cells;
      const bool long_enough = component_length >= params.occupied_min_component_length;
      if (!enough_area && !long_enough) {
        for (const int idx : component) {
          grid.cells[idx].occupied = false;
        }
        removed += component.size();
      }
    }
  }
  return removed;
}

bool is_ground_candidate(const CellData & cell, const Params & params)
{
  return cell.known && !cell.occupied &&
    cell.ground_count >= params.ground_min_points_per_cell &&
    std::isfinite(cell.ground_z);
}

GroundClusterStats filter_ground_components(Grid & grid, const Params & params)
{
  GroundClusterStats stats;
  if (!params.enable_ground_cluster_filter) {
    for (auto & cell : grid.cells) {
      if (is_ground_candidate(cell, params)) {
        cell.trusted_ground = true;
        ++stats.candidate_cells;
        ++stats.trusted_cells;
      }
    }
    return stats;
  }

  std::vector<unsigned char> visited(grid.cells.size(), 0);
  std::vector<unsigned char> keep(grid.cells.size(), 0);
  std::vector<int> stack;
  std::vector<int> component;
  std::vector<int> largest_component;
  const bool use_diagonal = params.ground_cluster_connectivity == 8;

  for (int start_y = 0; start_y < grid.height; ++start_y) {
    for (int start_x = 0; start_x < grid.width; ++start_x) {
      const int start = grid.index(start_x, start_y);
      if (visited[start] || !is_ground_candidate(grid.cells[start], params)) {
        continue;
      }

      stack.clear();
      component.clear();
      stack.push_back(start);
      visited[start] = 1;
      while (!stack.empty()) {
        const int idx = stack.back();
        stack.pop_back();
        component.push_back(idx);
        const int x = idx % grid.width;
        const int y = idx / grid.width;
        const auto & cell = grid.cells[idx];

        for (int dy = -1; dy <= 1; ++dy) {
          for (int dx = -1; dx <= 1; ++dx) {
            if (dx == 0 && dy == 0) {
              continue;
            }
            if (!use_diagonal && std::abs(dx) + std::abs(dy) != 1) {
              continue;
            }
            if (!grid.inside(x + dx, y + dy)) {
              continue;
            }
            const int next = grid.index(x + dx, y + dy);
            if (visited[next] || !is_ground_candidate(grid.cells[next], params)) {
              continue;
            }
            const auto & other = grid.cells[next];
            if (std::abs(other.ground_z - cell.ground_z) > params.ground_cluster_max_height_diff) {
              continue;
            }
            visited[next] = 1;
            stack.push_back(next);
          }
        }
      }

      ++stats.components;
      stats.candidate_cells += component.size();
      if (component.size() > largest_component.size()) {
        largest_component = component;
      }

      const double component_area = component.size() * grid.resolution * grid.resolution;
      const bool enough_cells = static_cast<int>(component.size()) >= params.ground_cluster_min_cells;
      const bool enough_area = component_area >= params.ground_cluster_min_area_m2;
      if (enough_cells && enough_area) {
        for (const int idx : component) {
          keep[idx] = 1;
        }
      }
    }
  }

  stats.largest_component_cells = largest_component.size();
  if (params.keep_largest_ground_cluster) {
    for (const int idx : largest_component) {
      keep[idx] = 1;
    }
  }

  for (std::size_t i = 0; i < grid.cells.size(); ++i) {
    auto & cell = grid.cells[i];
    if (!cell.known || cell.occupied) {
      continue;
    }
    if (keep[i]) {
      cell.trusted_ground = true;
      ++stats.trusted_cells;
    } else {
      // 没有可靠地面连通证据的非障碍 cell 保守降为 unknown，不删除点云。
      cell.known = false;
      ++stats.demoted_to_unknown;
    }
  }

  return stats;
}

void save_elevation_outputs(const Grid & grid, const Params & params)
{
  std::vector<unsigned char> image(static_cast<std::size_t>(grid.width * grid.height), 0);
  ensure_parent_dir(params.output_elevation_csv);
  std::ofstream csv(params.output_elevation_csv);
  if (!csv) {
    throw std::runtime_error("failed to open " + params.output_elevation_csv);
  }
  csv << "x,y,mean_height_above_ground,count,ground_count,ground_trusted,occupied\n";

  for (int y = 0; y < grid.height; ++y) {
    for (int x = 0; x < grid.width; ++x) {
      const int idx = grid.index(x, y);
      const auto & cell = grid.cells[idx];
      if (!cell.known) {
        continue;
      }
      const double wx = grid.origin_x + (x + 0.5) * grid.resolution;
      const double wy = grid.origin_y + (y + 0.5) * grid.resolution;
      csv << wx << "," << wy << "," << cell.elevation << "," << cell.count << ","
          << cell.ground_count << "," << cell.trusted_ground << "," << cell.occupied << "\n";
      const double normalized = std::clamp(
        static_cast<double>(cell.elevation) / std::max(params.max_height_above_ground, 1e-3), 0.0, 1.0);
      image[idx] = static_cast<unsigned char>(std::clamp(std::round(32.0 + normalized * 223.0), 0.0, 255.0));
    }
  }
  write_pgm(params.output_elevation_image, grid.width, grid.height, image);
}

std::vector<unsigned char> static_map_pixels(const Grid & grid, const Params & params)
{
  std::vector<bool> occupied(grid.cells.size(), false);
  for (std::size_t i = 0; i < grid.cells.size(); ++i) {
    occupied[i] = grid.cells[i].occupied;
  }
  const int inflate = std::max(0, params.static_map_inflate_cells);
  if (inflate > 0) {
    std::vector<bool> inflated = occupied;
    for (int y = 0; y < grid.height; ++y) {
      for (int x = 0; x < grid.width; ++x) {
        if (!occupied[grid.index(x, y)]) {
          continue;
        }
        for (int dy = -inflate; dy <= inflate; ++dy) {
          for (int dx = -inflate; dx <= inflate; ++dx) {
            if (dx * dx + dy * dy <= inflate * inflate && grid.inside(x + dx, y + dy)) {
              inflated[grid.index(x + dx, y + dy)] = true;
            }
          }
        }
      }
    }
    occupied.swap(inflated);
  }

  std::vector<unsigned char> pixels(grid.cells.size(), params.unknown_background ? 205 : 254);
  for (std::size_t i = 0; i < grid.cells.size(); ++i) {
    if (!grid.cells[i].known && params.unknown_background) {
      pixels[i] = 205;
    } else if (occupied[i]) {
      pixels[i] = 0;
    } else {
      pixels[i] = 254;
    }
  }
  return pixels;
}

std::vector<unsigned char> costmap_pixels(const Grid & grid, const Params & params)
{
  std::vector<int> cost(grid.cells.size(), 0);
  for (std::size_t i = 0; i < grid.cells.size(); ++i) {
    if (!grid.cells[i].known && params.unknown_background) {
      cost[i] = -1;
    }
  }

  const int radius = std::max(0, static_cast<int>(std::ceil(params.inflation_radius / grid.resolution)));
  for (int y = 0; y < grid.height; ++y) {
    for (int x = 0; x < grid.width; ++x) {
      if (!grid.cells[grid.index(x, y)].occupied) {
        continue;
      }
      for (int dy = -radius; dy <= radius; ++dy) {
        for (int dx = -radius; dx <= radius; ++dx) {
          if (!grid.inside(x + dx, y + dy)) {
            continue;
          }
          const double dist = std::sqrt(dx * dx + dy * dy) * grid.resolution;
          if (dist > params.inflation_radius) {
            continue;
          }
          const int value = radius == 0 ? 100 :
            static_cast<int>(std::round(100.0 * (1.0 - dist / std::max(params.inflation_radius, 1e-6))));
          const int nidx = grid.index(x + dx, y + dy);
          cost[nidx] = std::max(cost[nidx], std::max(value, 1));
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

Params declare_and_get_params(const rclcpp::Node::SharedPtr & node)
{
  Params p;
  p.input_pcd = node->declare_parameter<std::string>("input_pcd", p.input_pcd);
  p.output_filtered_pcd = node->declare_parameter<std::string>("output_filtered_pcd", p.output_filtered_pcd);
  p.output_elevation_csv = node->declare_parameter<std::string>("output_elevation_csv", p.output_elevation_csv);
  p.output_elevation_image = node->declare_parameter<std::string>("output_elevation_image", p.output_elevation_image);
  p.output_costmap_image = node->declare_parameter<std::string>("output_costmap_image", p.output_costmap_image);
  p.output_costmap_yaml = node->declare_parameter<std::string>("output_costmap_yaml", p.output_costmap_yaml);
  p.output_static_map_image = node->declare_parameter<std::string>("output_static_map_image", p.output_static_map_image);
  p.output_static_map_yaml = node->declare_parameter<std::string>("output_static_map_yaml", p.output_static_map_yaml);

  p.source_up_axis = node->declare_parameter<std::string>("source_up_axis", p.source_up_axis);
  p.source_forward_axis = node->declare_parameter<std::string>("source_forward_axis", p.source_forward_axis);
  p.source_left_axis = node->declare_parameter<std::string>("source_left_axis", p.source_left_axis);
  p.up_sign = node->declare_parameter<double>("up_sign", p.up_sign);
  p.forward_sign = node->declare_parameter<double>("forward_sign", p.forward_sign);
  p.left_sign = node->declare_parameter<double>("left_sign", p.left_sign);

  p.auto_floor_height = node->declare_parameter<bool>("auto_floor_height", p.auto_floor_height);
  p.floor_height = node->declare_parameter<double>("floor_height", p.floor_height);
  p.floor_is_low = node->declare_parameter<bool>("floor_is_low", p.floor_is_low);
  p.floor_global_quantile = node->declare_parameter<double>("floor_global_quantile", p.floor_global_quantile);
  p.local_ground_resolution = node->declare_parameter<double>("local_ground_resolution", p.local_ground_resolution);
  p.local_ground_quantile = node->declare_parameter<double>("local_ground_quantile", p.local_ground_quantile);
  p.local_ground_min_points = node->declare_parameter<int>("local_ground_min_points", p.local_ground_min_points);

  p.min_height_below_ground = node->declare_parameter<double>("min_height_below_ground", p.min_height_below_ground);
  p.max_height_above_ground = node->declare_parameter<double>("max_height_above_ground", p.max_height_above_ground);
  p.ground_band_min = node->declare_parameter<double>("ground_band_min", p.ground_band_min);
  p.ground_band_max = node->declare_parameter<double>("ground_band_max", p.ground_band_max);
  p.voxel_leaf_size = node->declare_parameter<double>("voxel_leaf_size", p.voxel_leaf_size);
  p.enable_statistical_outlier_filter =
    node->declare_parameter<bool>("enable_statistical_outlier_filter", p.enable_statistical_outlier_filter);
  p.sor_mean_k = node->declare_parameter<int>("sor_mean_k", p.sor_mean_k);
  p.sor_stddev_mul_thresh =
    node->declare_parameter<double>("sor_stddev_mul_thresh", p.sor_stddev_mul_thresh);
  p.enable_radius_outlier_filter =
    node->declare_parameter<bool>("enable_radius_outlier_filter", p.enable_radius_outlier_filter);
  p.radius_outlier_search =
    node->declare_parameter<double>("radius_outlier_search", p.radius_outlier_search);
  p.radius_outlier_min_neighbors =
    node->declare_parameter<int>("radius_outlier_min_neighbors", p.radius_outlier_min_neighbors);

  p.enable_small_cluster_filter =
    node->declare_parameter<bool>("enable_small_cluster_filter", p.enable_small_cluster_filter);
  p.cluster_tolerance = node->declare_parameter<double>("cluster_tolerance", p.cluster_tolerance);
  p.min_cluster_points = node->declare_parameter<int>("min_cluster_points", p.min_cluster_points);
  p.min_cluster_extent = node->declare_parameter<double>("min_cluster_extent", p.min_cluster_extent);

  p.enable_ground_cluster_filter =
    node->declare_parameter<bool>("enable_ground_cluster_filter", p.enable_ground_cluster_filter);
  p.ground_min_points_per_cell =
    node->declare_parameter<int>("ground_min_points_per_cell", p.ground_min_points_per_cell);
  p.ground_cluster_connectivity =
    node->declare_parameter<int>("ground_cluster_connectivity", p.ground_cluster_connectivity);
  p.ground_cluster_max_height_diff =
    node->declare_parameter<double>("ground_cluster_max_height_diff", p.ground_cluster_max_height_diff);
  p.ground_cluster_min_cells =
    node->declare_parameter<int>("ground_cluster_min_cells", p.ground_cluster_min_cells);
  p.ground_cluster_min_area_m2 =
    node->declare_parameter<double>("ground_cluster_min_area_m2", p.ground_cluster_min_area_m2);
  p.keep_largest_ground_cluster =
    node->declare_parameter<bool>("keep_largest_ground_cluster", p.keep_largest_ground_cluster);

  p.map_resolution = node->declare_parameter<double>("map_resolution", p.map_resolution);
  p.map_padding = node->declare_parameter<double>("map_padding", p.map_padding);
  p.min_map_size_x = node->declare_parameter<double>("min_map_size_x", p.min_map_size_x);
  p.min_map_size_y = node->declare_parameter<double>("min_map_size_y", p.min_map_size_y);
  p.unknown_background = node->declare_parameter<bool>("unknown_background", p.unknown_background);
  p.map_min_points_per_cell = node->declare_parameter<int>("map_min_points_per_cell", p.map_min_points_per_cell);
  p.obstacle_min_height = node->declare_parameter<double>("obstacle_min_height", p.obstacle_min_height);
  p.obstacle_min_points_per_cell =
    node->declare_parameter<int>("obstacle_min_points_per_cell", p.obstacle_min_points_per_cell);
  p.occupied_neighbor_radius =
    node->declare_parameter<int>("occupied_neighbor_radius", p.occupied_neighbor_radius);
  p.occupied_min_neighbors =
    node->declare_parameter<int>("occupied_min_neighbors", p.occupied_min_neighbors);
  p.occupied_min_component_cells =
    node->declare_parameter<int>("occupied_min_component_cells", p.occupied_min_component_cells);
  p.occupied_min_component_length =
    node->declare_parameter<double>("occupied_min_component_length", p.occupied_min_component_length);
  p.max_step_height = node->declare_parameter<double>("max_step_height", p.max_step_height);
  p.inflation_radius = node->declare_parameter<double>("inflation_radius", p.inflation_radius);
  p.static_map_inflate_cells = node->declare_parameter<int>("static_map_inflate_cells", p.static_map_inflate_cells);
  return p;
}

void validate_params(const Params & params)
{
  if (params.map_resolution <= 0.0) {
    throw std::runtime_error("map_resolution must be > 0");
  }
  if (params.local_ground_resolution <= 0.0) {
    throw std::runtime_error("local_ground_resolution must be > 0");
  }
  if (params.max_height_above_ground <= params.min_height_below_ground) {
    throw std::runtime_error("max_height_above_ground must be greater than min_height_below_ground");
  }
  if (params.ground_band_max <= params.ground_band_min) {
    throw std::runtime_error("ground_band_max must be greater than ground_band_min");
  }
  if (params.radius_outlier_search <= 0.0) {
    throw std::runtime_error("radius_outlier_search must be > 0");
  }
  if (params.ground_min_points_per_cell < 1) {
    throw std::runtime_error("ground_min_points_per_cell must be >= 1");
  }
  if (params.ground_cluster_connectivity != 4 && params.ground_cluster_connectivity != 8) {
    throw std::runtime_error("ground_cluster_connectivity must be 4 or 8");
  }
  if (params.ground_cluster_max_height_diff < 0.0) {
    throw std::runtime_error("ground_cluster_max_height_diff must be >= 0");
  }
  if (params.ground_cluster_min_cells < 1) {
    throw std::runtime_error("ground_cluster_min_cells must be >= 1");
  }
  if (params.ground_cluster_min_area_m2 < 0.0) {
    throw std::runtime_error("ground_cluster_min_area_m2 must be >= 0");
  }
  if (params.occupied_neighbor_radius < 0) {
    throw std::runtime_error("occupied_neighbor_radius must be >= 0");
  }
  if (params.occupied_min_component_length < 0.0) {
    throw std::runtime_error("occupied_min_component_length must be >= 0");
  }
}

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("pcd_map_processor_node");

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
    for (const auto & p : *raw) {
      if (!pcl::isFinite(p)) {
        continue;
      }
      map_cloud->push_back(to_map_frame(p, params));
    }
    map_cloud->width = static_cast<std::uint32_t>(map_cloud->size());
    map_cloud->height = 1;
    map_cloud->is_dense = false;
    if (map_cloud->empty()) {
      RCLCPP_ERROR(node->get_logger(), "Input PCD has no finite points: %s", params.input_pcd.c_str());
      rclcpp::shutdown();
      return 1;
    }

    std::vector<float> z_values;
    z_values.reserve(map_cloud->size());
    for (const auto & p : *map_cloud) {
      z_values.push_back(p.z);
    }
    const double floor_q = params.floor_is_low ? params.floor_global_quantile :
      (1.0 - params.floor_global_quantile);
    const float global_floor = static_cast<float>(
      params.auto_floor_height ? quantile(z_values, floor_q) : params.floor_height);
    const double ceiling_q = params.floor_is_low ? 0.98 : 0.02;
    const float ceiling_hint = static_cast<float>(quantile(z_values, ceiling_q));

    RCLCPP_INFO(
      node->get_logger(),
      "Loaded %zu finite points. Axis map: PCD %s -> up(z), %s -> forward(x), %s -> left(y). floor=%.3f, ceiling_hint=%.3f",
      map_cloud->size(), params.source_up_axis.c_str(), params.source_forward_axis.c_str(),
      params.source_left_axis.c_str(), global_floor, ceiling_hint);

    const auto ground_map = build_local_ground_map(map_cloud, params, global_floor);
    RCLCPP_INFO(
      node->get_logger(), "Local ground grid: resolution=%.3f, cells=%zu",
      params.local_ground_resolution, ground_map.size());

    auto cropped = std::make_shared<Cloud>();
    cropped->reserve(map_cloud->size());
    std::size_t high_removed = 0;
    std::size_t low_removed = 0;
    for (const auto & p : *map_cloud) {
      const float ground = local_ground_z(p, ground_map, params, global_floor);
      const double h = height_above_ground(p, ground, params);
      if (h > params.max_height_above_ground) {
        ++high_removed;
        continue;
      }
      if (h < params.min_height_below_ground) {
        ++low_removed;
        continue;
      }
      cropped->push_back(p);
    }
    cropped->width = static_cast<std::uint32_t>(cropped->size());
    cropped->height = 1;
    cropped->is_dense = false;
    RCLCPP_INFO(
      node->get_logger(),
      "Height pre-crop: kept=%zu, removed_high=%zu, removed_low=%zu, keep height=(%.2f, %.2f] m",
      cropped->size(), high_removed, low_removed,
      params.min_height_below_ground, params.max_height_above_ground);

    auto filtered = voxel_downsample(cropped, params.voxel_leaf_size);
    RCLCPP_INFO(
      node->get_logger(), "VoxelGrid: leaf=%.3f, points=%zu", params.voxel_leaf_size, filtered->size());
    filtered = statistical_outlier_filter(filtered, params);
    RCLCPP_INFO(node->get_logger(), "After mild outlier filtering: points=%zu", filtered->size());
    filtered = radius_outlier_filter(filtered, params);
    RCLCPP_INFO(
      node->get_logger(), "After radius outlier filtering: radius=%.3f min_neighbors=%d, points=%zu",
      params.radius_outlier_search, params.radius_outlier_min_neighbors, filtered->size());
    filtered = small_cluster_filter(filtered, params);
    RCLCPP_INFO(node->get_logger(), "After optional small-cluster filtering: points=%zu", filtered->size());

    if (filtered->empty()) {
      RCLCPP_ERROR(node->get_logger(), "All points were removed; loosen crop/filter parameters.");
      rclcpp::shutdown();
      return 1;
    }

    ensure_parent_dir(params.output_filtered_pcd);
    if (pcl::io::savePCDFileBinary(params.output_filtered_pcd, *filtered) != 0) {
      RCLCPP_ERROR(node->get_logger(), "Failed to save filtered PCD: %s", params.output_filtered_pcd.c_str());
      rclcpp::shutdown();
      return 1;
    }

    Grid grid = make_grid(filtered, params);
    fill_grid(grid, filtered, ground_map, params, global_floor);
    const std::size_t sparse_removed = remove_sparse_occupied_cells(grid, params);
    const std::size_t component_removed = remove_small_occupied_components(grid, params);
    const GroundClusterStats ground_stats = filter_ground_components(grid, params);

    const auto elevation_known = std::count_if(
      grid.cells.begin(), grid.cells.end(), [](const CellData & cell) { return cell.known; });
    const auto occupied = std::count_if(
      grid.cells.begin(), grid.cells.end(), [](const CellData & cell) { return cell.occupied; });
    RCLCPP_INFO(
      node->get_logger(),
      "Grid: %dx%d, resolution=%.3f, origin=(%.3f, %.3f), known=%zu, occupied=%zu",
      grid.width, grid.height, grid.resolution, grid.origin_x, grid.origin_y,
      static_cast<std::size_t>(elevation_known), static_cast<std::size_t>(occupied));
    RCLCPP_INFO(
      node->get_logger(), "Occupancy cleanup: sparse_removed=%zu, small_component_removed=%zu",
      sparse_removed, component_removed);
    RCLCPP_INFO(
      node->get_logger(),
      "Ground connectivity: candidates=%zu components=%zu largest=%zu trusted=%zu demoted_to_unknown=%zu",
      ground_stats.candidate_cells, ground_stats.components, ground_stats.largest_component_cells,
      ground_stats.trusted_cells, ground_stats.demoted_to_unknown);

    save_elevation_outputs(grid, params);

    const auto static_pixels = static_map_pixels(grid, params);
    write_pgm(params.output_static_map_image, grid.width, grid.height, static_pixels);
    write_nav2_yaml(params.output_static_map_yaml, params.output_static_map_image, grid, "trinary");

    const auto cost_pixels = costmap_pixels(grid, params);
    write_pgm(params.output_costmap_image, grid.width, grid.height, cost_pixels);
    write_nav2_yaml(params.output_costmap_yaml, params.output_costmap_image, grid, "scale");

    RCLCPP_INFO(node->get_logger(), "Saved filtered PCD: %s", params.output_filtered_pcd.c_str());
    RCLCPP_INFO(
      node->get_logger(), "Saved elevation map: %s and %s",
      params.output_elevation_csv.c_str(), params.output_elevation_image.c_str());
    RCLCPP_INFO(
      node->get_logger(), "Saved 2D costmap: %s and %s",
      params.output_costmap_yaml.c_str(), params.output_costmap_image.c_str());
    RCLCPP_INFO(
      node->get_logger(), "Saved Nav2 static map: %s and %s",
      params.output_static_map_yaml.c_str(), params.output_static_map_image.c_str());
  } catch (const std::exception & e) {
    RCLCPP_ERROR(node->get_logger(), "PCD map processing failed: %s", e.what());
    rclcpp::shutdown();
    return 1;
  }

  rclcpp::shutdown();
  return 0;
}
