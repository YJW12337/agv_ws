#pragma once

#include <gtsam/geometry/Pose3.h>
#include <gtsam/inference/Key.h>
#include <gtsam/linear/NoiseModel.h>
#include <gtsam/nonlinear/Values.h>

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <iosfwd>
#include <limits>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace fastlio_loop_backend::pose_graph
{

struct PoseRecord
{
  std::uint32_t id{0};
  double stamp{0.0};
  std::string pcd_path;
  gtsam::Pose3 pose;
};

struct LoopEdge
{
  std::uint32_t current_id{0};
  std::uint32_t candidate_id{0};
  gtsam::Pose3 candidate_T_current;
  double fitness{std::numeric_limits<double>::infinity()};
  double overlap{0.0};
  double sc_distance{std::numeric_limits<double>::infinity()};
  double yaw_diff_deg{0.0};
  double initial_yaw_deg{0.0};
  double yaw_correction_deg{0.0};
  std::string current_pcd;
  std::string candidate_pcd;
  // 新文件在末尾追加来源和描述子分数；旧版 17 列文件仍可正常读取。
  std::string source{"unknown"};
  double descriptor_score{std::numeric_limits<double>::infinity()};
  std::string temporal_confirmation{"unknown"};
};

struct PrunedLoop
{
  LoopEdge edge;
  std::string reason;
};

struct LoopResidual
{
  LoopEdge edge;
  double translation_m{0.0};
  double rotation_deg{0.0};
  double total_norm{0.0};
};

struct LoopFilterConfig
{
  bool enable_loop_quality_filter{true};
  double max_loop_fitness{0.15};
  double min_loop_overlap{0.75};
  double max_loop_sc_distance{0.20};
  double max_loop_translation_m{0.80};
  double max_loop_abs_z_m{0.50};
  std::string vertical_axis{"z"};
  double max_loop_abs_yaw_correction_deg{15.0};

  bool enable_raw_consistency_filter{true};
  double max_raw_loop_residual_translation_m{0.08};
  double max_raw_loop_residual_rotation_deg{1.0};

  bool enable_cluster_consistency_filter{true};
  int cluster_current_id_window{12};
  int cluster_candidate_id_window{12};
  int cluster_min_size{3};
  int cluster_min_distinct_current_ids{2};
  int cluster_min_distinct_candidate_ids{2};
  double max_cluster_delta_translation_m{0.12};
  double max_cluster_delta_rotation_deg{2.0};

  int dedup_current_id_window{10};
  int dedup_candidate_id_window{3};
};

struct LoopFilterResult
{
  std::vector<LoopEdge> filtered_loops;
  std::vector<LoopEdge> active_loops;
  std::vector<PrunedLoop> pruned_loops;
};

struct PoseGraphNoiseConfig
{
  double prior_xyz_sigma_m{1e-6};
  double prior_rpy_sigma_deg{1e-6};
  double odom_xyz_sigma_m{0.08};
  double odom_rpy_sigma_deg{1.5};
  double loop_xyz_sigma_m{0.20};
  double loop_rpy_sigma_deg{3.0};
  double loop_huber_k{1.345};
};

std::filesystem::path resolve_path(
  const std::filesystem::path & session_dir, const std::filesystem::path & raw_path);

double deg_to_rad(double deg);
double rad_to_deg(double rad);

gtsam::Key key_for_id(std::uint32_t id);

gtsam::Pose3 make_pose(
  double x, double y, double z,
  double qx, double qy, double qz, double qw);

gtsam::SharedNoiseModel diagonal_pose_noise(
  double roll_deg, double pitch_deg, double yaw_deg,
  double x_m, double y_m, double z_m);

gtsam::SharedNoiseModel robust_huber_noise(
  const gtsam::SharedNoiseModel & base_noise, double huber_k);

std::vector<PoseRecord> load_poses(
  const std::filesystem::path & session_dir, const std::string & poses_file);

std::vector<LoopEdge> load_loop_edges(
  const std::filesystem::path & session_dir, const std::string & loop_edges_file);

std::unordered_set<std::uint32_t> make_pose_id_set(const std::vector<PoseRecord> & poses);

std::unordered_map<std::uint32_t, gtsam::Pose3> make_pose_map(const std::vector<PoseRecord> & poses);

double loop_score(const LoopEdge & edge);
double loop_translation_norm(const LoopEdge & edge);
double loop_abs_z(const LoopEdge & edge);
double pose_translation_norm(const gtsam::Pose3 & pose);
double pose_rotation_deg(const gtsam::Pose3 & pose);
bool id_within_window(std::uint32_t lhs, std::uint32_t rhs, int window);
std::string join_reasons(const std::vector<std::string> & reasons);

void validate_loop_filter_config(const LoopFilterConfig & config);
void validate_pose_graph_noise_config(const PoseGraphNoiseConfig & config);

std::vector<LoopEdge> filter_loops_with_missing_poses(
  const std::vector<LoopEdge> & loops,
  const std::unordered_set<std::uint32_t> & pose_ids,
  std::vector<PrunedLoop> * pruned);

std::vector<LoopEdge> filter_loops_by_quality(
  const std::vector<LoopEdge> & loops,
  const LoopFilterConfig & config,
  std::vector<PrunedLoop> * pruned);

std::vector<LoopEdge> filter_loops_by_raw_consistency(
  const std::vector<LoopEdge> & loops,
  const std::unordered_map<std::uint32_t, gtsam::Pose3> & raw_poses,
  const LoopFilterConfig & config,
  std::vector<PrunedLoop> * pruned);

std::vector<LoopEdge> filter_loops_by_cluster_consistency(
  const std::vector<LoopEdge> & loops,
  const std::unordered_map<std::uint32_t, gtsam::Pose3> & raw_poses,
  const LoopFilterConfig & config,
  std::vector<PrunedLoop> * pruned);

std::vector<LoopEdge> deduplicate_loops(
  const std::vector<LoopEdge> & input,
  int current_id_window,
  int candidate_id_window,
  std::vector<PrunedLoop> * pruned);

LoopFilterResult filter_loops_for_graph(
  const std::vector<LoopEdge> & loops,
  const std::vector<PoseRecord> & poses,
  const LoopFilterConfig & config);

LoopResidual calculate_loop_residual(const LoopEdge & edge, const gtsam::Values & values);

LoopResidual calculate_loop_residual(
  const LoopEdge & edge,
  const std::unordered_map<std::uint32_t, gtsam::Pose3> & poses);

gtsam::Pose3 calculate_raw_loop_delta(
  const LoopEdge & edge,
  const std::unordered_map<std::uint32_t, gtsam::Pose3> & poses);

std::vector<LoopResidual> calculate_residuals(
  const std::vector<LoopEdge> & loop_edges,
  const gtsam::Values & values);

std::vector<std::size_t> residual_outlier_indices(
  const std::vector<LoopResidual> & residuals,
  double max_translation_m,
  double max_rotation_deg);

std::vector<LoopEdge> remove_loop_indices(
  const std::vector<LoopEdge> & input,
  const std::vector<std::size_t> & bad_indices,
  std::vector<PrunedLoop> * pruned);

void write_loop_edge_line(std::ostream & out, const LoopEdge & edge);

}  // namespace fastlio_loop_backend::pose_graph
