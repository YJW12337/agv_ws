#include "fastlio_loop_backend/pose_graph_common.hpp"

#include <gtsam/base/Vector.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/linear/LossFunctions.h>

#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <unordered_set>
#include <utility>

namespace fastlio_loop_backend::pose_graph
{
namespace
{
constexpr double kPi = 3.14159265358979323846;

double geometric_loop_score(const LoopEdge & edge)
{
  return edge.fitness + 0.005 * std::abs(edge.yaw_correction_deg) - 0.15 * edge.overlap;
}

bool is_better_loop(const LoopEdge & challenger, const LoopEdge & incumbent)
{
  // 不同描述子来源的分数方向和量纲不同；跨来源去重时只比较共同的几何质量。
  if (challenger.source != "unknown" && incumbent.source != "unknown" &&
    challenger.source != incumbent.source)
  {
    return geometric_loop_score(challenger) < geometric_loop_score(incumbent);
  }
  return loop_score(challenger) < loop_score(incumbent);
}
}  // namespace

std::filesystem::path resolve_path(
  const std::filesystem::path & session_dir, const std::filesystem::path & raw_path)
{
  if (raw_path.is_absolute()) {
    return raw_path;
  }
  return session_dir / raw_path;
}

double deg_to_rad(const double deg)
{
  return deg * kPi / 180.0;
}

double rad_to_deg(const double rad)
{
  return rad * 180.0 / kPi;
}

gtsam::Key key_for_id(const std::uint32_t id)
{
  return gtsam::Symbol('x', id);
}

gtsam::Pose3 make_pose(
  const double x, const double y, const double z,
  const double qx, const double qy, const double qz, const double qw)
{
  Eigen::Quaterniond q(qw, qx, qy, qz);
  if (q.norm() < std::numeric_limits<double>::epsilon()) {
    q = Eigen::Quaterniond::Identity();
  } else {
    q.normalize();
  }
  return gtsam::Pose3(gtsam::Rot3::Quaternion(q.w(), q.x(), q.y(), q.z()), gtsam::Point3(x, y, z));
}

gtsam::SharedNoiseModel diagonal_pose_noise(
  const double roll_deg, const double pitch_deg, const double yaw_deg,
  const double x_m, const double y_m, const double z_m)
{
  gtsam::Vector6 sigmas;
  sigmas << deg_to_rad(roll_deg), deg_to_rad(pitch_deg), deg_to_rad(yaw_deg), x_m, y_m, z_m;
  return gtsam::noiseModel::Diagonal::Sigmas(sigmas);
}

gtsam::SharedNoiseModel robust_huber_noise(
  const gtsam::SharedNoiseModel & base_noise, const double huber_k)
{
  if (huber_k <= 0.0) {
    return base_noise;
  }
  return gtsam::noiseModel::Robust::Create(
    gtsam::noiseModel::mEstimator::Huber::Create(huber_k), base_noise);
}

std::vector<PoseRecord> load_poses(
  const std::filesystem::path & session_dir, const std::string & poses_file)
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

    PoseRecord record;
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    double qx = 0.0;
    double qy = 0.0;
    double qz = 0.0;
    double qw = 1.0;
    std::istringstream ss(line);
    if (!(ss >> record.id >> record.stamp >> record.pcd_path >> x >> y >> z >> qx >> qy >> qz >> qw)) {
      throw std::runtime_error(
        "invalid poses line " + std::to_string(line_number) + " in " + poses_path.string());
    }
    record.pose = make_pose(x, y, z, qx, qy, qz, qw);
    poses.push_back(std::move(record));
  }

  std::sort(poses.begin(), poses.end(), [](const PoseRecord & lhs, const PoseRecord & rhs) {
    return lhs.id < rhs.id;
  });
  return poses;
}

std::vector<LoopEdge> load_loop_edges(
  const std::filesystem::path & session_dir, const std::string & loop_edges_file)
{
  const auto edges_path = resolve_path(session_dir, loop_edges_file);
  std::ifstream in(edges_path);
  if (!in) {
    throw std::runtime_error("failed to open verified loop edge file: " + edges_path.string());
  }

  std::vector<LoopEdge> edges;
  std::string line;
  std::size_t line_number = 0;
  while (std::getline(in, line)) {
    ++line_number;
    if (line.empty() || line.front() == '#') {
      continue;
    }

    LoopEdge edge;
    double tx = 0.0;
    double ty = 0.0;
    double tz = 0.0;
    double qx = 0.0;
    double qy = 0.0;
    double qz = 0.0;
    double qw = 1.0;
    std::istringstream ss(line);
    if (!(ss >> edge.current_id >> edge.candidate_id >> tx >> ty >> tz >> qx >> qy >> qz >> qw >>
      edge.fitness >> edge.overlap >> edge.sc_distance >> edge.yaw_diff_deg >> edge.initial_yaw_deg >>
      edge.yaw_correction_deg >> edge.current_pcd >> edge.candidate_pcd))
    {
      throw std::runtime_error(
        "invalid verified loop edge line " + std::to_string(line_number) + " in " + edges_path.string());
    }
    edge.candidate_T_current = make_pose(tx, ty, tz, qx, qy, qz, qw);
    // source/descriptor_score 是后加的可选列，兼容已有 session 的旧格式。
    std::string source;
    double descriptor_score = std::numeric_limits<double>::infinity();
    if (ss >> source >> descriptor_score) {
      edge.source = std::move(source);
      edge.descriptor_score = descriptor_score;
      std::string temporal_confirmation;
      if (ss >> temporal_confirmation) {
        edge.temporal_confirmation = std::move(temporal_confirmation);
      }
    }
    edges.push_back(std::move(edge));
  }
  return edges;
}

std::unordered_set<std::uint32_t> make_pose_id_set(const std::vector<PoseRecord> & poses)
{
  std::unordered_set<std::uint32_t> ids;
  for (const auto & pose : poses) {
    ids.insert(pose.id);
  }
  return ids;
}

std::unordered_map<std::uint32_t, gtsam::Pose3> make_pose_map(const std::vector<PoseRecord> & poses)
{
  std::unordered_map<std::uint32_t, gtsam::Pose3> pose_map;
  pose_map.reserve(poses.size());
  for (const auto & pose : poses) {
    pose_map.emplace(pose.id, pose.pose);
  }
  return pose_map;
}

double loop_score(const LoopEdge & edge)
{
  const bool has_sc_distance =
    (edge.source == "unknown" || edge.source == "scan_context" || edge.source == "scan_context_file") &&
    std::isfinite(edge.sc_distance);
  return geometric_loop_score(edge) + (has_sc_distance ? 0.2 * edge.sc_distance : 0.0);
}

double loop_translation_norm(const LoopEdge & edge)
{
  const auto t = edge.candidate_T_current.translation();
  return std::sqrt(t.x() * t.x() + t.y() * t.y() + t.z() * t.z());
}

double loop_abs_z(const LoopEdge & edge)
{
  return std::abs(edge.candidate_T_current.translation().z());
}

double loop_abs_vertical(const LoopEdge & edge, const std::string & vertical_axis)
{
  const auto t = edge.candidate_T_current.translation();
  if (vertical_axis == "x") {
    return std::abs(t.x());
  }
  if (vertical_axis == "y") {
    return std::abs(t.y());
  }
  return std::abs(t.z());
}

double pose_translation_norm(const gtsam::Pose3 & pose)
{
  const auto t = pose.translation();
  return std::sqrt(t.x() * t.x() + t.y() * t.y() + t.z() * t.z());
}

double pose_rotation_deg(const gtsam::Pose3 & pose)
{
  return rad_to_deg(gtsam::Rot3::Logmap(pose.rotation()).norm());
}

bool id_within_window(const std::uint32_t lhs, const std::uint32_t rhs, const int window)
{
  if (window < 0) {
    return true;
  }
  return std::abs(static_cast<int>(lhs) - static_cast<int>(rhs)) <= window;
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

void validate_loop_filter_config(const LoopFilterConfig & config)
{
  if (config.dedup_current_id_window < -1) {
    throw std::runtime_error("dedup_current_id_window must be >= -1");
  }
  if (config.dedup_candidate_id_window < -1) {
    throw std::runtime_error("dedup_candidate_id_window must be >= -1");
  }
  if (config.vertical_axis != "x" && config.vertical_axis != "y" && config.vertical_axis != "z") {
    throw std::runtime_error("vertical_axis must be x, y, or z");
  }
  if (config.max_loop_fitness <= 0.0 || config.min_loop_overlap < 0.0 ||
    config.min_loop_overlap > 1.0 || config.max_loop_sc_distance <= 0.0 ||
    config.max_loop_translation_m <= 0.0 || config.max_loop_abs_z_m <= 0.0 ||
    config.max_loop_abs_yaw_correction_deg <= 0.0)
  {
    throw std::runtime_error("loop quality filter parameters are invalid");
  }
  if (config.max_raw_loop_residual_translation_m <= 0.0 ||
    config.max_raw_loop_residual_rotation_deg <= 0.0)
  {
    throw std::runtime_error("raw consistency filter parameters are invalid");
  }
  if (config.cluster_current_id_window < -1 || config.cluster_candidate_id_window < -1 ||
    config.cluster_min_size <= 0 || config.cluster_min_distinct_current_ids <= 0 ||
    config.cluster_min_distinct_candidate_ids <= 0 || config.max_cluster_delta_translation_m <= 0.0 ||
    config.max_cluster_delta_rotation_deg <= 0.0)
  {
    throw std::runtime_error("cluster consistency filter parameters are invalid");
  }
}

void validate_pose_graph_noise_config(const PoseGraphNoiseConfig & config)
{
  if (config.prior_xyz_sigma_m <= 0.0 || config.prior_rpy_sigma_deg <= 0.0 ||
    config.odom_xyz_sigma_m <= 0.0 || config.odom_rpy_sigma_deg <= 0.0 ||
    config.loop_xyz_sigma_m <= 0.0 || config.loop_rpy_sigma_deg <= 0.0)
  {
    throw std::runtime_error("all noise sigmas must be positive");
  }
}

std::vector<LoopEdge> filter_loops_with_missing_poses(
  const std::vector<LoopEdge> & loops,
  const std::unordered_set<std::uint32_t> & pose_ids,
  std::vector<PrunedLoop> * pruned)
{
  std::vector<LoopEdge> filtered;
  for (const auto & loop : loops) {
    if (pose_ids.count(loop.current_id) == 0 || pose_ids.count(loop.candidate_id) == 0) {
      if (pruned) {
        pruned->push_back({loop, "missing_pose"});
      }
      continue;
    }
    filtered.push_back(loop);
  }
  return filtered;
}

std::vector<LoopEdge> filter_loops_by_quality(
  const std::vector<LoopEdge> & loops,
  const LoopFilterConfig & config,
  std::vector<PrunedLoop> * pruned)
{
  if (!config.enable_loop_quality_filter) {
    return loops;
  }

  std::vector<LoopEdge> filtered;
  for (const auto & loop : loops) {
    std::vector<std::string> reasons;
    if (loop.fitness > config.max_loop_fitness) {
      reasons.push_back("quality_fitness");
    }
    if (loop.overlap < config.min_loop_overlap) {
      reasons.push_back("quality_overlap");
    }
    if (loop.sc_distance > config.max_loop_sc_distance) {
      reasons.push_back("quality_sc_distance");
    }
    if (loop_translation_norm(loop) > config.max_loop_translation_m) {
      reasons.push_back("quality_translation");
    }
    if (loop_abs_vertical(loop, config.vertical_axis) > config.max_loop_abs_z_m) {
      reasons.push_back("quality_z");
    }
    if (std::abs(loop.yaw_correction_deg) > config.max_loop_abs_yaw_correction_deg) {
      reasons.push_back("quality_yaw_correction");
    }

    if (reasons.empty()) {
      filtered.push_back(loop);
    } else if (pruned) {
      pruned->push_back({loop, join_reasons(reasons)});
    }
  }
  return filtered;
}

std::vector<LoopEdge> filter_loops_by_raw_consistency(
  const std::vector<LoopEdge> & loops,
  const std::unordered_map<std::uint32_t, gtsam::Pose3> & raw_poses,
  const LoopFilterConfig & config,
  std::vector<PrunedLoop> * pruned)
{
  if (!config.enable_raw_consistency_filter) {
    return loops;
  }

  std::vector<LoopEdge> filtered;
  for (const auto & loop : loops) {
    const auto residual = calculate_loop_residual(loop, raw_poses);
    std::vector<std::string> reasons;
    if (residual.translation_m > config.max_raw_loop_residual_translation_m) {
      reasons.push_back("raw_consistency_translation");
    }
    if (residual.rotation_deg > config.max_raw_loop_residual_rotation_deg) {
      reasons.push_back("raw_consistency_rotation");
    }

    if (reasons.empty()) {
      filtered.push_back(loop);
    } else if (pruned) {
      pruned->push_back({loop, join_reasons(reasons)});
    }
  }
  return filtered;
}

std::vector<LoopEdge> filter_loops_by_cluster_consistency(
  const std::vector<LoopEdge> & loops,
  const std::unordered_map<std::uint32_t, gtsam::Pose3> & raw_poses,
  const LoopFilterConfig & config,
  std::vector<PrunedLoop> * pruned)
{
  if (!config.enable_cluster_consistency_filter || config.cluster_min_size <= 1) {
    return loops;
  }

  std::vector<gtsam::Pose3> raw_deltas;
  raw_deltas.reserve(loops.size());
  for (const auto & loop : loops) {
    raw_deltas.push_back(calculate_raw_loop_delta(loop, raw_poses));
  }

  std::vector<LoopEdge> filtered;
  for (std::size_t i = 0; i < loops.size(); ++i) {
    // 新版 SC/BTC verifier 已经做过连续帧几何一致性确认，并只落盘确认后的代表边。
    // 这类边若再次要求 verified 文件内凑满 3 条，会把单个已确认回环事件全部删掉。
    if (loops[i].temporal_confirmation.find("confirmed") != std::string::npos) {
      filtered.push_back(loops[i]);
      continue;
    }

    std::unordered_set<std::uint32_t> current_ids;
    std::unordered_set<std::uint32_t> candidate_ids;
    std::size_t support_count = 0;

    for (std::size_t j = 0; j < loops.size(); ++j) {
      if (!id_within_window(loops[i].current_id, loops[j].current_id, config.cluster_current_id_window) ||
        !id_within_window(loops[i].candidate_id, loops[j].candidate_id, config.cluster_candidate_id_window))
      {
        continue;
      }

      const auto delta_difference = raw_deltas[i].inverse().compose(raw_deltas[j]);
      if (pose_translation_norm(delta_difference) > config.max_cluster_delta_translation_m ||
        pose_rotation_deg(delta_difference) > config.max_cluster_delta_rotation_deg)
      {
        continue;
      }

      ++support_count;
      current_ids.insert(loops[j].current_id);
      candidate_ids.insert(loops[j].candidate_id);
    }

    if (support_count >= static_cast<std::size_t>(config.cluster_min_size) &&
      current_ids.size() >= static_cast<std::size_t>(config.cluster_min_distinct_current_ids) &&
      candidate_ids.size() >= static_cast<std::size_t>(config.cluster_min_distinct_candidate_ids))
    {
      filtered.push_back(loops[i]);
    } else if (pruned) {
      pruned->push_back({loops[i], "cluster_consistency"});
    }
  }
  return filtered;
}

std::vector<LoopEdge> deduplicate_loops(
  const std::vector<LoopEdge> & input,
  const int current_id_window,
  const int candidate_id_window,
  std::vector<PrunedLoop> * pruned)
{
  if (current_id_window < 0 && candidate_id_window < 0) {
    return input;
  }

  // 先按综合质量排序，再做贪心 NMS。旧实现按文件顺序逐条替换，窗口存在重叠时
  // 结果会依赖输入顺序，也可能让较弱边阻断相邻的更强边。
  auto sorted = input;
  std::stable_sort(sorted.begin(), sorted.end(), [](const LoopEdge & lhs, const LoopEdge & rhs) {
    return is_better_loop(lhs, rhs);
  });

  std::vector<LoopEdge> kept;
  kept.reserve(sorted.size());
  for (const auto & edge : sorted) {
    auto duplicate = std::find_if(kept.begin(), kept.end(), [&](const LoopEdge & kept_edge) {
      const bool current_close =
        current_id_window < 0 ||
        std::abs(static_cast<int>(kept_edge.current_id) - static_cast<int>(edge.current_id)) <= current_id_window;
      const bool candidate_close =
        candidate_id_window < 0 ||
        std::abs(static_cast<int>(kept_edge.candidate_id) - static_cast<int>(edge.candidate_id)) <=
        candidate_id_window;
      return current_close && candidate_close;
    });

    if (duplicate == kept.end()) {
      kept.push_back(edge);
      continue;
    }

    if (pruned) {
      pruned->push_back({edge, "dedup_weaker"});
    }
  }
  std::sort(kept.begin(), kept.end(), [](const LoopEdge & lhs, const LoopEdge & rhs) {
    if (lhs.current_id != rhs.current_id) {
      return lhs.current_id < rhs.current_id;
    }
    return lhs.candidate_id < rhs.candidate_id;
  });
  return kept;
}

LoopFilterResult filter_loops_for_graph(
  const std::vector<LoopEdge> & loops,
  const std::vector<PoseRecord> & poses,
  const LoopFilterConfig & config)
{
  validate_loop_filter_config(config);

  const auto pose_ids = make_pose_id_set(poses);
  const auto pose_map = make_pose_map(poses);

  LoopFilterResult result;
  result.filtered_loops = filter_loops_with_missing_poses(loops, pose_ids, &result.pruned_loops);
  result.filtered_loops = filter_loops_by_quality(result.filtered_loops, config, &result.pruned_loops);
  result.filtered_loops =
    filter_loops_by_raw_consistency(result.filtered_loops, pose_map, config, &result.pruned_loops);
  result.filtered_loops =
    filter_loops_by_cluster_consistency(result.filtered_loops, pose_map, config, &result.pruned_loops);
  result.active_loops = deduplicate_loops(
    result.filtered_loops, config.dedup_current_id_window, config.dedup_candidate_id_window,
    &result.pruned_loops);
  return result;
}

LoopResidual calculate_loop_residual(const LoopEdge & edge, const gtsam::Values & values)
{
  const auto candidate_pose = values.at<gtsam::Pose3>(key_for_id(edge.candidate_id));
  const auto current_pose = values.at<gtsam::Pose3>(key_for_id(edge.current_id));
  const gtsam::Pose3 predicted = candidate_pose.between(current_pose);
  const gtsam::Pose3 delta = edge.candidate_T_current.inverse().compose(predicted);
  const auto t = delta.translation();
  const gtsam::Vector3 rot = gtsam::Rot3::Logmap(delta.rotation());

  LoopResidual residual;
  residual.edge = edge;
  residual.translation_m = std::sqrt(t.x() * t.x() + t.y() * t.y() + t.z() * t.z());
  residual.rotation_deg = rad_to_deg(rot.norm());
  residual.total_norm = residual.translation_m + residual.rotation_deg * kPi / 180.0;
  return residual;
}

LoopResidual calculate_loop_residual(
  const LoopEdge & edge,
  const std::unordered_map<std::uint32_t, gtsam::Pose3> & poses)
{
  const auto candidate_it = poses.find(edge.candidate_id);
  const auto current_it = poses.find(edge.current_id);
  if (candidate_it == poses.end() || current_it == poses.end()) {
    throw std::runtime_error("loop residual requested for an edge with missing raw poses");
  }

  const gtsam::Pose3 predicted = candidate_it->second.between(current_it->second);
  const gtsam::Pose3 delta = edge.candidate_T_current.inverse().compose(predicted);
  const auto t = delta.translation();
  const gtsam::Vector3 rot = gtsam::Rot3::Logmap(delta.rotation());

  LoopResidual residual;
  residual.edge = edge;
  residual.translation_m = std::sqrt(t.x() * t.x() + t.y() * t.y() + t.z() * t.z());
  residual.rotation_deg = rad_to_deg(rot.norm());
  residual.total_norm = residual.translation_m + residual.rotation_deg * kPi / 180.0;
  return residual;
}

gtsam::Pose3 calculate_raw_loop_delta(
  const LoopEdge & edge,
  const std::unordered_map<std::uint32_t, gtsam::Pose3> & poses)
{
  const auto candidate_it = poses.find(edge.candidate_id);
  const auto current_it = poses.find(edge.current_id);
  if (candidate_it == poses.end() || current_it == poses.end()) {
    throw std::runtime_error("raw loop delta requested for an edge with missing raw poses");
  }

  const gtsam::Pose3 predicted = candidate_it->second.between(current_it->second);
  return edge.candidate_T_current.inverse().compose(predicted);
}

std::vector<LoopResidual> calculate_residuals(
  const std::vector<LoopEdge> & loop_edges,
  const gtsam::Values & values)
{
  std::vector<LoopResidual> residuals;
  residuals.reserve(loop_edges.size());
  for (const auto & loop : loop_edges) {
    residuals.push_back(calculate_loop_residual(loop, values));
  }
  return residuals;
}

std::vector<std::size_t> residual_outlier_indices(
  const std::vector<LoopResidual> & residuals,
  const double max_translation_m,
  const double max_rotation_deg)
{
  std::vector<std::size_t> bad_indices;
  for (std::size_t i = 0; i < residuals.size(); ++i) {
    if (residuals[i].translation_m > max_translation_m ||
      residuals[i].rotation_deg > max_rotation_deg)
    {
      bad_indices.push_back(i);
    }
  }
  return bad_indices;
}

std::vector<LoopEdge> remove_loop_indices(
  const std::vector<LoopEdge> & input,
  const std::vector<std::size_t> & bad_indices,
  std::vector<PrunedLoop> * pruned)
{
  std::unordered_set<std::size_t> bad_set(bad_indices.begin(), bad_indices.end());
  std::vector<LoopEdge> kept;
  for (std::size_t i = 0; i < input.size(); ++i) {
    if (bad_set.count(i) > 0) {
      if (pruned) {
        pruned->push_back({input[i], "residual_outlier"});
      }
      continue;
    }
    kept.push_back(input[i]);
  }
  return kept;
}

void write_loop_edge_line(std::ostream & out, const LoopEdge & edge)
{
  const auto t = edge.candidate_T_current.translation();
  const auto q = edge.candidate_T_current.rotation().toQuaternion();
  out << edge.current_id << ' ' << edge.candidate_id << ' ' << std::fixed << std::setprecision(9)
      << t.x() << ' ' << t.y() << ' ' << t.z() << ' '
      << q.x() << ' ' << q.y() << ' ' << q.z() << ' ' << q.w() << ' ' << std::setprecision(6)
      << edge.fitness << ' ' << edge.overlap << ' ' << edge.sc_distance << ' '
      << edge.yaw_diff_deg << ' ' << edge.initial_yaw_deg << ' ' << edge.yaw_correction_deg << ' '
      << edge.current_pcd << ' ' << edge.candidate_pcd << ' ' << edge.source << ' '
      << edge.descriptor_score << ' ' << edge.temporal_confirmation;
}

}  // namespace fastlio_loop_backend::pose_graph
