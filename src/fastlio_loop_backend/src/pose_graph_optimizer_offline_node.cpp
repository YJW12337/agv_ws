#include "fastlio_loop_backend/pose_graph_common.hpp"

#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/PriorFactor.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/slam/BetweenFactor.h>

#include <rclcpp/rclcpp.hpp>

#include <filesystem>
#include <fstream>
#include <iomanip>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

using namespace fastlio_loop_backend::pose_graph;

namespace
{
struct OptimizationResult
{
  gtsam::Values values;
  double initial_error{0.0};
  double final_error{0.0};
};

}  // namespace

class PoseGraphOptimizerOfflineNode final : public rclcpp::Node
{
public:
  PoseGraphOptimizerOfflineNode()
  : Node("pose_graph_optimizer_offline_node")
  {
    session_dir_ = declare_parameter<std::string>("session_dir", "mapping_sessions");
    poses_file_ = declare_parameter<std::string>("poses_file", "poses_raw.txt");
    loop_edges_file_ = declare_parameter<std::string>("loop_edges_file", "loop_edges_verified.txt");
    output_poses_file_ = declare_parameter<std::string>("output_poses_file", "poses_optimized.txt");
    used_loop_edges_file_ = declare_parameter<std::string>("used_loop_edges_file", "loop_edges_used.txt");
    pruned_loop_edges_file_ = declare_parameter<std::string>("pruned_loop_edges_file", "loop_edges_pruned.txt");
    residuals_file_ = declare_parameter<std::string>("residuals_file", "loop_residuals.txt");

    noise_config_.prior_xyz_sigma_m =
      declare_parameter<double>("prior_xyz_sigma_m", noise_config_.prior_xyz_sigma_m);
    noise_config_.prior_rpy_sigma_deg =
      declare_parameter<double>("prior_rpy_sigma_deg", noise_config_.prior_rpy_sigma_deg);
    noise_config_.odom_xyz_sigma_m =
      declare_parameter<double>("odom_xyz_sigma_m", noise_config_.odom_xyz_sigma_m);
    noise_config_.odom_rpy_sigma_deg =
      declare_parameter<double>("odom_rpy_sigma_deg", noise_config_.odom_rpy_sigma_deg);
    noise_config_.loop_xyz_sigma_m =
      declare_parameter<double>("loop_xyz_sigma_m", noise_config_.loop_xyz_sigma_m);
    noise_config_.loop_rpy_sigma_deg =
      declare_parameter<double>("loop_rpy_sigma_deg", noise_config_.loop_rpy_sigma_deg);
    noise_config_.loop_huber_k =
      declare_parameter<double>("loop_huber_k", noise_config_.loop_huber_k);

    loop_filter_config_.enable_loop_quality_filter =
      declare_parameter<bool>("enable_loop_quality_filter", loop_filter_config_.enable_loop_quality_filter);
    loop_filter_config_.max_loop_fitness =
      declare_parameter<double>("max_loop_fitness", loop_filter_config_.max_loop_fitness);
    loop_filter_config_.min_loop_overlap =
      declare_parameter<double>("min_loop_overlap", loop_filter_config_.min_loop_overlap);
    loop_filter_config_.max_loop_sc_distance =
      declare_parameter<double>("max_loop_sc_distance", loop_filter_config_.max_loop_sc_distance);
    loop_filter_config_.max_loop_translation_m =
      declare_parameter<double>("max_loop_translation_m", loop_filter_config_.max_loop_translation_m);
    loop_filter_config_.max_loop_abs_z_m =
      declare_parameter<double>("max_loop_abs_z_m", loop_filter_config_.max_loop_abs_z_m);
    loop_filter_config_.vertical_axis =
      declare_parameter<std::string>("vertical_axis", loop_filter_config_.vertical_axis);
    loop_filter_config_.max_loop_abs_yaw_correction_deg = declare_parameter<double>(
      "max_loop_abs_yaw_correction_deg", loop_filter_config_.max_loop_abs_yaw_correction_deg);

    loop_filter_config_.enable_raw_consistency_filter = declare_parameter<bool>(
      "enable_raw_consistency_filter", loop_filter_config_.enable_raw_consistency_filter);
    loop_filter_config_.max_raw_loop_residual_translation_m = declare_parameter<double>(
      "max_raw_loop_residual_translation_m", loop_filter_config_.max_raw_loop_residual_translation_m);
    loop_filter_config_.max_raw_loop_residual_rotation_deg = declare_parameter<double>(
      "max_raw_loop_residual_rotation_deg", loop_filter_config_.max_raw_loop_residual_rotation_deg);

    loop_filter_config_.enable_cluster_consistency_filter = declare_parameter<bool>(
      "enable_cluster_consistency_filter", loop_filter_config_.enable_cluster_consistency_filter);
    loop_filter_config_.cluster_current_id_window =
      declare_parameter<int>("cluster_current_id_window", loop_filter_config_.cluster_current_id_window);
    loop_filter_config_.cluster_candidate_id_window =
      declare_parameter<int>("cluster_candidate_id_window", loop_filter_config_.cluster_candidate_id_window);
    loop_filter_config_.cluster_min_size =
      declare_parameter<int>("cluster_min_size", loop_filter_config_.cluster_min_size);
    loop_filter_config_.cluster_min_distinct_current_ids = declare_parameter<int>(
      "cluster_min_distinct_current_ids", loop_filter_config_.cluster_min_distinct_current_ids);
    loop_filter_config_.cluster_min_distinct_candidate_ids = declare_parameter<int>(
      "cluster_min_distinct_candidate_ids", loop_filter_config_.cluster_min_distinct_candidate_ids);
    loop_filter_config_.max_cluster_delta_translation_m = declare_parameter<double>(
      "max_cluster_delta_translation_m", loop_filter_config_.max_cluster_delta_translation_m);
    loop_filter_config_.max_cluster_delta_rotation_deg = declare_parameter<double>(
      "max_cluster_delta_rotation_deg", loop_filter_config_.max_cluster_delta_rotation_deg);

    loop_filter_config_.dedup_current_id_window =
      declare_parameter<int>("dedup_current_id_window", loop_filter_config_.dedup_current_id_window);
    loop_filter_config_.dedup_candidate_id_window =
      declare_parameter<int>("dedup_candidate_id_window", loop_filter_config_.dedup_candidate_id_window);
    enable_residual_pruning_ = declare_parameter<bool>("enable_residual_pruning", true);
    max_residual_prune_passes_ = declare_parameter<int>("max_residual_prune_passes", 2);
    max_loop_residual_translation_m_ = declare_parameter<double>("max_loop_residual_translation_m", 0.50);
    max_loop_residual_rotation_deg_ = declare_parameter<double>("max_loop_residual_rotation_deg", 10.0);
    optimizer_max_iterations_ = declare_parameter<int>("optimizer_max_iterations", 100);

    validate_parameters();
    optimize();
  }

private:
  void validate_parameters() const
  {
    validate_pose_graph_noise_config(noise_config_);
    validate_loop_filter_config(loop_filter_config_);
    if (max_residual_prune_passes_ < 0 || optimizer_max_iterations_ <= 0) {
      throw std::runtime_error("optimizer iteration parameters are invalid");
    }
  }

  void optimize()
  {
    const auto session_dir = std::filesystem::path(session_dir_);
    auto poses = load_poses(session_dir, poses_file_);
    if (poses.empty()) {
      throw std::runtime_error("poses file has no keyframes");
    }

    auto verified_loops = load_loop_edges(session_dir, loop_edges_file_);
    const auto loaded_loop_count = verified_loops.size();
    auto loop_filter_result = filter_loops_for_graph(verified_loops, poses, loop_filter_config_);
    const auto filtered_loop_count = loop_filter_result.filtered_loops.size();
    auto active_loops = std::move(loop_filter_result.active_loops);
    auto pruned_loops = std::move(loop_filter_result.pruned_loops);

    RCLCPP_INFO(
      get_logger(), "Pose graph input: poses=%zu loaded_loops=%zu after_filters=%zu active_after_dedup=%zu",
      poses.size(), loaded_loop_count, filtered_loop_count, active_loops.size());

    OptimizationResult result;
    std::vector<LoopResidual> residuals;
    for (int pass = 0; pass <= max_residual_prune_passes_; ++pass) {
      result = optimize_once(poses, active_loops);
      residuals = calculate_residuals(active_loops, result.values);
      const auto bad_indices = residual_outlier_indices(
        residuals, max_loop_residual_translation_m_, max_loop_residual_rotation_deg_);
      if (!enable_residual_pruning_ || bad_indices.empty() || pass == max_residual_prune_passes_) {
        if (!bad_indices.empty()) {
          RCLCPP_WARN(
            get_logger(), "Loop residual pruning stopped with %zu residual outliers after pass %d",
            bad_indices.size(), pass);
        }
        break;
      }

      RCLCPP_WARN(
        get_logger(), "Pruning %zu loop residual outliers and re-optimizing, pass=%d",
        bad_indices.size(), pass + 1);
      active_loops = remove_loop_indices(active_loops, bad_indices, &pruned_loops);
    }

    write_outputs(session_dir, poses, active_loops, pruned_loops, residuals, result);
    RCLCPP_INFO(
      get_logger(), "Pose graph optimized: poses=%zu used_loops=%zu initial_error=%.6f final_error=%.6f",
      poses.size(), active_loops.size(), result.initial_error, result.final_error);
  }

  OptimizationResult optimize_once(
    const std::vector<PoseRecord> & poses,
    const std::vector<LoopEdge> & loop_edges) const
  {
    gtsam::NonlinearFactorGraph graph;
    gtsam::Values initial;

    for (const auto & pose : poses) {
      initial.insert(key_for_id(pose.id), pose.pose);
    }

    const auto prior_noise = diagonal_pose_noise(
      noise_config_.prior_rpy_sigma_deg, noise_config_.prior_rpy_sigma_deg,
      noise_config_.prior_rpy_sigma_deg, noise_config_.prior_xyz_sigma_m,
      noise_config_.prior_xyz_sigma_m, noise_config_.prior_xyz_sigma_m);
    const auto odom_noise = diagonal_pose_noise(
      noise_config_.odom_rpy_sigma_deg, noise_config_.odom_rpy_sigma_deg,
      noise_config_.odom_rpy_sigma_deg, noise_config_.odom_xyz_sigma_m,
      noise_config_.odom_xyz_sigma_m, noise_config_.odom_xyz_sigma_m);
    const auto loop_noise = robust_huber_noise(
      diagonal_pose_noise(
        noise_config_.loop_rpy_sigma_deg, noise_config_.loop_rpy_sigma_deg,
        noise_config_.loop_rpy_sigma_deg, noise_config_.loop_xyz_sigma_m,
        noise_config_.loop_xyz_sigma_m, noise_config_.loop_xyz_sigma_m),
      noise_config_.loop_huber_k);

    graph.emplace_shared<gtsam::PriorFactor<gtsam::Pose3>>(
      key_for_id(poses.front().id), poses.front().pose, prior_noise);

    for (std::size_t i = 1; i < poses.size(); ++i) {
      const auto relative = poses[i - 1].pose.between(poses[i].pose);
      graph.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(
        key_for_id(poses[i - 1].id), key_for_id(poses[i].id), relative, odom_noise);
    }

    for (const auto & loop : loop_edges) {
      graph.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(
        key_for_id(loop.candidate_id), key_for_id(loop.current_id), loop.candidate_T_current, loop_noise);
    }

    gtsam::LevenbergMarquardtParams params;
    params.setMaxIterations(optimizer_max_iterations_);
    params.setVerbosityLM("SILENT");

    OptimizationResult result;
    result.initial_error = graph.error(initial);
    gtsam::LevenbergMarquardtOptimizer optimizer(graph, initial, params);
    result.values = optimizer.optimize();
    result.final_error = graph.error(result.values);
    return result;
  }

  void write_outputs(
    const std::filesystem::path & session_dir,
    const std::vector<PoseRecord> & poses,
    const std::vector<LoopEdge> & used_loops,
    const std::vector<PrunedLoop> & pruned_loops,
    const std::vector<LoopResidual> & residuals,
    const OptimizationResult & result) const
  {
    write_poses(session_dir, poses, result.values);
    write_used_loops(session_dir, used_loops);
    write_pruned_loops(session_dir, pruned_loops);
    write_residuals(session_dir, residuals);
  }

  void write_poses(
    const std::filesystem::path & session_dir,
    const std::vector<PoseRecord> & poses,
    const gtsam::Values & values) const
  {
    const auto output_path = resolve_path(session_dir, output_poses_file_);
    std::ofstream out(output_path, std::ios::trunc);
    if (!out) {
      throw std::runtime_error("failed to write optimized poses: " + output_path.string());
    }

    out << "# index stamp pcd_path x y z qx qy qz qw\n";
    for (const auto & record : poses) {
      const auto pose = values.at<gtsam::Pose3>(key_for_id(record.id));
      const auto t = pose.translation();
      const auto q = pose.rotation().toQuaternion();
      out << record.id << ' ' << std::fixed << std::setprecision(9) << record.stamp << ' '
          << record.pcd_path << ' ' << t.x() << ' ' << t.y() << ' ' << t.z() << ' '
          << q.x() << ' ' << q.y() << ' ' << q.z() << ' ' << q.w() << '\n';
    }
  }

  void write_used_loops(const std::filesystem::path & session_dir, const std::vector<LoopEdge> & loops) const
  {
    const auto output_path = resolve_path(session_dir, used_loop_edges_file_);
    std::ofstream out(output_path, std::ios::trunc);
    if (!out) {
      throw std::runtime_error("failed to write used loop edges: " + output_path.string());
    }

    out << "# current_id candidate_id tx ty tz qx qy qz qw fitness overlap sc_distance "
        << "yaw_diff_deg initial_yaw_deg yaw_correction_deg current_pcd candidate_pcd "
        << "source descriptor_score temporal_confirmation\n";
    for (const auto & loop : loops) {
      write_loop_edge_line(out, loop);
      out << '\n';
    }
  }

  void write_pruned_loops(const std::filesystem::path & session_dir, const std::vector<PrunedLoop> & loops) const
  {
    const auto output_path = resolve_path(session_dir, pruned_loop_edges_file_);
    std::ofstream out(output_path, std::ios::trunc);
    if (!out) {
      throw std::runtime_error("failed to write pruned loop edges: " + output_path.string());
    }

    out << "# reason current_id candidate_id tx ty tz qx qy qz qw fitness overlap sc_distance "
        << "yaw_diff_deg initial_yaw_deg yaw_correction_deg current_pcd candidate_pcd "
        << "source descriptor_score temporal_confirmation\n";
    for (const auto & pruned : loops) {
      out << pruned.reason << ' ';
      write_loop_edge_line(out, pruned.edge);
      out << '\n';
    }
  }

  void write_residuals(
    const std::filesystem::path & session_dir,
    const std::vector<LoopResidual> & residuals) const
  {
    const auto output_path = resolve_path(session_dir, residuals_file_);
    std::ofstream out(output_path, std::ios::trunc);
    if (!out) {
      throw std::runtime_error("failed to write loop residuals: " + output_path.string());
    }

    out << "# current_id candidate_id residual_translation_m residual_rotation_deg residual_total_norm "
        << "fitness overlap sc_distance yaw_correction_deg current_pcd candidate_pcd "
        << "source descriptor_score temporal_confirmation\n";
    for (const auto & residual : residuals) {
      out << residual.edge.current_id << ' ' << residual.edge.candidate_id << ' '
          << std::fixed << std::setprecision(6)
          << residual.translation_m << ' ' << residual.rotation_deg << ' ' << residual.total_norm << ' '
          << residual.edge.fitness << ' ' << residual.edge.overlap << ' ' << residual.edge.sc_distance << ' '
          << residual.edge.yaw_correction_deg << ' ' << residual.edge.current_pcd << ' '
          << residual.edge.candidate_pcd << ' ' << residual.edge.source << ' '
          << residual.edge.descriptor_score << ' ' << residual.edge.temporal_confirmation << '\n';
    }
  }

  std::string session_dir_;
  std::string poses_file_;
  std::string loop_edges_file_;
  std::string output_poses_file_;
  std::string used_loop_edges_file_;
  std::string pruned_loop_edges_file_;
  std::string residuals_file_;

  PoseGraphNoiseConfig noise_config_;
  LoopFilterConfig loop_filter_config_;
  bool enable_residual_pruning_{true};
  int max_residual_prune_passes_{2};
  double max_loop_residual_translation_m_{0.50};
  double max_loop_residual_rotation_deg_{10.0};
  int optimizer_max_iterations_{100};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<PoseGraphOptimizerOfflineNode>();
  rclcpp::shutdown();
  return 0;
}
