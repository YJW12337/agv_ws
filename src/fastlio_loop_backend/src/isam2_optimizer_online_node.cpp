#include "fastlio_loop_backend/pose_graph_common.hpp"

#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/nonlinear/ISAM2Params.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/PriorFactor.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/slam/BetweenFactor.h>

#include <rclcpp/rclcpp.hpp>

#include <chrono>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

using namespace fastlio_loop_backend::pose_graph;

namespace
{
std::string loop_key(const LoopEdge & edge)
{
  return std::to_string(edge.current_id) + "_" + std::to_string(edge.candidate_id);
}
}  // namespace

class ISAM2OptimizerOnlineNode final : public rclcpp::Node
{
public:
  ISAM2OptimizerOnlineNode()
  : Node("isam2_optimizer_online_node")
  {
    session_dir_ = declare_parameter<std::string>("session_dir", "mapping_sessions");
    auto_select_latest_session_ = declare_parameter<bool>("auto_select_latest_session", true);
    poses_file_ = declare_parameter<std::string>("poses_file", "poses_raw.txt");
    loop_edges_file_ = declare_parameter<std::string>("loop_edges_file", "loop_edges_verified.txt");
    output_poses_file_ = declare_parameter<std::string>("output_poses_file", "poses_optimized_isam2.txt");
    used_loop_edges_file_ = declare_parameter<std::string>("used_loop_edges_file", "loop_edges_used_isam2.txt");
    pruned_loop_edges_file_ =
      declare_parameter<std::string>("pruned_loop_edges_file", "loop_edges_pruned_isam2.txt");
    pending_loop_edges_file_ =
      declare_parameter<std::string>("pending_loop_edges_file", "loop_edges_pending_isam2.txt");
    residuals_file_ = declare_parameter<std::string>("residuals_file", "loop_residuals_isam2.txt");

    update_period_sec_ = declare_parameter<double>("update_period_sec", 0.50);
    run_once_ = declare_parameter<bool>("run_once", false);
    loop_add_delay_keyframes_ = declare_parameter<int>("loop_add_delay_keyframes", 15);
    flush_delayed_loops_on_idle_ = declare_parameter<bool>("flush_delayed_loops_on_idle", true);
    idle_flush_sec_ = declare_parameter<double>("idle_flush_sec", 3.0);
    extra_update_steps_ = declare_parameter<int>("extra_update_steps", 1);
    force_relinearize_on_loop_ = declare_parameter<bool>("force_relinearize_on_loop", true);
    write_outputs_on_pose_update_ = declare_parameter<bool>("write_outputs_on_pose_update", true);

    isam2_relinearize_threshold_ = declare_parameter<double>("isam2_relinearize_threshold", 0.01);
    isam2_relinearize_skip_ = declare_parameter<int>("isam2_relinearize_skip", 1);
    isam2_enable_partial_relinearization_check_ =
      declare_parameter<bool>("isam2_enable_partial_relinearization_check", false);
    isam2_factorization_ = declare_parameter<std::string>("isam2_factorization", "CHOLESKY");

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

    validate_parameters();

    if (!run_once_) {
      timer_ = create_wall_timer(
        std::chrono::duration<double>(update_period_sec_),
        std::bind(&ISAM2OptimizerOnlineNode::process_once, this));
    }

    RCLCPP_INFO(
      get_logger(),
      "iSAM2 online optimizer: session=%s auto_latest=%s loops=%s output=%s delay=%d",
      session_dir_.c_str(), auto_select_latest_session_ ? "true" : "false",
      loop_edges_file_.c_str(), output_poses_file_.c_str(), loop_add_delay_keyframes_);
  }

  bool run_once_mode() const
  {
    return run_once_;
  }

  void process_once()
  {
    try {
      process_once_impl();
    } catch (const std::exception & e) {
      RCLCPP_WARN(get_logger(), "iSAM2 update skipped: %s", e.what());
    }
  }

private:
  void validate_parameters() const
  {
    validate_pose_graph_noise_config(noise_config_);
    validate_loop_filter_config(loop_filter_config_);
    if (update_period_sec_ <= 0.0) {
      throw std::runtime_error("update_period_sec must be positive");
    }
    if (idle_flush_sec_ <= 0.0) {
      throw std::runtime_error("idle_flush_sec must be positive");
    }
    if (loop_add_delay_keyframes_ < 0 || extra_update_steps_ < 0 || isam2_relinearize_skip_ <= 0) {
      throw std::runtime_error("iSAM2 timing parameters are invalid");
    }
    if (isam2_relinearize_threshold_ <= 0.0) {
      throw std::runtime_error("isam2_relinearize_threshold must be positive");
    }
    if (isam2_factorization_ != "CHOLESKY" && isam2_factorization_ != "QR") {
      throw std::runtime_error("isam2_factorization must be CHOLESKY or QR");
    }
  }

  void process_once_impl()
  {
    const auto session = find_session_dir();
    if (!session) {
      if (!waiting_for_session_logged_) {
        RCLCPP_WARN(get_logger(), "Waiting for a mapping session under %s", session_dir_.c_str());
        waiting_for_session_logged_ = true;
      }
      return;
    }
    waiting_for_session_logged_ = false;

    if (!session_initialized_ || *session != active_session_dir_) {
      reset_session(*session);
    }

    const auto poses = load_poses(active_session_dir_, poses_file_);
    if (poses.empty()) {
      return;
    }
    const bool flush_delayed_loops = should_flush_delayed_loops(poses.size());

    gtsam::NonlinearFactorGraph new_factors;
    gtsam::Values new_values;
    const auto new_pose_count = add_new_poses(poses, new_factors, new_values);

    std::vector<LoopEdge> loaded_loops;
    const auto loop_path = resolve_path(active_session_dir_, loop_edges_file_);
    if (std::filesystem::exists(loop_path)) {
      loaded_loops = load_loop_edges(active_session_dir_, loop_edges_file_);
    }

    auto loop_filter_result = filter_loops_for_graph(loaded_loops, poses, loop_filter_config_);
    last_pruned_loops_ = std::move(loop_filter_result.pruned_loops);
    last_pending_loops_.clear();
    const auto new_loop_count = add_new_loops(
      loop_filter_result.active_loops, poses.back().id, flush_delayed_loops, new_factors);

    if (new_factors.empty() && new_values.empty()) {
      write_pruned_and_pending_outputs();
      return;
    }

    const bool force_relinearize = force_relinearize_on_loop_ && new_loop_count > 0;
    isam2_->update(new_factors, new_values, gtsam::FactorIndices(), boost::none, boost::none, boost::none,
      force_relinearize);
    for (int i = 0; i < extra_update_steps_; ++i) {
      isam2_->update();
    }
    optimized_values_ = isam2_->calculateEstimate();

    if (write_outputs_on_pose_update_ || new_loop_count > 0) {
      write_outputs();
    }

    RCLCPP_INFO(
      get_logger(),
      "iSAM2 updated: session=%s new_poses=%zu new_loops=%zu total_poses=%zu total_loops=%zu",
      active_session_dir_.string().c_str(), new_pose_count, new_loop_count,
      inserted_pose_ids_.size(), added_loops_.size());
  }

  std::optional<std::filesystem::path> find_session_dir() const
  {
    const auto configured = std::filesystem::path(session_dir_);
    if (!auto_select_latest_session_) {
      return configured;
    }

    if (std::filesystem::exists(resolve_path(configured, poses_file_))) {
      return configured;
    }
    if (!std::filesystem::exists(configured) || !std::filesystem::is_directory(configured)) {
      return std::nullopt;
    }

    std::optional<std::filesystem::path> best_path;
    std::filesystem::file_time_type best_time{};
    for (const auto & entry : std::filesystem::directory_iterator(configured)) {
      if (!entry.is_directory()) {
        continue;
      }
      const auto candidate = entry.path();
      const auto poses_path = resolve_path(candidate, poses_file_);
      if (!std::filesystem::exists(poses_path)) {
        continue;
      }

      const auto candidate_time = std::filesystem::last_write_time(poses_path);
      if (!best_path || candidate_time > best_time ||
        (candidate_time == best_time && candidate.filename().string() > best_path->filename().string()))
      {
        best_path = candidate;
        best_time = candidate_time;
      }
    }
    return best_path;
  }

  void reset_session(const std::filesystem::path & session)
  {
    active_session_dir_ = session;
    session_initialized_ = true;
    inserted_pose_ids_.clear();
    pose_records_by_id_.clear();
    added_loop_keys_.clear();
    added_loops_.clear();
    last_pruned_loops_.clear();
    last_pending_loops_.clear();
    optimized_values_.clear();
    last_pose_count_ = 0;
    last_pose_count_change_time_ = std::chrono::steady_clock::now();

    gtsam::ISAM2Params params;
    params.setRelinearizeThreshold(isam2_relinearize_threshold_);
    params.relinearizeSkip = isam2_relinearize_skip_;
    params.enablePartialRelinearizationCheck = isam2_enable_partial_relinearization_check_;
    params.setFactorization(isam2_factorization_);
    isam2_ = std::make_unique<gtsam::ISAM2>(params);

    RCLCPP_INFO(get_logger(), "iSAM2 session reset: %s", active_session_dir_.string().c_str());
  }

  std::size_t add_new_poses(
    const std::vector<PoseRecord> & poses,
    gtsam::NonlinearFactorGraph & new_factors,
    gtsam::Values & new_values)
  {
    const auto prior_noise = diagonal_pose_noise(
      noise_config_.prior_rpy_sigma_deg, noise_config_.prior_rpy_sigma_deg,
      noise_config_.prior_rpy_sigma_deg, noise_config_.prior_xyz_sigma_m,
      noise_config_.prior_xyz_sigma_m, noise_config_.prior_xyz_sigma_m);
    const auto odom_noise = diagonal_pose_noise(
      noise_config_.odom_rpy_sigma_deg, noise_config_.odom_rpy_sigma_deg,
      noise_config_.odom_rpy_sigma_deg, noise_config_.odom_xyz_sigma_m,
      noise_config_.odom_xyz_sigma_m, noise_config_.odom_xyz_sigma_m);

    std::size_t added = 0;
    for (std::size_t i = 0; i < poses.size(); ++i) {
      const auto & pose = poses[i];
      pose_records_by_id_[pose.id] = pose;
      if (inserted_pose_ids_.count(pose.id) > 0) {
        continue;
      }

      new_values.insert(key_for_id(pose.id), pose.pose);
      if (inserted_pose_ids_.empty()) {
        new_factors.emplace_shared<gtsam::PriorFactor<gtsam::Pose3>>(
          key_for_id(pose.id), pose.pose, prior_noise);
      } else {
        const auto previous = previous_inserted_pose(poses, i);
        if (!previous) {
          throw std::runtime_error("new pose has no previous inserted pose for odom factor");
        }
        const auto relative = previous->pose.between(pose.pose);
        new_factors.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(
          key_for_id(previous->id), key_for_id(pose.id), relative, odom_noise);
      }

      inserted_pose_ids_.insert(pose.id);
      ++added;
    }
    return added;
  }

  std::optional<PoseRecord> previous_inserted_pose(
    const std::vector<PoseRecord> & poses, const std::size_t current_index) const
  {
    for (std::size_t i = current_index; i > 0; --i) {
      const auto & candidate = poses[i - 1];
      if (inserted_pose_ids_.count(candidate.id) > 0) {
        return candidate;
      }
    }
    return std::nullopt;
  }

  bool should_flush_delayed_loops(const std::size_t pose_count)
  {
    const auto now = std::chrono::steady_clock::now();
    if (pose_count != last_pose_count_) {
      last_pose_count_ = pose_count;
      last_pose_count_change_time_ = now;
    }
    if (run_once_) {
      return true;
    }
    if (!flush_delayed_loops_on_idle_) {
      return false;
    }
    return std::chrono::duration<double>(now - last_pose_count_change_time_).count() >= idle_flush_sec_;
  }

  std::size_t add_new_loops(
    const std::vector<LoopEdge> & active_loops,
    const std::uint32_t latest_pose_id,
    const bool flush_delayed_loops,
    gtsam::NonlinearFactorGraph & new_factors)
  {
    const auto loop_noise = robust_huber_noise(
      diagonal_pose_noise(
        noise_config_.loop_rpy_sigma_deg, noise_config_.loop_rpy_sigma_deg,
        noise_config_.loop_rpy_sigma_deg, noise_config_.loop_xyz_sigma_m,
        noise_config_.loop_xyz_sigma_m, noise_config_.loop_xyz_sigma_m),
      noise_config_.loop_huber_k);

    std::size_t added = 0;
    for (const auto & loop : active_loops) {
      const auto key = loop_key(loop);
      if (added_loop_keys_.count(key) > 0) {
        continue;
      }
      if (!flush_delayed_loops &&
        latest_pose_id < loop.current_id + static_cast<std::uint32_t>(loop_add_delay_keyframes_))
      {
        last_pending_loops_.push_back({loop, "loop_add_delay"});
        continue;
      }
      if (inserted_pose_ids_.count(loop.current_id) == 0 || inserted_pose_ids_.count(loop.candidate_id) == 0) {
        last_pending_loops_.push_back({loop, "pose_not_inserted"});
        continue;
      }

      new_factors.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(
        key_for_id(loop.candidate_id), key_for_id(loop.current_id), loop.candidate_T_current, loop_noise);
      added_loop_keys_.insert(key);
      added_loops_.push_back(loop);
      ++added;
    }
    return added;
  }

  void write_outputs() const
  {
    write_poses();
    write_loop_file(used_loop_edges_file_, added_loops_);
    write_pruned_and_pending_outputs();
    write_residuals();
  }

  void write_poses() const
  {
    const auto output_path = resolve_path(active_session_dir_, output_poses_file_);
    std::ofstream out(output_path, std::ios::trunc);
    if (!out) {
      throw std::runtime_error("failed to write iSAM2 optimized poses: " + output_path.string());
    }

    out << "# index stamp pcd_path x y z qx qy qz qw\n";
    for (const auto & [id, record] : pose_records_by_id_) {
      if (inserted_pose_ids_.count(id) == 0 || !optimized_values_.exists(key_for_id(id))) {
        continue;
      }
      const auto pose = optimized_values_.at<gtsam::Pose3>(key_for_id(id));
      const auto t = pose.translation();
      const auto q = pose.rotation().toQuaternion();
      out << id << ' ' << std::fixed << std::setprecision(9) << record.stamp << ' '
          << record.pcd_path << ' ' << t.x() << ' ' << t.y() << ' ' << t.z() << ' '
          << q.x() << ' ' << q.y() << ' ' << q.z() << ' ' << q.w() << '\n';
    }
  }

  void write_loop_file(const std::string & file_name, const std::vector<LoopEdge> & loops) const
  {
    const auto output_path = resolve_path(active_session_dir_, file_name);
    std::ofstream out(output_path, std::ios::trunc);
    if (!out) {
      throw std::runtime_error("failed to write loop file: " + output_path.string());
    }

    out << "# current_id candidate_id tx ty tz qx qy qz qw fitness overlap sc_distance "
        << "yaw_diff_deg initial_yaw_deg yaw_correction_deg current_pcd candidate_pcd\n";
    for (const auto & loop : loops) {
      write_loop_edge_line(out, loop);
      out << '\n';
    }
  }

  void write_pruned_and_pending_outputs() const
  {
    write_reasoned_loop_file(pruned_loop_edges_file_, last_pruned_loops_);
    write_reasoned_loop_file(pending_loop_edges_file_, last_pending_loops_);
  }

  void write_reasoned_loop_file(const std::string & file_name, const std::vector<PrunedLoop> & loops) const
  {
    const auto output_path = resolve_path(active_session_dir_, file_name);
    std::ofstream out(output_path, std::ios::trunc);
    if (!out) {
      throw std::runtime_error("failed to write reasoned loop file: " + output_path.string());
    }

    out << "# reason current_id candidate_id tx ty tz qx qy qz qw fitness overlap sc_distance "
        << "yaw_diff_deg initial_yaw_deg yaw_correction_deg current_pcd candidate_pcd\n";
    for (const auto & item : loops) {
      out << item.reason << ' ';
      write_loop_edge_line(out, item.edge);
      out << '\n';
    }
  }

  void write_residuals() const
  {
    const auto output_path = resolve_path(active_session_dir_, residuals_file_);
    std::ofstream out(output_path, std::ios::trunc);
    if (!out) {
      throw std::runtime_error("failed to write iSAM2 loop residuals: " + output_path.string());
    }

    out << "# current_id candidate_id residual_translation_m residual_rotation_deg residual_total_norm "
        << "fitness overlap sc_distance yaw_correction_deg current_pcd candidate_pcd\n";
    const auto residuals = calculate_residuals(added_loops_, optimized_values_);
    for (const auto & residual : residuals) {
      out << residual.edge.current_id << ' ' << residual.edge.candidate_id << ' '
          << std::fixed << std::setprecision(6)
          << residual.translation_m << ' ' << residual.rotation_deg << ' ' << residual.total_norm << ' '
          << residual.edge.fitness << ' ' << residual.edge.overlap << ' ' << residual.edge.sc_distance << ' '
          << residual.edge.yaw_correction_deg << ' ' << residual.edge.current_pcd << ' '
          << residual.edge.candidate_pcd << '\n';
    }
  }

  std::string session_dir_;
  bool auto_select_latest_session_{true};
  std::string poses_file_;
  std::string loop_edges_file_;
  std::string output_poses_file_;
  std::string used_loop_edges_file_;
  std::string pruned_loop_edges_file_;
  std::string pending_loop_edges_file_;
  std::string residuals_file_;

  double update_period_sec_{0.50};
  bool run_once_{false};
  int loop_add_delay_keyframes_{15};
  bool flush_delayed_loops_on_idle_{true};
  double idle_flush_sec_{3.0};
  int extra_update_steps_{1};
  bool force_relinearize_on_loop_{true};
  bool write_outputs_on_pose_update_{true};

  double isam2_relinearize_threshold_{0.01};
  int isam2_relinearize_skip_{1};
  bool isam2_enable_partial_relinearization_check_{false};
  std::string isam2_factorization_{"CHOLESKY"};

  PoseGraphNoiseConfig noise_config_;
  LoopFilterConfig loop_filter_config_;

  rclcpp::TimerBase::SharedPtr timer_;
  bool waiting_for_session_logged_{false};
  bool session_initialized_{false};
  std::filesystem::path active_session_dir_;
  std::unique_ptr<gtsam::ISAM2> isam2_;
  gtsam::Values optimized_values_;
  std::set<std::uint32_t> inserted_pose_ids_;
  std::map<std::uint32_t, PoseRecord> pose_records_by_id_;
  std::set<std::string> added_loop_keys_;
  std::vector<LoopEdge> added_loops_;
  std::vector<PrunedLoop> last_pruned_loops_;
  std::vector<PrunedLoop> last_pending_loops_;
  std::size_t last_pose_count_{0};
  std::chrono::steady_clock::time_point last_pose_count_change_time_{std::chrono::steady_clock::now()};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ISAM2OptimizerOnlineNode>();
  if (node->run_once_mode()) {
    node->process_once();
  } else {
    rclcpp::spin(node);
  }
  rclcpp::shutdown();
  return 0;
}
