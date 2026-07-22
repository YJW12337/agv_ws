#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>

#include <Eigen/Geometry>

#include <Scancontext/Scancontext.h>
#include <fastlio_loop_backend/msg/keyframe.hpp>
#include <fastlio_loop_backend/msg/loop_candidate.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <rclcpp/rclcpp.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <limits>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

namespace
{
using RawPoint = pcl::PointXYZINormal;
using RawCloud = pcl::PointCloud<RawPoint>;
using ScCloud = pcl::PointCloud<SCPointType>;

constexpr double kPi = 3.14159265358979323846;

struct CandidateRecord
{
  std::uint32_t id{0};
  std::string pcd_path;
  std::size_t nonzero_bins{0};
  double x{0.0};
  double y{0.0};
};

struct MatchResult
{
  bool valid{false};
  std::uint32_t candidate_id{0};
  double yaw_diff_deg{0.0};
  double distance{std::numeric_limits<double>::infinity()};
  int valid_sectors{0};
  std::string candidate_pcd_path;
};

struct OfflineKeyframeRecord
{
  std::uint32_t id{0};
  std::string pcd_path;
  geometry_msgs::msg::Pose pose;
};

Eigen::Quaternionf orientation_from_pose(const geometry_msgs::msg::Pose & pose)
{
  Eigen::Quaternionf q{
    static_cast<float>(pose.orientation.w),
    static_cast<float>(pose.orientation.x),
    static_cast<float>(pose.orientation.y),
    static_cast<float>(pose.orientation.z)};
  if (q.norm() < std::numeric_limits<float>::epsilon()) {
    return Eigen::Quaternionf::Identity();
  }
  q.normalize();
  return q;
}

int axis_index(const std::string & axis)
{
  if (axis == "x") {
    return 0;
  }
  if (axis == "y") {
    return 1;
  }
  if (axis == "z") {
    return 2;
  }
  throw std::runtime_error("axis name must be x, y or z");
}

float axis_sign(const double sign)
{
  return sign >= 0.0 ? 1.0f : -1.0f;
}

Eigen::Matrix3f input_to_internal_matrix(
  const std::string & source_forward_axis,
  const double source_forward_sign,
  const std::string & source_left_axis,
  const double source_left_sign,
  const std::string & source_up_axis,
  const double source_up_sign)
{
  Eigen::Matrix3f remap = Eigen::Matrix3f::Zero();
  remap(0, axis_index(source_forward_axis)) = axis_sign(source_forward_sign);
  remap(1, axis_index(source_left_axis)) = axis_sign(source_left_sign);
  remap(2, axis_index(source_up_axis)) = axis_sign(source_up_sign);
  if (std::abs(remap.determinant()) < 0.5f) {
    throw std::runtime_error("source axes must use x/y/z exactly once");
  }
  return remap;
}

Eigen::Matrix3f scan_context_projection_rotation(
  const geometry_msgs::msg::Pose & pose,
  const Eigen::Matrix3f & input_to_internal)
{
  const Eigen::Matrix3f body_to_world_input = orientation_from_pose(pose).toRotationMatrix();
  const Eigen::Matrix3f body_to_world =
    input_to_internal * body_to_world_input * input_to_internal.inverse();
  const float yaw = std::atan2(body_to_world(1, 0), body_to_world(0, 0));
  const Eigen::Matrix3f world_to_heading =
    Eigen::AngleAxisf(-yaw, Eigen::Vector3f::UnitZ()).toRotationMatrix();
  return world_to_heading * body_to_world * input_to_internal;
}

double normalize_degrees(double angle)
{
  while (angle > 180.0) {
    angle -= 360.0;
  }
  while (angle <= -180.0) {
    angle += 360.0;
  }
  return angle;
}

double rad_to_deg(const double radians)
{
  return radians * 180.0 / kPi;
}

std::string make_descriptor_name(const std::uint32_t index)
{
  std::ostringstream out;
  out << std::setw(6) << std::setfill('0') << index << ".txt";
  return out.str();
}

std::size_t descriptor_nonzero_bins(const Eigen::MatrixXd & descriptor)
{
  std::size_t count = 0;
  for (int row = 0; row < descriptor.rows(); ++row) {
    for (int col = 0; col < descriptor.cols(); ++col) {
      if (std::abs(descriptor(row, col)) > 1e-6) {
        ++count;
      }
    }
  }
  return count;
}

}  // namespace

class ScanContextNode final : public rclcpp::Node
{
public:
  ScanContextNode()
  : Node("scan_context_node")
  {
    offline_mode_ = declare_parameter<bool>("offline_mode", false);
    session_dir_param_ = declare_parameter<std::string>("session_dir", "");
    poses_file_ = declare_parameter<std::string>("poses_file", "poses_raw.txt");
    keyframe_topic_ = declare_parameter<std::string>("keyframe_topic", "/fastlio_loop/keyframe");
    loop_candidate_topic_ =
      declare_parameter<std::string>("loop_candidate_topic", "/fastlio_loop/loop_candidate");

    num_rings_ = declare_parameter<int>("num_rings", 20);
    num_sectors_ = declare_parameter<int>("num_sectors", 60);
    min_radius_m_ = declare_parameter<double>("min_radius_m", 1.0);
    max_radius_m_ = declare_parameter<double>("max_radius_m", 80.0);
    height_offset_m_ = declare_parameter<double>("height_offset_m", 0.0);
    level_cloud_ = declare_parameter<bool>("level_cloud", true);
    descriptor_min_z_m_ = declare_parameter<double>("descriptor_min_z_m", -1.0);
    descriptor_max_z_m_ = declare_parameter<double>("descriptor_max_z_m", 10.0);
    suppress_dominant_ceiling_ = declare_parameter<bool>("suppress_dominant_ceiling", true);
    ceiling_min_z_m_ = declare_parameter<double>("ceiling_min_z_m", 1.8);
    ceiling_histogram_bin_m_ = declare_parameter<double>("ceiling_histogram_bin_m", 0.10);
    ceiling_dominant_ratio_ = declare_parameter<double>("ceiling_dominant_ratio", 0.50);
    ceiling_min_points_ = declare_parameter<int>("ceiling_min_points", 500);
    ceiling_removal_half_width_m_ =
      declare_parameter<double>("ceiling_removal_half_width_m", 0.15);
    source_forward_axis_ = declare_parameter<std::string>("source_forward_axis", "z");
    source_left_axis_ = declare_parameter<std::string>("source_left_axis", "x");
    source_up_axis_ = declare_parameter<std::string>("source_up_axis", "y");
    source_forward_sign_ = declare_parameter<double>("source_forward_sign", 1.0);
    source_left_sign_ = declare_parameter<double>("source_left_sign", 1.0);
    source_up_sign_ = declare_parameter<double>("source_up_sign", 1.0);
    // 兼容旧参数名；实际转换使用显式 forward/left/up 三轴。
    input_vertical_axis_ = declare_parameter<std::string>("input_vertical_axis", "z");
    input_lateral_axis_sign_ = declare_parameter<double>("input_lateral_axis_sign", -1.0);

    exclude_recent_num_ = declare_parameter<int>("exclude_recent_num", 30);
    distance_threshold_ = declare_parameter<double>("distance_threshold", 0.25);
    top_k_candidates_ = declare_parameter<int>("top_k_candidates", 5);
    num_candidates_from_tree_ = declare_parameter<int>("num_candidates_from_tree", 10);
    search_ratio_ = declare_parameter<double>("search_ratio", 0.1);
    tree_making_period_ = declare_parameter<int>("tree_making_period", 50);
    min_descriptor_nonzero_bins_ = declare_parameter<int>("min_descriptor_nonzero_bins", 50);
    min_match_valid_sectors_ = declare_parameter<int>("min_match_valid_sectors", 6);
    candidate_min_id_separation_ = declare_parameter<int>("candidate_min_id_separation", 15);
    candidate_min_spatial_separation_m_ =
      declare_parameter<double>("candidate_min_spatial_separation_m", 2.0);
    uniqueness_min_distance_gap_ =
      declare_parameter<double>("uniqueness_min_distance_gap", 0.02);
    uniqueness_max_distance_ratio_ =
      declare_parameter<double>("uniqueness_max_distance_ratio", 0.90);
    reject_ambiguous_candidates_ =
      declare_parameter<bool>("reject_ambiguous_candidates", false);
    save_descriptors_ = declare_parameter<bool>("save_descriptors", true);
    descriptor_dir_name_ = declare_parameter<std::string>("descriptor_dir_name", "sc_descriptors");
    write_loop_edges_ = declare_parameter<bool>("write_loop_edges", true);
    loop_edges_file_ = declare_parameter<std::string>("loop_edges_file", "loop_edges.txt");
    overwrite_loop_edges_ = declare_parameter<bool>("overwrite_loop_edges", false);
    write_debug_stats_ = declare_parameter<bool>("write_debug_stats", true);
    debug_stats_file_ = declare_parameter<std::string>("debug_stats_file", "sc_debug_stats.csv");
    publish_loop_candidates_ = declare_parameter<bool>("publish_loop_candidates", true);

    validate_parameters();
    input_to_internal_ = input_to_internal_matrix(
      source_forward_axis_, source_forward_sign_,
      source_left_axis_, source_left_sign_,
      source_up_axis_, source_up_sign_);
    sc_config_ = make_sc_config();
    reset_scan_context_manager();

    if (!offline_mode_) {
      keyframe_sub_ = create_subscription<fastlio_loop_backend::msg::Keyframe>(
        keyframe_topic_, rclcpp::QoS(20),
        std::bind(&ScanContextNode::keyframe_callback, this, std::placeholders::_1));
    }
    if (publish_loop_candidates_ && !offline_mode_) {
      loop_candidate_pub_ = create_publisher<fastlio_loop_backend::msg::LoopCandidate>(
        loop_candidate_topic_, rclcpp::QoS(50));
    }

    RCLCPP_INFO(
      get_logger(),
      "Scan Context detector using Positioning_Module: mode=%s keyframes=%s candidates=%s "
      "rings=%d sectors=%d radius=[%.1f, %.1f] tree_candidates=%d top_k=%d threshold=%.3f "
      "valid_sectors=%d uniqueness=(gap:%.3f ratio:%.3f) level_cloud=%s "
      "axes=(forward:%s left:%s up:%s)",
      offline_mode_ ? "offline" : "online",
      keyframe_topic_.c_str(), publish_loop_candidates_ ? loop_candidate_topic_.c_str() : "disabled",
      num_rings_, num_sectors_, min_radius_m_, max_radius_m_, num_candidates_from_tree_,
      top_k_candidates_, distance_threshold_, min_match_valid_sectors_,
      uniqueness_min_distance_gap_, uniqueness_max_distance_ratio_, level_cloud_ ? "true" : "false",
      source_forward_axis_.c_str(), source_left_axis_.c_str(), source_up_axis_.c_str());
  }

  bool offline_mode() const
  {
    return offline_mode_;
  }

  void run_offline()
  {
    if (session_dir_param_.empty()) {
      throw std::runtime_error("offline_mode requires session_dir");
    }

    ensure_session(session_dir_param_);
    const auto records = load_offline_keyframes();
    if (records.empty()) {
      throw std::runtime_error("poses file has no keyframes");
    }

    std::size_t processed = 0;
    for (const auto & record : records) {
      RawCloud cloud;
      const auto pcd_path = resolve_session_path(record.pcd_path);
      if (pcl::io::loadPCDFile<RawPoint>(pcd_path.string(), cloud) != 0) {
        RCLCPP_WARN(get_logger(), "Skip keyframe %u, failed to load %s", record.id, pcd_path.string().c_str());
        continue;
      }
      process_keyframe(record.id, record.pcd_path, record.pose, cloud, nullptr);
      ++processed;
      if (processed % 50 == 0 || processed == records.size()) {
        RCLCPP_INFO(get_logger(), "Offline SC processed %zu/%zu keyframes", processed, records.size());
      }
    }

    RCLCPP_INFO(
      get_logger(), "Offline Scan Context finished: processed=%zu database=%zu loop_edges=%s",
      processed, records_.size(), loop_edges_path_.string().c_str());
  }

private:
  void validate_parameters() const
  {
    if (num_rings_ <= 0 || num_sectors_ <= 0) {
      throw std::runtime_error("num_rings and num_sectors must be positive");
    }
    if (max_radius_m_ <= min_radius_m_) {
      throw std::runtime_error("max_radius_m must be larger than min_radius_m");
    }
    if (descriptor_max_z_m_ <= descriptor_min_z_m_) {
      throw std::runtime_error("descriptor_max_z_m must be larger than descriptor_min_z_m");
    }
    if (ceiling_histogram_bin_m_ <= 0.0 || ceiling_dominant_ratio_ <= 0.0 ||
      ceiling_dominant_ratio_ > 1.0 || ceiling_min_points_ < 0 ||
      ceiling_removal_half_width_m_ < 0.0)
    {
      throw std::runtime_error("ceiling suppression parameters are invalid");
    }
    if (exclude_recent_num_ < 0) {
      throw std::runtime_error("exclude_recent_num must be non-negative");
    }
    if (distance_threshold_ <= 0.0) {
      throw std::runtime_error("distance_threshold must be positive");
    }
    if (top_k_candidates_ <= 0 || num_candidates_from_tree_ <= 0) {
      throw std::runtime_error("candidate counts must be positive");
    }
    if (top_k_candidates_ > num_candidates_from_tree_) {
      throw std::runtime_error("top_k_candidates must be <= num_candidates_from_tree");
    }
    if (search_ratio_ <= 0.0 || search_ratio_ > 1.0) {
      throw std::runtime_error("search_ratio must be in (0, 1]");
    }
    if (tree_making_period_ <= 0) {
      throw std::runtime_error("tree_making_period must be positive");
    }
    if (min_descriptor_nonzero_bins_ < 0 || min_match_valid_sectors_ < 0) {
      throw std::runtime_error("descriptor sparsity filter parameters must be non-negative");
    }
    if (min_match_valid_sectors_ > num_sectors_) {
      throw std::runtime_error("min_match_valid_sectors must be <= num_sectors");
    }
    if (candidate_min_id_separation_ < 0 || candidate_min_spatial_separation_m_ < 0.0) {
      throw std::runtime_error("candidate diversity thresholds must be non-negative");
    }
    if (uniqueness_min_distance_gap_ < 0.0) {
      throw std::runtime_error("uniqueness_min_distance_gap must be non-negative");
    }
    if (uniqueness_max_distance_ratio_ <= 0.0 || uniqueness_max_distance_ratio_ > 1.0) {
      throw std::runtime_error("uniqueness_max_distance_ratio must be in (0, 1]");
    }
    if (std::abs(source_forward_sign_) < std::numeric_limits<double>::epsilon() ||
      std::abs(source_left_sign_) < std::numeric_limits<double>::epsilon() ||
      std::abs(source_up_sign_) < std::numeric_limits<double>::epsilon())
    {
      throw std::runtime_error("source axis signs must be non-zero");
    }
    (void)input_to_internal_matrix(
      source_forward_axis_, source_forward_sign_,
      source_left_axis_, source_left_sign_,
      source_up_axis_, source_up_sign_);
    if (descriptor_dir_name_.empty()) {
      throw std::runtime_error("descriptor_dir_name must not be empty");
    }
    if (write_loop_edges_ && loop_edges_file_.empty()) {
      throw std::runtime_error("loop_edges_file must not be empty");
    }
    if (write_debug_stats_ && debug_stats_file_.empty()) {
      throw std::runtime_error("debug_stats_file must not be empty");
    }
  }

  SCManagerConfig make_sc_config() const
  {
    SCManagerConfig config;
    config.lidar_height = height_offset_m_;
    config.num_rings = num_rings_;
    config.num_sectors = num_sectors_;
    config.max_radius = max_radius_m_;
    config.exclude_recent_num = exclude_recent_num_;
    config.num_candidates_from_tree = num_candidates_from_tree_;
    config.top_k_candidates = top_k_candidates_;
    config.min_match_valid_sectors = min_match_valid_sectors_;
    config.search_ratio = search_ratio_;
    config.distance_threshold = distance_threshold_;
    config.tree_making_period = tree_making_period_;
    return config;
  }

  void reset_scan_context_manager()
  {
    sc_manager_ = std::make_unique<SCManager>(sc_config_);
  }

  void keyframe_callback(const fastlio_loop_backend::msg::Keyframe::SharedPtr msg)
  {
    ensure_session(msg->session_dir);

    RawCloud cloud;
    pcl::fromROSMsg(msg->cloud, cloud);
    if (cloud.empty()) {
      RCLCPP_WARN(get_logger(), "Skip empty keyframe %u", msg->id);
      return;
    }

    process_keyframe(msg->id, msg->pcd_path, msg->pose, cloud, msg.get());
  }

  void process_keyframe(
    const std::uint32_t id,
    const std::string & pcd_path,
    const geometry_msgs::msg::Pose & pose,
    const RawCloud & raw_cloud,
    const fastlio_loop_backend::msg::Keyframe * source_msg)
  {
    if (!sc_manager_) {
      reset_scan_context_manager();
    }

    auto sc_cloud = convert_to_scan_context_cloud(raw_cloud, pose);
    if (sc_cloud.empty()) {
      RCLCPP_DEBUG(get_logger(), "Skip keyframe %u: converted SC cloud is empty", id);
      return;
    }

    Eigen::MatrixXd descriptor = sc_manager_->makeScancontext(sc_cloud);
    if (save_descriptors_) {
      save_descriptor(id, descriptor);
    }

    const auto nonzero_bins = descriptor_nonzero_bins(descriptor);
    if (nonzero_bins < static_cast<std::size_t>(min_descriptor_nonzero_bins_)) {
      RCLCPP_DEBUG(
        get_logger(), "Skip sparse SC descriptor: keyframe=%u nonzero_bins=%zu threshold=%d",
        id, nonzero_bins, min_descriptor_nonzero_bins_);
      return;
    }

    sc_manager_->saveScancontextAndKeys(std::move(descriptor));
    const Eigen::Vector3f internal_position = input_to_internal_ * Eigen::Vector3f{
      static_cast<float>(pose.position.x),
      static_cast<float>(pose.position.y),
      static_cast<float>(pose.position.z)};
    records_.push_back(CandidateRecord{
      id, pcd_path, nonzero_bins, internal_position.x(), internal_position.y()});

    // 先取回全部 KNN 重排结果，再按历史 ID 与空间位置折叠同一区域的相邻关键帧。
    const auto detections = sc_manager_->rankLoopClosureCandidates(
      static_cast<std::size_t>(num_candidates_from_tree_));
    if (detections.empty()) {
      RCLCPP_DEBUG(get_logger(), "No SC candidate for keyframe %u", id);
      write_debug_stat(id, 0, nullptr, matches_no_second_, false, "no_searchable_history");
      return;
    }

    std::vector<const CandidateRecord *> selected_records;
    std::vector<MatchResult> matches;
    selected_records.reserve(static_cast<std::size_t>(top_k_candidates_));
    matches.reserve(static_cast<std::size_t>(top_k_candidates_));
    for (std::size_t raw_rank = 0; raw_rank < detections.size(); ++raw_rank) {
      const auto & detection = detections[raw_rank];
      if (detection.loop_id < 0 ||
        static_cast<std::size_t>(detection.loop_id) >= records_.size())
      {
        RCLCPP_WARN(
          get_logger(), "Skip invalid SC candidate index: current=%u index=%d database=%zu",
          id, detection.loop_id, records_.size());
        continue;
      }

      const auto & candidate = records_[static_cast<std::size_t>(detection.loop_id)];
      MatchResult match;
      match.valid = true;
      match.candidate_id = candidate.id;
      match.yaw_diff_deg = normalize_degrees(
        rad_to_deg(static_cast<double>(detection.yaw_diff_rad)));
      match.distance = detection.distance;
      match.valid_sectors = detection.valid_sectors;
      match.candidate_pcd_path = candidate.pcd_path;

      if (match.valid_sectors < min_match_valid_sectors_) {
        write_debug_stat(
          id, raw_rank + 1, &match, matches_no_second_, false, "insufficient_valid_sectors");
        continue;
      }
      if (!std::isfinite(match.distance)) {
        write_debug_stat(
          id, raw_rank + 1, &match, matches_no_second_, false, "invalid_distance");
        continue;
      }
      matches.push_back(std::move(match));
      if (!is_diverse_candidate(candidate, selected_records)) {
        write_debug_stat(
          id, raw_rank + 1, &matches.back(), matches_no_second_, false,
          "duplicate_historical_region");
        matches.pop_back();
        continue;
      }
      selected_records.push_back(&candidate);
      if (matches.size() >= static_cast<std::size_t>(top_k_candidates_)) {
        break;
      }
    }

    if (matches.empty()) {
      RCLCPP_DEBUG(get_logger(), "No spatially diverse SC candidate for keyframe %u", id);
      return;
    }

    if (matches.front().distance >= distance_threshold_) {
      for (std::size_t rank = 0; rank < matches.size(); ++rank) {
        write_debug_stat(
          id, rank + 1, &matches[rank], matches, false, "distance_threshold");
      }
      return;
    }

    const bool ambiguous = !passes_uniqueness_gate(matches);
    if (ambiguous) {
      const double gap = matches[1].distance - matches[0].distance;
      const double ratio = matches[0].distance /
        std::max(matches[1].distance, std::numeric_limits<double>::epsilon());
      RCLCPP_INFO(
        get_logger(),
        "Ambiguous SC candidates: current=%u best=%u/%.3f second=%u/%.3f "
        "gap=%.3f ratio=%.3f action=%s",
        id, matches[0].candidate_id, matches[0].distance,
        matches[1].candidate_id, matches[1].distance, gap, ratio,
        reject_ambiguous_candidates_ ? "reject" : "forward_top_k");
      if (reject_ambiguous_candidates_) {
        for (std::size_t rank = 0; rank < matches.size(); ++rank) {
          write_debug_stat(
            id, rank + 1, &matches[rank], matches, false, "ambiguous_best_second");
        }
        return;
      }
    }

    for (std::size_t rank = 0; rank < matches.size(); ++rank) {
      const auto & match = matches[rank];
      if (match.distance >= distance_threshold_) {
        write_debug_stat(id, rank + 1, &match, matches, false, "distance_threshold");
        continue;
      }
      RCLCPP_INFO(
        get_logger(),
        "Loop candidate: current=%u candidate=%u rank=%zu/%zu yaw_diff=%.1f deg "
        "sc_distance=%.3f valid_sectors=%d source=Positioning_Module",
        id, match.candidate_id, rank + 1, matches.size(), match.yaw_diff_deg,
        match.distance, match.valid_sectors);
      write_debug_stat(
        id, rank + 1, &match, matches, true,
        ambiguous ? "ambiguous_forwarded" : "accepted");
      if (write_loop_edges_) {
        write_loop_edge(id, pcd_path, match);
      }
      if (source_msg && publish_loop_candidates_) {
        publish_loop_candidate(*source_msg, match);
      }
    }
  }

  bool is_diverse_candidate(
    const CandidateRecord & candidate,
    const std::vector<const CandidateRecord *> & selected) const
  {
    for (const auto * previous : selected) {
      const auto id_delta = static_cast<std::uint64_t>(
        candidate.id > previous->id ? candidate.id - previous->id : previous->id - candidate.id);
      const double spatial_delta = std::hypot(candidate.x - previous->x, candidate.y - previous->y);
      const bool id_separated =
        candidate_min_id_separation_ <= 0 ||
        id_delta >= static_cast<std::uint64_t>(candidate_min_id_separation_);
      const bool spatially_separated =
        candidate_min_spatial_separation_m_ <= 0.0 ||
        spatial_delta >= candidate_min_spatial_separation_m_;
      // 任一维度仍接近，都视作同一历史区域，只保留其中距离最小的一帧。
      if (!id_separated || !spatially_separated) {
        return false;
      }
    }
    return true;
  }

  bool passes_uniqueness_gate(const std::vector<MatchResult> & matches) const
  {
    if (matches.size() < 2) {
      return true;
    }

    const bool gap_enabled = uniqueness_min_distance_gap_ > 0.0;
    const bool ratio_enabled = uniqueness_max_distance_ratio_ < 1.0;
    if (!gap_enabled && !ratio_enabled) {
      return true;
    }

    const double gap = matches[1].distance - matches[0].distance;
    const double ratio = matches[0].distance /
      std::max(matches[1].distance, std::numeric_limits<double>::epsilon());
    const bool clear_by_gap = gap_enabled && gap >= uniqueness_min_distance_gap_;
    const bool clear_by_ratio = ratio_enabled && ratio <= uniqueness_max_distance_ratio_;
    // 绝对差值或相对比值至少有一个明确拉开，才认为 best 不是重复走廊中的随机胜者。
    return clear_by_gap || clear_by_ratio;
  }

  void write_debug_stat(
    const std::uint32_t current_id,
    const std::size_t rank,
    const MatchResult * match,
    const std::vector<MatchResult> & diverse_matches,
    const bool accepted,
    const std::string & reason)
  {
    if (!debug_stats_stream_) {
      return;
    }

    const bool has_second_region = diverse_matches.size() >= 2;
    const double second_distance = has_second_region ?
      diverse_matches[1].distance : std::numeric_limits<double>::quiet_NaN();
    const double distance_gap = has_second_region ?
      diverse_matches[1].distance - diverse_matches[0].distance :
      std::numeric_limits<double>::quiet_NaN();
    const double distance_ratio = has_second_region ?
      diverse_matches[0].distance /
      std::max(diverse_matches[1].distance, std::numeric_limits<double>::epsilon()) :
      std::numeric_limits<double>::quiet_NaN();

    debug_stats_stream_ << current_id << ',' << rank << ',';
    if (match) {
      debug_stats_stream_ << match->candidate_id << ',' << std::fixed << std::setprecision(6)
                          << match->distance << ',' << match->valid_sectors << ',';
    } else {
      debug_stats_stream_ << "-1,nan,0,";
    }
    debug_stats_stream_ << second_distance << ',' << distance_gap << ',' << distance_ratio << ','
                        << (accepted ? 1 : 0) << ',' << reason << '\n';
    debug_stats_stream_.flush();
  }

  ScCloud convert_to_scan_context_cloud(
    const RawCloud & raw_cloud,
    const geometry_msgs::msg::Pose & pose) const
  {
    const Eigen::Matrix3f body_to_sc =
      level_cloud_ ? scan_context_projection_rotation(pose, input_to_internal_) : input_to_internal_;

    struct ProjectedPoint
    {
      Eigen::Vector3f xyz;
      float intensity{0.0F};
    };
    std::vector<ProjectedPoint> projected;
    projected.reserve(raw_cloud.size());
    for (const auto & point : raw_cloud.points) {
      if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
        continue;
      }
      const Eigen::Vector3f local = body_to_sc * Eigen::Vector3f{point.x, point.y, point.z};
      if (local.z() < descriptor_min_z_m_ || local.z() > descriptor_max_z_m_) {
        continue;
      }
      const double radius = std::hypot(static_cast<double>(local.x()), static_cast<double>(local.y()));
      if (radius < min_radius_m_ || radius >= max_radius_m_) {
        continue;
      }
      projected.push_back(ProjectedPoint{local, point.intensity});
    }

    // 只在高处出现非常集中的高度峰时把它判为天花板。相比固定 z 上限，这不会删除
    // 挑高大厅、楼梯或室外场景中的高结构，也能避免约 2.6m 天花板主导 max-height SC。
    double dominant_ceiling_z = std::numeric_limits<double>::quiet_NaN();
    if (suppress_dominant_ceiling_) {
      std::unordered_map<int, std::size_t> height_bins;
      std::size_t high_point_count = 0;
      for (const auto & point : projected) {
        if (point.xyz.z() < ceiling_min_z_m_) {
          continue;
        }
        const int bin = static_cast<int>(std::llround(point.xyz.z() / ceiling_histogram_bin_m_));
        ++height_bins[bin];
        ++high_point_count;
      }

      int dominant_bin = 0;
      std::size_t dominant_count = 0;
      for (const auto & [bin, count] : height_bins) {
        if (count > dominant_count) {
          dominant_bin = bin;
          dominant_count = count;
        }
      }
      const double dominant_ratio = high_point_count > 0 ?
        static_cast<double>(dominant_count) / static_cast<double>(high_point_count) : 0.0;
      if (dominant_count >= static_cast<std::size_t>(ceiling_min_points_) &&
        dominant_ratio >= ceiling_dominant_ratio_)
      {
        dominant_ceiling_z = static_cast<double>(dominant_bin) * ceiling_histogram_bin_m_;
      }
    }

    ScCloud output;
    output.reserve(projected.size());
    for (const auto & point : projected) {
      if (std::isfinite(dominant_ceiling_z) &&
        std::abs(static_cast<double>(point.xyz.z()) - dominant_ceiling_z) <=
        ceiling_removal_half_width_m_)
      {
        continue;
      }
      SCPointType sc_point;
      sc_point.x = point.xyz.x();
      sc_point.y = point.xyz.y();
      sc_point.z = point.xyz.z();
      sc_point.intensity = point.intensity;
      output.push_back(sc_point);
    }
    output.width = static_cast<std::uint32_t>(output.size());
    output.height = 1;
    output.is_dense = false;
    return output;
  }

  void ensure_session(const std::string & session_dir)
  {
    const auto resolved_session = session_dir.empty() ? std::filesystem::path(".") : std::filesystem::path(session_dir);
    if (resolved_session == session_dir_) {
      return;
    }

    session_dir_ = resolved_session;
    descriptor_dir_ = session_dir_ / descriptor_dir_name_;
    loop_edges_path_ = resolve_session_path(loop_edges_file_);
    debug_stats_path_ = resolve_session_path(debug_stats_file_);
    std::filesystem::create_directories(descriptor_dir_);
    records_.clear();
    reset_scan_context_manager();

    if (write_loop_edges_) {
      const bool needs_header =
        overwrite_loop_edges_ || !std::filesystem::exists(loop_edges_path_) ||
        std::filesystem::file_size(loop_edges_path_) == 0;
      loop_edges_stream_.close();
      const auto open_mode = overwrite_loop_edges_ ? (std::ios::out | std::ios::trunc) : (std::ios::out | std::ios::app);
      loop_edges_stream_.open(loop_edges_path_, open_mode);
      if (!loop_edges_stream_) {
        throw std::runtime_error("failed to open " + loop_edges_path_.string());
      }
      if (needs_header) {
        loop_edges_stream_ << "# current_id candidate_id yaw_diff_deg sc_distance current_pcd candidate_pcd\n";
        loop_edges_stream_.flush();
      }
    }

    if (write_debug_stats_) {
      const bool needs_header =
        overwrite_loop_edges_ || !std::filesystem::exists(debug_stats_path_) ||
        std::filesystem::file_size(debug_stats_path_) == 0;
      debug_stats_stream_.close();
      const auto open_mode = overwrite_loop_edges_ ?
        (std::ios::out | std::ios::trunc) : (std::ios::out | std::ios::app);
      debug_stats_stream_.open(debug_stats_path_, open_mode);
      if (!debug_stats_stream_) {
        throw std::runtime_error("failed to open " + debug_stats_path_.string());
      }
      if (needs_header) {
        debug_stats_stream_ <<
          "current_id,rank,candidate_id,distance,valid_sectors,second_region_distance,"
          "best_second_gap,best_second_ratio,accepted,reason\n";
        debug_stats_stream_.flush();
      }
    }

    RCLCPP_INFO(get_logger(), "Scan Context session: %s", session_dir_.string().c_str());
  }

  std::filesystem::path resolve_session_path(const std::string & path) const
  {
    const std::filesystem::path candidate(path);
    if (candidate.is_absolute()) {
      return candidate;
    }
    return session_dir_ / candidate;
  }

  std::vector<OfflineKeyframeRecord> load_offline_keyframes() const
  {
    const auto poses_path = resolve_session_path(poses_file_);
    std::ifstream in(poses_path);
    if (!in) {
      throw std::runtime_error("failed to open poses file: " + poses_path.string());
    }

    std::vector<OfflineKeyframeRecord> records;
    std::string line;
    while (std::getline(in, line)) {
      if (line.empty() || line.front() == '#') {
        continue;
      }

      std::istringstream row(line);
      OfflineKeyframeRecord record;
      double stamp_sec = 0.0;
      double x = 0.0;
      double y = 0.0;
      double z = 0.0;
      double qx = 0.0;
      double qy = 0.0;
      double qz = 0.0;
      double qw = 1.0;
      if (!(row >> record.id >> stamp_sec >> record.pcd_path >> x >> y >> z >> qx >> qy >> qz >> qw)) {
        RCLCPP_WARN(get_logger(), "Skip malformed pose row: %s", line.c_str());
        continue;
      }
      record.pose.position.x = x;
      record.pose.position.y = y;
      record.pose.position.z = z;
      record.pose.orientation.x = qx;
      record.pose.orientation.y = qy;
      record.pose.orientation.z = qz;
      record.pose.orientation.w = qw;
      records.push_back(std::move(record));
    }

    std::sort(records.begin(), records.end(), [](const auto & lhs, const auto & rhs) {
      return lhs.id < rhs.id;
    });
    return records;
  }

  void save_descriptor(const std::uint32_t id, const Eigen::MatrixXd & descriptor) const
  {
    const auto path = descriptor_dir_ / make_descriptor_name(id);
    std::ofstream out(path);
    if (!out) {
      throw std::runtime_error("failed to open " + path.string());
    }

    out << "# rings " << descriptor.rows() << " sectors " << descriptor.cols() << "\n";
    out << std::fixed << std::setprecision(6);
    for (int ring = 0; ring < descriptor.rows(); ++ring) {
      for (int sector = 0; sector < descriptor.cols(); ++sector) {
        if (sector > 0) {
          out << ' ';
        }
        out << descriptor(ring, sector);
      }
      out << '\n';
    }
  }

  void write_loop_edge(
    const std::uint32_t current_id,
    const std::string & current_pcd_path,
    const MatchResult & match)
  {
    if (!loop_edges_stream_) {
      return;
    }
    loop_edges_stream_ << current_id << ' ' << match.candidate_id << ' '
                       << std::fixed << std::setprecision(6) << match.yaw_diff_deg << ' '
                       << match.distance << ' ' << current_pcd_path << ' '
                       << match.candidate_pcd_path << '\n';
    loop_edges_stream_.flush();
  }

  void publish_loop_candidate(
    const fastlio_loop_backend::msg::Keyframe & current,
    const MatchResult & match)
  {
    if (!loop_candidate_pub_) {
      return;
    }

    fastlio_loop_backend::msg::LoopCandidate candidate;
    candidate.header = current.header;
    candidate.current_id = current.id;
    candidate.candidate_id = match.candidate_id;
    candidate.yaw_diff_deg = match.yaw_diff_deg;
    candidate.sc_distance = match.distance;
    candidate.session_dir = session_dir_.string();
    candidate.current_pcd_path = current.pcd_path;
    candidate.candidate_pcd_path = match.candidate_pcd_path;
    candidate.source = "scan_context";
    candidate.descriptor_score = match.distance;
    candidate.has_initial_guess = false;
    loop_candidate_pub_->publish(candidate);
  }

  std::string keyframe_topic_;
  std::string loop_candidate_topic_;
  bool offline_mode_{false};
  std::string session_dir_param_;
  std::string poses_file_{"poses_raw.txt"};
  int num_rings_{20};
  int num_sectors_{60};
  double min_radius_m_{1.0};
  double max_radius_m_{80.0};
  double height_offset_m_{0.0};
  bool level_cloud_{true};
  double descriptor_min_z_m_{-1.0};
  double descriptor_max_z_m_{10.0};
  bool suppress_dominant_ceiling_{true};
  double ceiling_min_z_m_{1.8};
  double ceiling_histogram_bin_m_{0.10};
  double ceiling_dominant_ratio_{0.50};
  int ceiling_min_points_{500};
  double ceiling_removal_half_width_m_{0.15};
  std::string source_forward_axis_{"z"};
  std::string source_left_axis_{"x"};
  std::string source_up_axis_{"y"};
  double source_forward_sign_{1.0};
  double source_left_sign_{1.0};
  double source_up_sign_{1.0};
  std::string input_vertical_axis_{"z"};
  double input_lateral_axis_sign_{-1.0};
  int exclude_recent_num_{30};
  double distance_threshold_{0.25};
  int top_k_candidates_{5};
  int num_candidates_from_tree_{10};
  double search_ratio_{0.1};
  int tree_making_period_{50};
  int min_descriptor_nonzero_bins_{50};
  int min_match_valid_sectors_{6};
  int candidate_min_id_separation_{15};
  double candidate_min_spatial_separation_m_{2.0};
  double uniqueness_min_distance_gap_{0.02};
  double uniqueness_max_distance_ratio_{0.90};
  bool reject_ambiguous_candidates_{false};
  bool save_descriptors_{true};
  std::string descriptor_dir_name_{"sc_descriptors"};
  bool write_loop_edges_{true};
  std::string loop_edges_file_{"loop_edges.txt"};
  bool overwrite_loop_edges_{false};
  bool write_debug_stats_{true};
  std::string debug_stats_file_{"sc_debug_stats.csv"};
  bool publish_loop_candidates_{true};

  std::filesystem::path session_dir_;
  std::filesystem::path descriptor_dir_;
  std::filesystem::path loop_edges_path_;
  std::filesystem::path debug_stats_path_;
  std::ofstream loop_edges_stream_;
  std::ofstream debug_stats_stream_;
  const std::vector<MatchResult> matches_no_second_{};
  std::vector<CandidateRecord> records_;

  Eigen::Matrix3f input_to_internal_{Eigen::Matrix3f::Identity()};
  SCManagerConfig sc_config_;
  std::unique_ptr<SCManager> sc_manager_;

  rclcpp::Subscription<fastlio_loop_backend::msg::Keyframe>::SharedPtr keyframe_sub_;
  rclcpp::Publisher<fastlio_loop_backend::msg::LoopCandidate>::SharedPtr loop_candidate_pub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ScanContextNode>();
  if (node->offline_mode()) {
    node->run_offline();
  } else {
    rclcpp::spin(node);
  }
  rclcpp::shutdown();
  return 0;
}
