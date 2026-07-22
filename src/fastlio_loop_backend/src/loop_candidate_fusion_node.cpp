#include <fastlio_loop_backend/msg/loop_candidate.hpp>

#include <geometry_msgs/msg/pose.hpp>
#include <rclcpp/rclcpp.hpp>

#include <algorithm>
#include <chrono>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_set>
#include <unordered_map>
#include <utility>
#include <vector>

namespace
{
using LoopCandidateMsg = fastlio_loop_backend::msg::LoopCandidate;
using SteadyClock = std::chrono::steady_clock;

constexpr double kPi = 3.14159265358979323846;

std::filesystem::path resolve_path(
  const std::filesystem::path & base, const std::filesystem::path & path)
{
  return path.is_absolute() ? path : base / path;
}

std::string lower_copy(std::string text)
{
  std::transform(
    text.begin(), text.end(), text.begin(), [](const unsigned char value) {
      return static_cast<char>(std::tolower(value));
    });
  return text;
}

bool is_sc_source(const std::string & source)
{
  const auto normalized = lower_copy(source);
  return normalized.empty() || normalized == "sc" || normalized == "scan_context" ||
         normalized == "scan_context_file";
}

bool is_btc_source(const std::string & source)
{
  return lower_copy(source).find("btc") != std::string::npos;
}

double clamp_unit(const double value)
{
  return std::max(-1.0, std::min(1.0, value));
}

double quaternion_angle_deg(
  const geometry_msgs::msg::Quaternion & lhs, const geometry_msgs::msg::Quaternion & rhs)
{
  const double lhs_norm = std::sqrt(
    lhs.x * lhs.x + lhs.y * lhs.y + lhs.z * lhs.z + lhs.w * lhs.w);
  const double rhs_norm = std::sqrt(
    rhs.x * rhs.x + rhs.y * rhs.y + rhs.z * rhs.z + rhs.w * rhs.w);
  if (lhs_norm < 1.0e-9 || rhs_norm < 1.0e-9) {
    return 0.0;
  }
  const double dot = std::abs(
    lhs.x * rhs.x + lhs.y * rhs.y + lhs.z * rhs.z + lhs.w * rhs.w) /
    (lhs_norm * rhs_norm);
  return 2.0 * std::acos(clamp_unit(dot)) * 180.0 / kPi;
}

double pose_translation_delta(
  const geometry_msgs::msg::Pose & lhs, const geometry_msgs::msg::Pose & rhs)
{
  return std::hypot(
    std::hypot(lhs.position.x - rhs.position.x, lhs.position.y - rhs.position.y),
    lhs.position.z - rhs.position.z);
}

struct PoseRecord
{
  std::uint32_t id{0};
  double x{0.0};
  double y{0.0};
  double z{0.0};
  double accumulated_distance{0.0};
};

struct Candidate
{
  LoopCandidateMsg msg;
  std::size_t input_order{0};
};

struct CandidateCluster
{
  std::vector<Candidate> candidates;
  bool has_sc{false};
  bool has_btc{false};
};

struct TrackPoint
{
  Candidate representative;
  double current_distance{0.0};
  double candidate_distance{0.0};
  bool has_path_distance{false};
};

struct SequenceTrack
{
  std::uint64_t id{0};
  std::vector<TrackPoint> points;
};

struct EmittedEvent
{
  std::uint64_t id{0};
  std::uint32_t current_id{0};
  std::uint32_t candidate_id{0};
};

struct PendingOnlineGroup
{
  std::vector<Candidate> candidates;
  SteadyClock::time_point last_update{SteadyClock::now()};
  bool dirty{true};
};

struct OnlineEmissionState
{
  std::unordered_set<std::string> exact_candidate_keys;
  std::vector<Candidate> fused_regions;
  SteadyClock::time_point last_update{SteadyClock::now()};
};
}  // namespace

class LoopCandidateFusionNode : public rclcpp::Node
{
public:
  LoopCandidateFusionNode()
  : Node("loop_candidate_fusion_node")
  {
    offline_mode_ = declare_parameter<bool>("offline_mode", false);
    session_dir_ = declare_parameter<std::string>("session_dir", "");
    poses_file_ = declare_parameter<std::string>("poses_file", "poses_raw.txt");

    shared_input_topic_ = declare_parameter<std::string>(
      "shared_input_topic", "/fastlio_loop/loop_candidate_raw");
    sc_input_topic_ = declare_parameter<std::string>(
      "sc_input_topic", "/fastlio_loop/sc_candidate_raw");
    btc_input_topic_ = declare_parameter<std::string>(
      "btc_input_topic", "/fastlio_loop/btc_candidate_raw");
    output_topic_ = declare_parameter<std::string>(
      "output_topic", "/fastlio_loop/loop_candidate_fused");
    online_flush_delay_ms_ = declare_parameter<int>("online_flush_delay_ms", 1500);
    online_history_duration_ms_ = declare_parameter<int>("online_history_duration_ms", 10000);
    poses_refresh_interval_ms_ = declare_parameter<int>("poses_refresh_interval_ms", 2000);
    poses_missing_refresh_min_interval_ms_ = declare_parameter<int>(
      "poses_missing_refresh_min_interval_ms", 200);

    shared_candidates_file_ = declare_parameter<std::string>("shared_candidates_file", "");
    sc_candidates_file_ = declare_parameter<std::string>("sc_candidates_file", "loop_edges_sc.txt");
    btc_candidates_file_ = declare_parameter<std::string>(
      "btc_candidates_file",
      "loop_edges_btc.txt");
    output_candidates_file_ = declare_parameter<std::string>(
      "output_candidates_file", "loop_edges_fused.txt");
    overwrite_output_ = declare_parameter<bool>("overwrite_output", true);
    write_debug_stats_ = declare_parameter<bool>("write_debug_stats", true);
    debug_stats_file_ = declare_parameter<std::string>(
      "debug_stats_file", "loop_candidate_fusion_debug.csv");

    cluster_candidate_id_window_ = declare_parameter<int>("cluster_candidate_id_window", 15);
    cluster_candidate_position_radius_m_ = declare_parameter<double>(
      "cluster_candidate_position_radius_m", 3.0);
    cross_source_min_support_ = declare_parameter<int>("cross_source_min_support", 2);
    btc_reverse_min_sequence_length_ = declare_parameter<int>(
      "btc_reverse_min_sequence_length", 4);
    sequence_max_current_id_gap_ = declare_parameter<int>("sequence_max_current_id_gap", 3);
    sequence_min_progress_m_ = declare_parameter<double>("sequence_min_progress_m", 0.05);
    sequence_arc_mismatch_m_ = declare_parameter<double>("sequence_arc_mismatch_m", 1.5);
    sequence_fallback_keyframe_step_m_ = declare_parameter<double>(
      "sequence_fallback_keyframe_step_m", 0.5);
    sequence_max_initial_translation_delta_m_ = declare_parameter<double>(
      "sequence_max_initial_translation_delta_m", 0.75);
    sequence_max_initial_rotation_delta_deg_ = declare_parameter<double>(
      "sequence_max_initial_rotation_delta_deg", 6.0);
    max_sequence_tracks_ = declare_parameter<int>("max_sequence_tracks", 20);
    event_cooldown_current_ids_ = declare_parameter<int>("event_cooldown_current_ids", 12);
    event_cooldown_candidate_id_window_ = declare_parameter<int>(
      "event_cooldown_candidate_id_window", 15);
    event_cooldown_candidate_radius_m_ = declare_parameter<double>(
      "event_cooldown_candidate_radius_m", 3.0);

    validate_parameters();
    if (!session_dir_.empty()) {
      load_poses(std::filesystem::path(session_dir_));
    }

    if (offline_mode_) {
      RCLCPP_INFO(
        get_logger(), "SC/BTC candidate fusion ready in offline mode: session=%s",
        session_dir_.c_str());
      return;
    }

    output_pub_ = create_publisher<LoopCandidateMsg>(output_topic_, rclcpp::QoS(100));
    create_candidate_subscriptions();
    flush_timer_ = create_wall_timer(
      std::chrono::milliseconds(std::max(20, online_flush_delay_ms_ / 4)),
      std::bind(&LoopCandidateFusionNode::flush_ready_online_groups, this));
    RCLCPP_INFO(
      get_logger(),
      "SC/BTC candidate fusion online: shared=%s sc=%s btc=%s output=%s flush=%d ms",
      shared_input_topic_.empty() ? "disabled" : shared_input_topic_.c_str(),
      sc_input_topic_.empty() ? "disabled" : sc_input_topic_.c_str(),
      btc_input_topic_.empty() ? "disabled" : btc_input_topic_.c_str(), output_topic_.c_str(),
      online_flush_delay_ms_);
  }

  bool offline_mode() const
  {
    return offline_mode_;
  }

  void run_offline()
  {
    if (session_dir_.empty()) {
      throw std::runtime_error("offline_mode requires session_dir");
    }
    const std::filesystem::path session_path(session_dir_);
    if (poses_.empty()) {
      load_poses(session_path);
    }
    open_output_streams(session_path);

    std::vector<Candidate> all_candidates;
    std::size_t input_order = 0;
    if (!shared_candidates_file_.empty()) {
      load_candidates_file(
        resolve_path(session_path, shared_candidates_file_), "", input_order, all_candidates);
    } else {
      load_candidates_file(
        resolve_path(session_path, sc_candidates_file_), "scan_context", input_order,
        all_candidates);
      load_candidates_file(
        resolve_path(session_path, btc_candidates_file_), "btc", input_order, all_candidates);
    }
    if (all_candidates.empty()) {
      throw std::runtime_error("no SC/BTC candidates were loaded");
    }

    std::stable_sort(
      all_candidates.begin(), all_candidates.end(), [](const auto & lhs, const auto & rhs) {
        if (lhs.msg.current_id != rhs.msg.current_id) {
          return lhs.msg.current_id < rhs.msg.current_id;
        }
        return lhs.input_order < rhs.input_order;
      });
    std::map<std::uint32_t, std::vector<Candidate>> grouped;
    for (auto & candidate : all_candidates) {
      grouped[candidate.msg.current_id].push_back(std::move(candidate));
    }

    for (auto & [current_id, candidates] : grouped) {
      (void)current_id;
      process_current_group(candidates, false);
    }
    flush_output_streams();
    RCLCPP_INFO(
      get_logger(),
      "Offline fusion complete: input=%zu current_frames=%zu emitted=%zu output=%s",
      all_candidates.size(), grouped.size(), emitted_count_, output_path_.string().c_str());
  }

private:
  void validate_parameters() const
  {
    if (online_flush_delay_ms_ < 20) {
      throw std::runtime_error("online_flush_delay_ms must be >= 20");
    }
    if (online_history_duration_ms_ < online_flush_delay_ms_) {
      throw std::runtime_error("online_history_duration_ms must be >= online_flush_delay_ms");
    }
    if (poses_refresh_interval_ms_ <= 0 || poses_missing_refresh_min_interval_ms_ <= 0) {
      throw std::runtime_error("pose refresh intervals must be positive");
    }
    if (cluster_candidate_id_window_ < 0 || cluster_candidate_position_radius_m_ < 0.0) {
      throw std::runtime_error("candidate cluster thresholds must be non-negative");
    }
    if (cross_source_min_support_ <= 0 || btc_reverse_min_sequence_length_ <= 0) {
      throw std::runtime_error("sequence lengths must be positive");
    }
    if (sequence_max_current_id_gap_ <= 0 || sequence_min_progress_m_ < 0.0 ||
      sequence_arc_mismatch_m_ < 0.0 || max_sequence_tracks_ <= 0)
    {
      throw std::runtime_error("invalid sequence tracking parameters");
    }
    if (shared_input_topic_.empty() && sc_input_topic_.empty() && btc_input_topic_.empty() &&
      !offline_mode_)
    {
      throw std::runtime_error("at least one online input topic must be configured");
    }
  }

  void create_candidate_subscriptions()
  {
    std::vector<std::pair<std::string, std::string>> topic_hints;
    if (!shared_input_topic_.empty()) {
      topic_hints.emplace_back(shared_input_topic_, "");
    }
    if (!sc_input_topic_.empty()) {
      topic_hints.emplace_back(sc_input_topic_, "scan_context");
    }
    if (!btc_input_topic_.empty()) {
      topic_hints.emplace_back(btc_input_topic_, "btc");
    }

    for (const auto & [topic, hint] : topic_hints) {
      const bool duplicate = std::any_of(
        subscribed_topics_.begin(), subscribed_topics_.end(),
        [&topic](const auto & existing) {return existing == topic;});
      if (duplicate) {
        RCLCPP_WARN(get_logger(), "Skip duplicate fusion input topic: %s", topic.c_str());
        continue;
      }
      subscribed_topics_.push_back(topic);
      subscriptions_.push_back(
        create_subscription<LoopCandidateMsg>(
          topic, rclcpp::QoS(100),
          [this, hint](const LoopCandidateMsg::SharedPtr msg) {candidate_callback(msg, hint);}));
    }
  }

  void candidate_callback(const LoopCandidateMsg::SharedPtr msg, const std::string & source_hint)
  {
    Candidate candidate;
    candidate.msg = *msg;
    candidate.input_order = input_order_++;
    if (candidate.msg.source.empty()) {
      candidate.msg.source = source_hint.empty() ? "scan_context" : source_hint;
    }
    if (candidate.msg.descriptor_score == 0.0 && is_sc_source(candidate.msg.source)) {
      candidate.msg.descriptor_score = candidate.msg.sc_distance;
    }
    if (session_dir_.empty() && !candidate.msg.session_dir.empty()) {
      session_dir_ = candidate.msg.session_dir;
      try {
        load_poses(std::filesystem::path(session_dir_));
        open_output_streams(std::filesystem::path(session_dir_));
      } catch (const std::exception & error) {
        RCLCPP_WARN(get_logger(), "Cannot initialize online fusion session: %s", error.what());
      }
    }
    if (!session_dir_.empty() &&
      (poses_.find(candidate.msg.current_id) == poses_.end() ||
      poses_.find(candidate.msg.candidate_id) == poses_.end()))
    {
      // 在线 poses_raw 通常由另一个节点持续追加，遇到未知 ID 时不等待常规刷新周期。
      refresh_poses_if_due(true);
    }
    auto & pending = online_pending_[candidate.msg.current_id];
    const auto raw_key = candidate_identity_key(candidate);
    const bool already_buffered = std::any_of(
      pending.candidates.begin(), pending.candidates.end(), [&](const auto & existing) {
        return candidate_identity_key(existing) == raw_key;
      });
    if (!already_buffered) {
      pending.candidates.push_back(std::move(candidate));
      pending.dirty = true;
    }
    pending.last_update = SteadyClock::now();
  }

  void flush_ready_online_groups()
  {
    const auto now = SteadyClock::now();
    const auto delay = std::chrono::milliseconds(online_flush_delay_ms_);
    const auto history_duration = std::chrono::milliseconds(online_history_duration_ms_);
    refresh_poses_if_due(false);
    std::vector<std::uint32_t> ready;
    for (const auto & [current_id, pending] : online_pending_) {
      if (pending.dirty && now - pending.last_update >= delay) {
        ready.push_back(current_id);
      }
    }
    std::sort(ready.begin(), ready.end());
    for (const auto current_id : ready) {
      auto it = online_pending_.find(current_id);
      if (it == online_pending_.end()) {
        continue;
      }
      process_current_group(it->second.candidates, true);
      it->second.dirty = false;
    }

    // 已处理帧继续保留一段时间，允许计算更慢的描述子按同一 current_id 晚到并重新聚类。
    for (auto it = online_pending_.begin(); it != online_pending_.end(); ) {
      if (!it->second.dirty && now - it->second.last_update >= history_duration) {
        online_emissions_.erase(it->first);
        online_tracked_btc_inputs_.erase(it->first);
        it = online_pending_.erase(it);
      } else {
        ++it;
      }
    }
    flush_output_streams();
  }

  std::string candidate_identity_key(const Candidate & candidate) const
  {
    const std::string source_class = is_sc_source(candidate.msg.source) ?
      "scan_context" : (is_btc_source(candidate.msg.source) ? "btc" : candidate.msg.source);
    return source_class + ":" + std::to_string(candidate.msg.candidate_id);
  }

  void refresh_poses_if_due(const bool missing_pose_requested)
  {
    if (session_dir_.empty()) {
      return;
    }
    const auto now = SteadyClock::now();
    const auto min_interval = std::chrono::milliseconds(
      missing_pose_requested ? poses_missing_refresh_min_interval_ms_ : poses_refresh_interval_ms_);
    if (last_poses_refresh_.time_since_epoch().count() != 0 &&
      now - last_poses_refresh_ < min_interval)
    {
      return;
    }
    try {
      load_poses(std::filesystem::path(session_dir_), false);
    } catch (const std::exception & error) {
      last_poses_refresh_ = now;
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "Cannot refresh poses_raw: %s", error.what());
    }
  }

  void load_poses(const std::filesystem::path & session_path, const bool always_log = true)
  {
    const auto poses_path = resolve_path(session_path, poses_file_);
    std::ifstream input(poses_path);
    if (!input) {
      throw std::runtime_error("failed to open poses file: " + poses_path.string());
    }
    std::vector<PoseRecord> records;
    std::string line;
    while (std::getline(input, line)) {
      if (line.empty() || line.front() == '#') {
        continue;
      }
      std::istringstream row(line);
      PoseRecord pose;
      double stamp = 0.0;
      std::string pcd_path;
      double qx = 0.0;
      double qy = 0.0;
      double qz = 0.0;
      double qw = 1.0;
      if (!(row >> pose.id >> stamp >> pcd_path >> pose.x >> pose.y >> pose.z >>
        qx >> qy >> qz >> qw))
      {
        RCLCPP_WARN(get_logger(), "Skip malformed pose row: %s", line.c_str());
        continue;
      }
      records.push_back(pose);
    }
    std::sort(
      records.begin(), records.end(), [](const auto & lhs, const auto & rhs) {
        return lhs.id < rhs.id;
      });
    std::unordered_map<std::uint32_t, PoseRecord> refreshed_poses;
    double accumulated = 0.0;
    for (std::size_t index = 0; index < records.size(); ++index) {
      if (index > 0) {
        accumulated += std::hypot(
          std::hypot(
            records[index].x - records[index - 1].x,
            records[index].y - records[index - 1].y),
          records[index].z - records[index - 1].z);
      }
      records[index].accumulated_distance = accumulated;
      refreshed_poses[records[index].id] = records[index];
    }
    const bool count_changed = refreshed_poses.size() != poses_.size();
    poses_.swap(refreshed_poses);
    last_poses_refresh_ = SteadyClock::now();
    if (always_log || count_changed) {
      RCLCPP_INFO(
        get_logger(), "Loaded %zu raw poses for candidate fusion from %s", records.size(),
        poses_path.string().c_str());
    }
  }

  void load_candidates_file(
    const std::filesystem::path & path, const std::string & fallback_source,
    std::size_t & input_order, std::vector<Candidate> & output)
  {
    std::ifstream input(path);
    if (!input) {
      RCLCPP_WARN(get_logger(), "Candidate file not found, skip: %s", path.string().c_str());
      return;
    }
    std::string line;
    std::size_t line_number = 0;
    std::size_t loaded = 0;
    while (std::getline(input, line)) {
      ++line_number;
      if (line.empty() || line.front() == '#') {
        continue;
      }
      std::istringstream row(line);
      Candidate candidate;
      candidate.input_order = input_order++;
      if (!(row >> candidate.msg.current_id >> candidate.msg.candidate_id >>
        candidate.msg.yaw_diff_deg >> candidate.msg.sc_distance >>
        candidate.msg.current_pcd_path >> candidate.msg.candidate_pcd_path))
      {
        throw std::runtime_error(
                "invalid candidate line " + std::to_string(line_number) + " in " + path.string());
      }
      candidate.msg.session_dir = session_dir_;
      candidate.msg.source = fallback_source.empty() ? "scan_context" : fallback_source;
      candidate.msg.descriptor_score = is_sc_source(candidate.msg.source) ?
        candidate.msg.sc_distance : 0.0;
      int has_initial_guess = 0;
      std::string parsed_source;
      double descriptor_score = 0.0;
      if (row >> parsed_source >> descriptor_score >> has_initial_guess) {
        candidate.msg.source = parsed_source.empty() ? candidate.msg.source : parsed_source;
        candidate.msg.descriptor_score = descriptor_score;
        candidate.msg.has_initial_guess = has_initial_guess != 0;
        if (candidate.msg.has_initial_guess &&
          !(row >> candidate.msg.initial_guess.position.x >>
          candidate.msg.initial_guess.position.y >>
          candidate.msg.initial_guess.position.z >> candidate.msg.initial_guess.orientation.x >>
          candidate.msg.initial_guess.orientation.y >> candidate.msg.initial_guess.orientation.z >>
          candidate.msg.initial_guess.orientation.w))
        {
          throw std::runtime_error(
                  "invalid candidate initial guess line " + std::to_string(line_number) +
                  " in " + path.string());
        }
      }
      if (candidate.msg.source.empty()) {
        candidate.msg.source = fallback_source.empty() ? "scan_context" : fallback_source;
      }
      output.push_back(std::move(candidate));
      ++loaded;
    }
    RCLCPP_INFO(get_logger(), "Loaded %zu candidates from %s", loaded, path.string().c_str());
  }

  bool same_candidate_region(const Candidate & lhs, const Candidate & rhs) const
  {
    const auto lhs_id = lhs.msg.candidate_id;
    const auto rhs_id = rhs.msg.candidate_id;
    const auto id_delta = lhs_id > rhs_id ? lhs_id - rhs_id : rhs_id - lhs_id;
    const bool id_near = id_delta <= static_cast<std::uint32_t>(cluster_candidate_id_window_);
    const auto lhs_pose = poses_.find(lhs_id);
    const auto rhs_pose = poses_.find(rhs_id);
    if (lhs_pose == poses_.end() || rhs_pose == poses_.end()) {
      return id_near;
    }
    const double spatial_distance = std::hypot(
      std::hypot(lhs_pose->second.x - rhs_pose->second.x, lhs_pose->second.y - rhs_pose->second.y),
      lhs_pose->second.z - rhs_pose->second.z);
    // 关键帧编号相近或原始轨迹位置接近，都认为指向同一候选区域。
    return id_near || spatial_distance <= cluster_candidate_position_radius_m_;
  }

  std::vector<CandidateCluster> cluster_candidates(const std::vector<Candidate> & candidates) const
  {
    std::vector<CandidateCluster> clusters;
    for (const auto & candidate : candidates) {
      auto cluster_it = std::find_if(
        clusters.begin(), clusters.end(), [&](const auto & cluster) {
          return std::any_of(
            cluster.candidates.begin(), cluster.candidates.end(), [&](const auto & member) {
              return same_candidate_region(candidate, member);
            });
        });
      if (cluster_it == clusters.end()) {
        clusters.emplace_back();
        cluster_it = std::prev(clusters.end());
      }
      cluster_it->has_sc = cluster_it->has_sc || is_sc_source(candidate.msg.source);
      cluster_it->has_btc = cluster_it->has_btc || is_btc_source(candidate.msg.source);
      cluster_it->candidates.push_back(candidate);
    }
    return clusters;
  }

  Candidate choose_representative(const CandidateCluster & cluster) const
  {
    auto choices = cluster.candidates;
    std::stable_sort(
      choices.begin(), choices.end(), [&](const auto & lhs, const auto & rhs) {
        const bool lhs_sc = is_sc_source(lhs.msg.source);
        const bool rhs_sc = is_sc_source(rhs.msg.source);
        if (cluster.has_sc && lhs_sc != rhs_sc) {
          // 双描述子命中同一区域时优先保留 SC source，使 verifier 继续使用 SC 初值策略。
          return lhs_sc;
        }
        if (lhs_sc && rhs_sc) {
          return lhs.msg.descriptor_score < rhs.msg.descriptor_score;
        }
        if (is_btc_source(lhs.msg.source) && is_btc_source(rhs.msg.source)) {
          return lhs.msg.descriptor_score > rhs.msg.descriptor_score;
        }
        return lhs.input_order < rhs.input_order;
      });
    return choices.front();
  }

  Candidate choose_btc_representative(const CandidateCluster & cluster) const
  {
    std::vector<Candidate> btc_choices;
    std::copy_if(
      cluster.candidates.begin(), cluster.candidates.end(), std::back_inserter(btc_choices),
      [](const auto & candidate) {return is_btc_source(candidate.msg.source);});
    if (btc_choices.empty()) {
      throw std::runtime_error("BTC representative requested from a non-BTC cluster");
    }
    std::stable_sort(
      btc_choices.begin(), btc_choices.end(), [](const auto & lhs, const auto & rhs) {
        return lhs.msg.descriptor_score > rhs.msg.descriptor_score;
      });
    return btc_choices.front();
  }

  TrackPoint make_track_point(const Candidate & representative) const
  {
    TrackPoint point;
    point.representative = representative;
    const auto current_pose = poses_.find(representative.msg.current_id);
    const auto candidate_pose = poses_.find(representative.msg.candidate_id);
    if (current_pose != poses_.end() && candidate_pose != poses_.end()) {
      point.current_distance = current_pose->second.accumulated_distance;
      point.candidate_distance = candidate_pose->second.accumulated_distance;
      point.has_path_distance = true;
    } else {
      point.current_distance =
        static_cast<double>(representative.msg.current_id) * sequence_fallback_keyframe_step_m_;
      point.candidate_distance =
        static_cast<double>(representative.msg.candidate_id) * sequence_fallback_keyframe_step_m_;
    }
    return point;
  }

  bool can_extend_reverse_track(const SequenceTrack & track, const TrackPoint & point) const
  {
    if (track.points.empty()) {
      return true;
    }
    const auto & previous = track.points.back();
    if (point.representative.msg.current_id <= previous.representative.msg.current_id) {
      return false;
    }
    const auto current_id_gap =
      point.representative.msg.current_id - previous.representative.msg.current_id;
    if (current_id_gap > static_cast<std::uint32_t>(sequence_max_current_id_gap_)) {
      return false;
    }
    const double current_progress = point.current_distance - previous.current_distance;
    const double candidate_progress = previous.candidate_distance - point.candidate_distance;
    if (current_progress < sequence_min_progress_m_ ||
      candidate_progress < sequence_min_progress_m_)
    {
      return false;
    }
    if (std::abs(current_progress - candidate_progress) > sequence_arc_mismatch_m_) {
      return false;
    }
    const auto & previous_msg = previous.representative.msg;
    const auto & current_msg = point.representative.msg;
    if (previous_msg.has_initial_guess && current_msg.has_initial_guess) {
      if (pose_translation_delta(previous_msg.initial_guess, current_msg.initial_guess) >
        sequence_max_initial_translation_delta_m_)
      {
        return false;
      }
      if (quaternion_angle_deg(
          previous_msg.initial_guess.orientation, current_msg.initial_guess.orientation) >
        sequence_max_initial_rotation_delta_deg_)
      {
        return false;
      }
    }
    return true;
  }

  bool is_duplicate_event(const Candidate & candidate) const
  {
    for (auto it = emitted_events_.rbegin(); it != emitted_events_.rend(); ++it) {
      if (candidate.msg.current_id > it->current_id +
        static_cast<std::uint32_t>(event_cooldown_current_ids_))
      {
        break;
      }
      const auto candidate_delta = candidate.msg.candidate_id > it->candidate_id ?
        candidate.msg.candidate_id - it->candidate_id : it->candidate_id -
        candidate.msg.candidate_id;
      if (candidate_delta <= static_cast<std::uint32_t>(event_cooldown_candidate_id_window_)) {
        return true;
      }
      const auto lhs_pose = poses_.find(candidate.msg.candidate_id);
      const auto rhs_pose = poses_.find(it->candidate_id);
      if (lhs_pose != poses_.end() && rhs_pose != poses_.end()) {
        const double spatial_distance = std::hypot(
          std::hypot(
            lhs_pose->second.x - rhs_pose->second.x,
            lhs_pose->second.y - rhs_pose->second.y),
          lhs_pose->second.z - rhs_pose->second.z);
        if (spatial_distance <= event_cooldown_candidate_radius_m_) {
          return true;
        }
      }
    }
    return false;
  }

  void process_current_group(std::vector<Candidate> & candidates, const bool publish_online)
  {
    if (candidates.empty()) {
      return;
    }
    const auto current_id = candidates.front().msg.current_id;
    auto clusters = cluster_candidates(candidates);
    std::vector<TrackPoint> btc_track_points;

    for (const auto & cluster : clusters) {
      // SC 的每条原候选都作为独立假设无条件保留，BTC 缺失、冲突和事件冷却均不得过滤它。
      for (const auto & candidate : cluster.candidates) {
        if (is_sc_source(candidate.msg.source)) {
          emit_candidate(
            candidate, publish_online, "sc_preserved", 1, 1, false, false, cluster);
        }
      }

      if (cluster.has_btc) {
        const auto btc_representative = choose_btc_representative(cluster);
        const bool new_track_input = !publish_online ||
          online_tracked_btc_inputs_[current_id].insert(
          candidate_identity_key(btc_representative)).second;
        if (new_track_input) {
          // 即使同簇已有 SC，BTC 仍参与反向序列，偶发 SC 不得截断已形成的 BTC 轨迹。
          btc_track_points.push_back(make_track_point(btc_representative));
        }
      }

      if (cluster.has_btc && cluster.has_sc) {
        // 跨描述子融合额外保留 BTC 完整初值，不替换上面已经透传的 SC 假设。
        auto fused_btc = choose_btc_representative(cluster);
        fused_btc.msg.source = "btc_sc_fused";
        const int cross_source_support = 2;
        if (cross_source_support >= cross_source_min_support_) {
          emit_candidate(
            fused_btc, publish_online, "cross_source_same_region", cross_source_support,
            cross_source_min_support_, false, false, cluster);
        } else {
          write_debug(
            fused_btc, cluster, cross_source_support, cross_source_min_support_, false, "pending",
            "cross_source_support_short", 0);
        }
      } else if (!cluster.has_btc && !cluster.has_sc) {
        const auto representative = choose_representative(cluster);
        write_debug(
          representative, cluster, 0, 0, false, "rejected", "unknown_source", 0);
      }
    }

    advance_btc_reverse_tracks(current_id, btc_track_points, publish_online);
  }

  void advance_btc_reverse_tracks(
    const std::uint32_t current_id, const std::vector<TrackPoint> & points,
    const bool publish_online)
  {
    std::vector<SequenceTrack> next_tracks;
    for (const auto & track : btc_tracks_) {
      if (!track.points.empty() &&
        current_id <= track.points.back().representative.msg.current_id +
        static_cast<std::uint32_t>(sequence_max_current_id_gap_))
      {
        next_tracks.push_back(track);
      }
    }

    for (const auto & point : points) {
      bool extended = false;
      for (const auto & track : btc_tracks_) {
        if (!can_extend_reverse_track(track, point)) {
          continue;
        }
        auto branch = track;
        branch.points.push_back(point);
        next_tracks.push_back(std::move(branch));
        extended = true;
      }
      SequenceTrack fresh;
      fresh.id = next_track_id_++;
      fresh.points.push_back(point);
      next_tracks.push_back(std::move(fresh));
      (void)extended;
    }

    std::stable_sort(
      next_tracks.begin(), next_tracks.end(), [](const auto & lhs, const auto & rhs) {
        if (lhs.points.size() != rhs.points.size()) {
          return lhs.points.size() > rhs.points.size();
        }
        return lhs.id < rhs.id;
      });
    std::vector<SequenceTrack> compact;
    for (auto & track : next_tracks) {
      if (track.points.empty()) {
        continue;
      }
      const auto & endpoint = track.points.back().representative.msg;
      const bool duplicate_endpoint = std::any_of(
        compact.begin(), compact.end(), [&](const auto & kept) {
          const auto & kept_endpoint = kept.points.back().representative.msg;
          return endpoint.current_id == kept_endpoint.current_id &&
          endpoint.candidate_id == kept_endpoint.candidate_id;
        });
      if (!duplicate_endpoint) {
        compact.push_back(std::move(track));
      }
      if (compact.size() >= static_cast<std::size_t>(max_sequence_tracks_)) {
        break;
      }
    }
    btc_tracks_ = std::move(compact);

    for (const auto & point : points) {
      const SequenceTrack * best_track = nullptr;
      for (const auto & track : btc_tracks_) {
        if (track.points.empty()) {
          continue;
        }
        const auto & endpoint = track.points.back().representative.msg;
        if (endpoint.current_id == point.representative.msg.current_id &&
          endpoint.candidate_id == point.representative.msg.candidate_id &&
          (!best_track || track.points.size() > best_track->points.size()))
        {
          best_track = &track;
        }
      }
      CandidateCluster debug_cluster;
      debug_cluster.candidates.push_back(point.representative);
      debug_cluster.has_btc = true;
      const int length = best_track ? static_cast<int>(best_track->points.size()) : 1;
      if (length >= btc_reverse_min_sequence_length_) {
        auto confirmed = point.representative;
        confirmed.msg.source = "btc_reverse_confirmed";
        emit_candidate(
          confirmed, publish_online, "btc_reverse_sequence_confirmed", length,
          btc_reverse_min_sequence_length_, true, true, debug_cluster);
      } else {
        write_debug(
          point.representative, debug_cluster, length, btc_reverse_min_sequence_length_, true,
          "pending", "btc_reverse_sequence_short", best_track ? best_track->id : 0);
      }
    }
  }

  void emit_candidate(
    const Candidate & candidate, const bool publish_online, const std::string & reason,
    const int sequence_length, const int required_length, const bool reverse,
    const bool apply_event_cooldown, const CandidateCluster & cluster = CandidateCluster{})
  {
    CandidateCluster effective_cluster = cluster;
    if (effective_cluster.candidates.empty()) {
      effective_cluster.candidates.push_back(candidate);
      effective_cluster.has_sc = is_sc_source(candidate.msg.source);
      effective_cluster.has_btc = is_btc_source(candidate.msg.source);
    }
    if (publish_online && suppress_duplicate_online_output(candidate)) {
      write_debug(
        candidate, effective_cluster, sequence_length, required_length, reverse, "suppressed",
        "online_history_duplicate", 0);
      return;
    }
    if (apply_event_cooldown && is_duplicate_event(candidate)) {
      write_debug(
        candidate, effective_cluster, sequence_length, required_length, reverse, "suppressed",
        "event_cooldown", 0);
      return;
    }
    const std::uint64_t event_id = next_event_id_++;
    if (apply_event_cooldown) {
      emitted_events_.push_back(
        EmittedEvent{event_id, candidate.msg.current_id, candidate.msg.candidate_id});
    }
    if (publish_online && output_pub_) {
      output_pub_->publish(candidate.msg);
    }
    write_candidate(candidate.msg);
    write_debug(
      candidate, effective_cluster, sequence_length, required_length, reverse, "emitted", reason,
      event_id);
    ++emitted_count_;
  }

  bool suppress_duplicate_online_output(const Candidate & candidate)
  {
    auto & state = online_emissions_[candidate.msg.current_id];
    state.last_update = SteadyClock::now();
    if (candidate.msg.source == "btc_sc_fused") {
      const bool same_region_emitted = std::any_of(
        state.fused_regions.begin(), state.fused_regions.end(), [&](const auto & emitted) {
          return same_candidate_region(candidate, emitted);
        });
      if (same_region_emitted) {
        return true;
      }
      state.fused_regions.push_back(candidate);
      return false;
    }

    const std::string source_class = is_sc_source(candidate.msg.source) ?
      "scan_context" : candidate.msg.source;
    const std::string key = source_class + ":" + std::to_string(candidate.msg.candidate_id);
    return !state.exact_candidate_keys.insert(key).second;
  }

  void open_output_streams(const std::filesystem::path & session_path)
  {
    if (streams_open_) {
      return;
    }
    output_path_ = resolve_path(session_path, output_candidates_file_);
    const auto output_mode = overwrite_output_ ?
      (std::ios::out | std::ios::trunc) : (std::ios::out | std::ios::app);
    output_stream_.open(output_path_, output_mode);
    if (!output_stream_) {
      throw std::runtime_error("failed to open fused candidate output: " + output_path_.string());
    }
    if (overwrite_output_ || std::filesystem::file_size(output_path_) == 0) {
      output_stream_
        << "# current_id candidate_id yaw_diff_deg sc_distance current_pcd candidate_pcd "
        << "source descriptor_score has_initial_guess tx ty tz qx qy qz qw\n";
    }

    if (write_debug_stats_) {
      debug_path_ = resolve_path(session_path, debug_stats_file_);
      debug_stream_.open(debug_path_, output_mode);
      if (!debug_stream_) {
        throw std::runtime_error("failed to open fusion debug output: " + debug_path_.string());
      }
      if (overwrite_output_ || std::filesystem::file_size(debug_path_) == 0) {
        debug_stream_
          << "current_id,candidate_id,sources,cluster_size,current_path_m,candidate_path_m,"
          << "sequence_length,required_length,reverse,decision,reason,event_id,output_source,"
          << "descriptor_score\n";
      }
    }
    streams_open_ = true;
  }

  void write_candidate(const LoopCandidateMsg & msg)
  {
    if (!output_stream_) {
      return;
    }
    output_stream_ << msg.current_id << ' ' << msg.candidate_id << ' '
                   << std::fixed << std::setprecision(6) << msg.yaw_diff_deg << ' '
                   << msg.sc_distance << ' ' << msg.current_pcd_path << ' '
                   << msg.candidate_pcd_path << ' ' << msg.source << ' '
                   << msg.descriptor_score << ' ' << (msg.has_initial_guess ? 1 : 0) << ' '
                   << std::setprecision(9) << msg.initial_guess.position.x << ' '
                   << msg.initial_guess.position.y << ' ' << msg.initial_guess.position.z << ' '
                   << msg.initial_guess.orientation.x << ' ' << msg.initial_guess.orientation.y <<
      ' '
                   << msg.initial_guess.orientation.z << ' ' << msg.initial_guess.orientation.w <<
      '\n';
  }

  void write_debug(
    const Candidate & candidate, const CandidateCluster & cluster, const int sequence_length,
    const int required_length, const bool reverse, const std::string & decision,
    const std::string & reason, const std::uint64_t event_id)
  {
    if (!debug_stream_) {
      return;
    }
    std::string sources;
    if (cluster.has_sc) {
      sources = "scan_context";
    }
    if (cluster.has_btc) {
      sources += sources.empty() ? "btc" : "+btc";
    }
    if (sources.empty()) {
      sources = candidate.msg.source;
    }
    const auto current_pose = poses_.find(candidate.msg.current_id);
    const auto candidate_pose = poses_.find(candidate.msg.candidate_id);
    const double current_distance = current_pose == poses_.end() ?
      std::numeric_limits<double>::quiet_NaN() : current_pose->second.accumulated_distance;
    const double candidate_distance = candidate_pose == poses_.end() ?
      std::numeric_limits<double>::quiet_NaN() : candidate_pose->second.accumulated_distance;
    debug_stream_ << candidate.msg.current_id << ',' << candidate.msg.candidate_id << ',' <<
      sources << ','
                  << cluster.candidates.size() << ',' << std::fixed << std::setprecision(6)
                  << current_distance << ',' << candidate_distance << ',' << sequence_length << ','
                  << required_length << ',' << (reverse ? 1 : 0) << ',' << decision << ',' <<
      reason << ','
                  << event_id << ',' << candidate.msg.source << ',' <<
      candidate.msg.descriptor_score << '\n';
  }

  void flush_output_streams()
  {
    if (output_stream_) {
      output_stream_.flush();
    }
    if (debug_stream_) {
      debug_stream_.flush();
    }
  }

  bool offline_mode_{false};
  std::string session_dir_;
  std::string poses_file_;
  std::string shared_input_topic_;
  std::string sc_input_topic_;
  std::string btc_input_topic_;
  std::string output_topic_;
  int online_flush_delay_ms_{1500};
  int online_history_duration_ms_{10000};
  int poses_refresh_interval_ms_{2000};
  int poses_missing_refresh_min_interval_ms_{200};
  std::string shared_candidates_file_;
  std::string sc_candidates_file_;
  std::string btc_candidates_file_;
  std::string output_candidates_file_;
  bool overwrite_output_{true};
  bool write_debug_stats_{true};
  std::string debug_stats_file_;

  int cluster_candidate_id_window_{15};
  double cluster_candidate_position_radius_m_{3.0};
  int cross_source_min_support_{2};
  int btc_reverse_min_sequence_length_{4};
  int sequence_max_current_id_gap_{3};
  double sequence_min_progress_m_{0.05};
  double sequence_arc_mismatch_m_{1.5};
  double sequence_fallback_keyframe_step_m_{0.5};
  double sequence_max_initial_translation_delta_m_{0.75};
  double sequence_max_initial_rotation_delta_deg_{6.0};
  int max_sequence_tracks_{20};
  int event_cooldown_current_ids_{12};
  int event_cooldown_candidate_id_window_{15};
  double event_cooldown_candidate_radius_m_{3.0};

  std::unordered_map<std::uint32_t, PoseRecord> poses_;
  std::vector<SequenceTrack> btc_tracks_;
  std::vector<EmittedEvent> emitted_events_;
  std::map<std::uint32_t, PendingOnlineGroup> online_pending_;
  std::unordered_map<std::uint32_t, OnlineEmissionState> online_emissions_;
  std::unordered_map<std::uint32_t, std::unordered_set<std::string>>
  online_tracked_btc_inputs_;
  SteadyClock::time_point last_poses_refresh_{};
  std::size_t input_order_{0};
  std::size_t emitted_count_{0};
  std::uint64_t next_track_id_{1};
  std::uint64_t next_event_id_{1};

  bool streams_open_{false};
  std::filesystem::path output_path_;
  std::filesystem::path debug_path_;
  std::ofstream output_stream_;
  std::ofstream debug_stream_;
  std::vector<std::string> subscribed_topics_;
  std::vector<rclcpp::Subscription<LoopCandidateMsg>::SharedPtr> subscriptions_;
  rclcpp::Publisher<LoopCandidateMsg>::SharedPtr output_pub_;
  rclcpp::TimerBase::SharedPtr flush_timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<LoopCandidateFusionNode>();
    if (node->offline_mode()) {
      node->run_offline();
    } else {
      rclcpp::spin(node);
    }
  } catch (const std::exception & error) {
    std::cerr << "loop_candidate_fusion_node failed: " << error.what() << '\n';
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
