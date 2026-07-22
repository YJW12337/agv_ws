#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>

#include <Eigen/Geometry>

#include <BTC/btc.h>
#include <fastlio_loop_backend/msg/keyframe.hpp>
#include <fastlio_loop_backend/msg/loop_candidate.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <limits>
#include <map>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace
{
using RawPoint = pcl::PointXYZINormal;
using RawCloud = pcl::PointCloud<RawPoint>;
using BtcPoint = pcl::PointXYZI;
using BtcCloud = pcl::PointCloud<BtcPoint>;

constexpr double kPi = 3.14159265358979323846;

struct OfflineKeyframeRecord
{
  std::uint32_t id{0};
  std::string pcd_path;
  geometry_msgs::msg::Pose pose;
};

struct DatabaseRecord
{
  std::uint32_t external_id{0};
  std::string pcd_path;
};

struct OnlineKeyframeRecord
{
  fastlio_loop_backend::msg::Keyframe::SharedPtr msg;
  RawCloud::Ptr cloud;
  bool processed{false};
};

struct SubmapInput
{
  const RawCloud * cloud{nullptr};
  const geometry_msgs::msg::Pose * pose{nullptr};
};

struct DescriptorSubmap
{
  RawCloud cloud;
  std::size_t frame_count{0};
  std::size_t raw_point_count{0};
};

std::filesystem::path resolve_path(
  const std::filesystem::path & session_dir, const std::filesystem::path & raw_path)
{
  if (raw_path.is_absolute()) {
    return raw_path;
  }
  return session_dir / raw_path;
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

double rad_to_deg(const double rad)
{
  return rad * 180.0 / kPi;
}

geometry_msgs::msg::Pose transform_to_pose(
  const Eigen::Vector3d & translation,
  const Eigen::Matrix3d & rotation)
{
  geometry_msgs::msg::Pose pose;
  Eigen::Quaterniond q(rotation);
  if (q.norm() < std::numeric_limits<double>::epsilon()) {
    q = Eigen::Quaterniond::Identity();
  } else {
    q.normalize();
  }
  pose.position.x = translation.x();
  pose.position.y = translation.y();
  pose.position.z = translation.z();
  pose.orientation.x = q.x();
  pose.orientation.y = q.y();
  pose.orientation.z = q.z();
  pose.orientation.w = q.w();
  return pose;
}

Eigen::Isometry3d pose_to_isometry(const geometry_msgs::msg::Pose & pose)
{
  Eigen::Quaterniond q(
    pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z);
  if (q.norm() < std::numeric_limits<double>::epsilon()) {
    q = Eigen::Quaterniond::Identity();
  } else {
    q.normalize();
  }

  Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
  transform.linear() = q.toRotationMatrix();
  transform.translation() = Eigen::Vector3d{
    pose.position.x, pose.position.y, pose.position.z};
  return transform;
}

double yaw_deg_from_rotation(const Eigen::Matrix3d & rotation)
{
  return normalize_degrees(rad_to_deg(std::atan2(rotation(1, 0), rotation(0, 0))));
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

double axis_sign(const double sign)
{
  return sign >= 0.0 ? 1.0 : -1.0;
}

Eigen::Matrix3d source_to_btc_matrix(
  const std::string & source_forward_axis,
  const double source_forward_sign,
  const std::string & source_left_axis,
  const double source_left_sign,
  const std::string & source_up_axis,
  const double source_up_sign)
{
  Eigen::Matrix3d remap = Eigen::Matrix3d::Zero();
  remap(0, axis_index(source_forward_axis)) = axis_sign(source_forward_sign);
  remap(1, axis_index(source_left_axis)) = axis_sign(source_left_sign);
  remap(2, axis_index(source_up_axis)) = axis_sign(source_up_sign);
  if (std::abs(remap.determinant()) < 0.5) {
    throw std::runtime_error("source axes must use x/y/z exactly once");
  }
  return remap;
}

}  // namespace

class BtcLoopDetectorNode final : public rclcpp::Node
{
public:
  BtcLoopDetectorNode()
  : Node("btc_loop_detector_node")
  {
    offline_mode_ = declare_parameter<bool>("offline_mode", false);
    session_dir_param_ = declare_parameter<std::string>("session_dir", "");
    poses_file_ = declare_parameter<std::string>("poses_file", "poses_raw.txt");
    keyframe_topic_ = declare_parameter<std::string>("keyframe_topic", "/fastlio_loop/keyframe");
    loop_candidate_topic_ =
      declare_parameter<std::string>("loop_candidate_topic", "/fastlio_loop/loop_candidate");

    publish_loop_candidates_ = declare_parameter<bool>("publish_loop_candidates", true);
    write_loop_edges_ = declare_parameter<bool>("write_loop_edges", true);
    loop_edges_file_ = declare_parameter<std::string>("loop_edges_file", "loop_edges_btc.txt");
    overwrite_loop_edges_ = declare_parameter<bool>("overwrite_loop_edges", false);
    candidate_source_ = declare_parameter<std::string>("candidate_source", "btc");
    top_k_candidates_ = declare_parameter<int>("top_k_candidates", 5);
    descriptor_submap_half_window_ =
      declare_parameter<int>("descriptor_submap_half_window", 2);
    descriptor_submap_flush_timeout_sec_ =
      declare_parameter<double>("descriptor_submap_flush_timeout_sec", 3.0);
    min_btc_descriptors_ = declare_parameter<int>("min_btc_descriptors", 4);
    min_loop_score_ = declare_parameter<double>("min_loop_score", 0.0);
    publish_initial_guess_ = declare_parameter<bool>("publish_initial_guess", true);
    write_debug_stats_ = declare_parameter<bool>("write_debug_stats", true);
    debug_stats_file_ = declare_parameter<std::string>("debug_stats_file", "btc_debug_stats.csv");
    overwrite_debug_stats_ = declare_parameter<bool>("overwrite_debug_stats", false);

    // 与 BTC 官方示例一致，直接显示本节点本次 GenerateBtcDescs 的输入与输出。
    publish_descriptor_visualization_ =
      declare_parameter<bool>("publish_descriptor_visualization", false);
    descriptor_visualization_frame_id_ =
      declare_parameter<std::string>("descriptor_visualization_frame_id", "btc_descriptor_frame");
    current_cloud_topic_ =
      declare_parameter<std::string>("current_cloud_topic", "/cloud_current");
    key_points_topic_ =
      declare_parameter<std::string>("key_points_topic", "/cloud_key_points");
    descriptor_line_topic_ =
      declare_parameter<std::string>("descriptor_line_topic", "/descriptor_line");
    binary_summary_topic_ =
      declare_parameter<std::string>("binary_summary_topic", "/binary_summary");
    descriptor_visualization_rate_hz_ =
      declare_parameter<double>("descriptor_visualization_rate_hz", 0.0);
    visualization_start_keyframe_id_ =
      declare_parameter<int>("visualization_start_keyframe_id", -1);
    visualization_end_keyframe_id_ =
      declare_parameter<int>("visualization_end_keyframe_id", -1);
    stop_after_visualization_end_ =
      declare_parameter<bool>("stop_after_visualization_end", false);
    binary_summary_text_scale_ =
      declare_parameter<double>("binary_summary_text_scale", 0.35);
    descriptor_line_width_ =
      declare_parameter<double>("descriptor_line_width", 0.035);

    source_forward_axis_ = declare_parameter<std::string>("source_forward_axis", "z");
    source_left_axis_ = declare_parameter<std::string>("source_left_axis", "x");
    source_up_axis_ = declare_parameter<std::string>("source_up_axis", "y");
    source_forward_sign_ = declare_parameter<double>("source_forward_sign", 1.0);
    source_left_sign_ = declare_parameter<double>("source_left_sign", 1.0);
    source_up_sign_ = declare_parameter<double>("source_up_sign", 1.0);

    enable_range_filter_ = declare_parameter<bool>("enable_range_filter", true);
    min_range_m_ = declare_parameter<double>("min_range_m", 1.0);
    max_range_m_ = declare_parameter<double>("max_range_m", 35.0);
    enable_z_filter_ = declare_parameter<bool>("enable_z_filter", false);
    min_z_m_ = declare_parameter<double>("min_z_m", -5.0);
    max_z_m_ = declare_parameter<double>("max_z_m", 5.0);
    voxel_leaf_size_ = declare_parameter<double>("voxel_leaf_size", 0.25);

    load_btc_parameters();
    validate_parameters();
    source_to_btc_ = source_to_btc_matrix(
      source_forward_axis_, source_forward_sign_,
      source_left_axis_, source_left_sign_,
      source_up_axis_, source_up_sign_);
    reset_manager();

    if (publish_descriptor_visualization_) {
      const auto visualization_qos = rclcpp::QoS(1).reliable().transient_local();
      current_cloud_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
        current_cloud_topic_, visualization_qos);
      key_points_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
        key_points_topic_, visualization_qos);
      descriptor_line_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
        descriptor_line_topic_, visualization_qos);
      binary_summary_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
        binary_summary_topic_, visualization_qos);
    }

    if (!offline_mode_) {
      keyframe_sub_ = create_subscription<fastlio_loop_backend::msg::Keyframe>(
        keyframe_topic_, rclcpp::QoS(20),
        std::bind(&BtcLoopDetectorNode::keyframe_callback, this, std::placeholders::_1));
    }
    if (publish_loop_candidates_ && !offline_mode_) {
      loop_candidate_pub_ = create_publisher<fastlio_loop_backend::msg::LoopCandidate>(
        loop_candidate_topic_, rclcpp::QoS(50));
    }
    if (!offline_mode_ && descriptor_submap_half_window_ > 0 &&
      descriptor_submap_flush_timeout_sec_ > 0.0)
    {
      const double timer_period_sec =
        std::clamp(descriptor_submap_flush_timeout_sec_ * 0.5, 0.1, 1.0);
      const auto timer_period = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::duration<double>(timer_period_sec));
      online_flush_timer_ = create_wall_timer(
        timer_period, std::bind(&BtcLoopDetectorNode::online_flush_timer_callback, this));
    }

    RCLCPP_INFO(
      get_logger(),
      "BTC loop detector using Positioning_Module: mode=%s keyframes=%s candidates=%s output_file=%s "
      "submap_half_window=%d flush_timeout=%.1fs axes=(forward:%s left:%s up:%s)",
      offline_mode_ ? "offline" : "online",
      keyframe_topic_.c_str(),
      publish_loop_candidates_ ? loop_candidate_topic_.c_str() : "disabled",
      loop_edges_file_.c_str(),
      descriptor_submap_half_window_,
      descriptor_submap_flush_timeout_sec_,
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

    const auto half_window = static_cast<std::size_t>(descriptor_submap_half_window_);
    std::map<std::size_t, RawCloud::Ptr> raw_cloud_cache;
    std::size_t processed = 0;
    for (std::size_t center_index = 0;
      center_index < records.size() && rclcpp::ok(); ++center_index)
    {
      const std::size_t begin_index =
        center_index > half_window ? center_index - half_window : 0;
      const std::size_t end_index =
        std::min(records.size() - 1, center_index + half_window);

      // 相邻中心帧的窗口高度重叠，只保留当前窗口，避免同一 PCD 重复读取五次。
      for (auto it = raw_cloud_cache.begin(); it != raw_cloud_cache.end();) {
        if (it->first < begin_index || it->first > end_index) {
          it = raw_cloud_cache.erase(it);
        } else {
          ++it;
        }
      }
      for (std::size_t index = begin_index; index <= end_index; ++index) {
        if (raw_cloud_cache.count(index) != 0) {
          continue;
        }
        const auto pcd_path = resolve_session_path(records[index].pcd_path);
        auto cloud = std::make_shared<RawCloud>();
        if (pcl::io::loadPCDFile<RawPoint>(pcd_path.string(), *cloud) != 0) {
          RCLCPP_WARN(
            get_logger(), "Failed to load submap keyframe %u: %s",
            records[index].id, pcd_path.string().c_str());
          cloud.reset();
        }
        raw_cloud_cache.emplace(index, std::move(cloud));
      }

      const auto center_cloud_it = raw_cloud_cache.find(center_index);
      if (center_cloud_it == raw_cloud_cache.end() || !center_cloud_it->second ||
        center_cloud_it->second->empty())
      {
        RCLCPP_WARN(get_logger(), "Skip keyframe %u: center PCD is unavailable", records[center_index].id);
        continue;
      }

      if (descriptor_submap_half_window_ == 0) {
        // 窗口为 0 时直接走旧的单帧路径，保证历史配置可复现。
        process_keyframe(
          records[center_index].id, records[center_index].pcd_path,
          records[center_index].pose, *center_cloud_it->second, nullptr,
          center_cloud_it->second->size(), 1);
      } else {
        std::vector<SubmapInput> inputs;
        inputs.reserve(end_index - begin_index + 1);
        for (std::size_t index = begin_index; index <= end_index; ++index) {
          const auto cloud_it = raw_cloud_cache.find(index);
          if (cloud_it == raw_cloud_cache.end() || !cloud_it->second || cloud_it->second->empty()) {
            continue;
          }
          inputs.push_back(SubmapInput{cloud_it->second.get(), &records[index].pose});
        }
        const auto submap = build_descriptor_submap(records[center_index].pose, inputs);
        process_keyframe(
          records[center_index].id, records[center_index].pcd_path,
          records[center_index].pose, submap.cloud, nullptr,
          center_cloud_it->second->size(), submap.frame_count);
      }

      ++processed;
      if (stop_after_visualization_end_ && visualization_end_keyframe_id_ >= 0 &&
        records[center_index].id >= static_cast<std::uint32_t>(visualization_end_keyframe_id_))
      {
        RCLCPP_INFO(
          get_logger(), "BTC visualization stopped at keyframe %u as requested",
          records[center_index].id);
        break;
      }
      if (processed % 50 == 0 || center_index + 1 == records.size()) {
        RCLCPP_INFO(get_logger(), "Offline BTC processed %zu/%zu keyframes", processed, records.size());
      }
    }

    RCLCPP_INFO(
      get_logger(), "Offline BTC finished: processed=%zu database=%zu loop_edges=%s",
      processed, records_.size(), loop_edges_path_.string().c_str());
  }

private:
  void load_btc_parameters()
  {
    btc_config_.cloud_ds_size_ = declare_parameter<double>("cloud_ds_size", btc_config_.cloud_ds_size_);
    btc_config_.useful_corner_num_ = declare_parameter<int>("useful_corner_num", btc_config_.useful_corner_num_);
    btc_config_.plane_merge_normal_thre_ =
      static_cast<float>(declare_parameter<double>("plane_merge_normal_thre", btc_config_.plane_merge_normal_thre_));
    btc_config_.plane_merge_dis_thre_ =
      static_cast<float>(declare_parameter<double>("plane_merge_dis_thre", btc_config_.plane_merge_dis_thre_));
    btc_config_.plane_detection_thre_ =
      static_cast<float>(declare_parameter<double>("plane_detection_thre", btc_config_.plane_detection_thre_));
    btc_config_.voxel_size_ = static_cast<float>(declare_parameter<double>("btc_voxel_size", btc_config_.voxel_size_));
    btc_config_.voxel_init_num_ = declare_parameter<int>("voxel_init_num", btc_config_.voxel_init_num_);
    btc_config_.proj_plane_num_ = declare_parameter<int>("proj_plane_num", btc_config_.proj_plane_num_);
    btc_config_.proj_plane_min_normal_angle_deg_ = static_cast<float>(declare_parameter<double>(
      "proj_plane_min_normal_angle_deg", btc_config_.proj_plane_min_normal_angle_deg_));
    btc_config_.proj_image_resolution_ =
      static_cast<float>(declare_parameter<double>("proj_image_resolution", btc_config_.proj_image_resolution_));
    btc_config_.proj_image_high_inc_ =
      static_cast<float>(declare_parameter<double>("proj_image_high_inc", btc_config_.proj_image_high_inc_));
    btc_config_.proj_dis_min_ =
      static_cast<float>(declare_parameter<double>("proj_dis_min", btc_config_.proj_dis_min_));
    btc_config_.proj_dis_max_ =
      static_cast<float>(declare_parameter<double>("proj_dis_max", btc_config_.proj_dis_max_));
    btc_config_.summary_min_thre_ =
      static_cast<float>(declare_parameter<double>("summary_min_thre", btc_config_.summary_min_thre_));
    btc_config_.line_filter_enable_ = declare_parameter<int>("line_filter_enable", btc_config_.line_filter_enable_);

    btc_config_.descriptor_near_num_ =
      static_cast<float>(declare_parameter<double>("descriptor_near_num", btc_config_.descriptor_near_num_));
    btc_config_.descriptor_min_len_ =
      static_cast<float>(declare_parameter<double>("descriptor_min_len", btc_config_.descriptor_min_len_));
    btc_config_.descriptor_max_len_ =
      static_cast<float>(declare_parameter<double>("descriptor_max_len", btc_config_.descriptor_max_len_));
    btc_config_.non_max_suppression_radius_ = static_cast<float>(
      declare_parameter<double>("non_max_suppression_radius", btc_config_.non_max_suppression_radius_));
    btc_config_.std_side_resolution_ =
      static_cast<float>(declare_parameter<double>("std_side_resolution", btc_config_.std_side_resolution_));

    btc_config_.skip_near_num_ = declare_parameter<int>("skip_near_num", btc_config_.skip_near_num_);
    btc_config_.candidate_num_ = declare_parameter<int>("candidate_num", btc_config_.candidate_num_);
    btc_config_.rough_dis_threshold_ =
      static_cast<float>(declare_parameter<double>("rough_dis_threshold", btc_config_.rough_dis_threshold_));
    btc_config_.similarity_threshold_ =
      static_cast<float>(declare_parameter<double>("similarity_threshold", btc_config_.similarity_threshold_));
    btc_config_.icp_threshold_ =
      static_cast<float>(declare_parameter<double>("btc_icp_threshold", btc_config_.icp_threshold_));
    btc_config_.normal_threshold_ =
      static_cast<float>(declare_parameter<double>("normal_threshold", btc_config_.normal_threshold_));
    btc_config_.dis_threshold_ =
      static_cast<float>(declare_parameter<double>("dis_threshold", btc_config_.dis_threshold_));
  }

  void validate_parameters() const
  {
    if (min_btc_descriptors_ < 0) {
      throw std::runtime_error("min_btc_descriptors must be non-negative");
    }
    if (min_loop_score_ < 0.0) {
      throw std::runtime_error("min_loop_score must be non-negative");
    }
    if (max_range_m_ <= min_range_m_) {
      throw std::runtime_error("max_range_m must be larger than min_range_m");
    }
    if (max_z_m_ <= min_z_m_) {
      throw std::runtime_error("max_z_m must be larger than min_z_m");
    }
    if (voxel_leaf_size_ < 0.0) {
      throw std::runtime_error("voxel_leaf_size must be non-negative");
    }
    if (candidate_source_.empty()) {
      throw std::runtime_error("candidate_source must not be empty");
    }
    if (top_k_candidates_ <= 0) {
      throw std::runtime_error("top_k_candidates must be positive");
    }
    if (descriptor_submap_half_window_ < 0) {
      throw std::runtime_error("descriptor_submap_half_window must be non-negative");
    }
    if (!std::isfinite(descriptor_visualization_rate_hz_) ||
      descriptor_visualization_rate_hz_ < 0.0)
    {
      throw std::runtime_error("descriptor_visualization_rate_hz must be finite and non-negative");
    }
    if (binary_summary_text_scale_ <= 0.0 || descriptor_line_width_ <= 0.0) {
      throw std::runtime_error("descriptor visualization marker scales must be positive");
    }
    if (visualization_start_keyframe_id_ >= 0 && visualization_end_keyframe_id_ >= 0 &&
      visualization_start_keyframe_id_ > visualization_end_keyframe_id_)
    {
      throw std::runtime_error(
              "visualization_start_keyframe_id must not exceed visualization_end_keyframe_id");
    }
    if (!std::isfinite(descriptor_submap_flush_timeout_sec_) ||
      descriptor_submap_flush_timeout_sec_ < 0.0)
    {
      throw std::runtime_error("descriptor_submap_flush_timeout_sec must be finite and non-negative");
    }
    if (btc_config_.proj_plane_num_ <= 0) {
      throw std::runtime_error("proj_plane_num must be positive");
    }
    if (!std::isfinite(btc_config_.proj_plane_min_normal_angle_deg_) ||
      btc_config_.proj_plane_min_normal_angle_deg_ < 0.0F ||
      btc_config_.proj_plane_min_normal_angle_deg_ > 90.0F)
    {
      // 平面法向无正反方向，因此有效的最小夹角范围只能是 [0, 90] 度。
      throw std::runtime_error(
        "proj_plane_min_normal_angle_deg must be finite and within [0, 90]");
    }
    if (write_loop_edges_ && loop_edges_file_.empty()) {
      throw std::runtime_error("loop_edges_file must not be empty");
    }
    if (write_debug_stats_ && debug_stats_file_.empty()) {
      throw std::runtime_error("debug_stats_file must not be empty when write_debug_stats=true");
    }
    if (std::abs(source_forward_sign_) < std::numeric_limits<double>::epsilon() ||
      std::abs(source_left_sign_) < std::numeric_limits<double>::epsilon() ||
      std::abs(source_up_sign_) < std::numeric_limits<double>::epsilon())
    {
      throw std::runtime_error("source axis signs must be non-zero");
    }
    (void)source_to_btc_matrix(
      source_forward_axis_, source_forward_sign_,
      source_left_axis_, source_left_sign_,
      source_up_axis_, source_up_sign_);
  }

  void reset_manager()
  {
    btc_manager_ = std::make_unique<BtcDescManager>(btc_config_);
    btc_manager_->print_debug_info_ = false;
    records_.clear();
  }

  DescriptorSubmap build_descriptor_submap(
    const geometry_msgs::msg::Pose & center_pose,
    const std::vector<SubmapInput> & inputs) const
  {
    DescriptorSubmap result;
    for (const auto & input : inputs) {
      if (input.cloud && input.pose && !input.cloud->empty()) {
        result.raw_point_count += input.cloud->size();
        ++result.frame_count;
      }
    }
    result.cloud.reserve(result.raw_point_count);

    const Eigen::Isometry3d world_to_center = pose_to_isometry(center_pose).inverse();
    for (const auto & input : inputs) {
      if (!input.cloud || !input.pose || input.cloud->empty()) {
        continue;
      }
      // poses_raw/Keyframe.pose 表达 world_T_keyframe；先补偿到中心关键帧坐标系，
      // 再统一执行距离裁剪和 BTC 坐标轴重排，避免车辆运动把平面拉花。
      const Eigen::Isometry3d keyframe_to_center =
        world_to_center * pose_to_isometry(*input.pose);
      RawCloud transformed;
      pcl::transformPointCloudWithNormals(
        *input.cloud, transformed, keyframe_to_center.matrix().cast<float>());
      result.cloud += transformed;
    }
    result.cloud.width = static_cast<std::uint32_t>(result.cloud.size());
    result.cloud.height = 1;
    result.cloud.is_dense = false;
    return result;
  }

  std::size_t pending_online_keyframes() const
  {
    return static_cast<std::size_t>(std::count_if(
      online_keyframes_.begin(), online_keyframes_.end(),
      [](const auto & record) {return !record.processed;}));
  }

  void prune_online_keyframe_buffer()
  {
    if (online_keyframes_.empty()) {
      return;
    }
    const auto half_window = static_cast<std::size_t>(descriptor_submap_half_window_);
    auto first_unprocessed = online_keyframes_.size();
    for (std::size_t index = 0; index < online_keyframes_.size(); ++index) {
      if (!online_keyframes_[index].processed) {
        first_unprocessed = index;
        break;
      }
    }

    // 未处理中心帧仍需前 half_window 帧；全部处理完后也保留末尾历史，
    // 这样短暂停顿后恢复输入时，新中心帧仍能获得完整的前向窗口。
    const std::size_t keep_from = first_unprocessed < online_keyframes_.size() ?
      (first_unprocessed > half_window ? first_unprocessed - half_window : 0) :
      (online_keyframes_.size() > half_window ? online_keyframes_.size() - half_window : 0);
    for (std::size_t count = 0; count < keep_from; ++count) {
      online_keyframes_.pop_front();
    }
  }

  std::size_t process_pending_online_keyframes(const bool flush_tail)
  {
    if (online_keyframes_.empty()) {
      return 0;
    }

    const auto half_window = static_cast<std::size_t>(descriptor_submap_half_window_);
    std::size_t processed_count = 0;
    for (std::size_t center_index = 0; center_index < online_keyframes_.size(); ++center_index) {
      if (online_keyframes_[center_index].processed) {
        continue;
      }
      const std::size_t future_frames = online_keyframes_.size() - 1 - center_index;
      if (!flush_tail && future_frames < half_window) {
        break;
      }

      const std::size_t begin_index =
        center_index > half_window ? center_index - half_window : 0;
      const std::size_t end_index =
        std::min(online_keyframes_.size() - 1, center_index + half_window);
      std::vector<SubmapInput> inputs;
      inputs.reserve(end_index - begin_index + 1);
      for (std::size_t index = begin_index; index <= end_index; ++index) {
        inputs.push_back(SubmapInput{
          online_keyframes_[index].cloud.get(), &online_keyframes_[index].msg->pose});
      }

      auto & center = online_keyframes_[center_index];
      const auto submap = build_descriptor_submap(center.msg->pose, inputs);
      process_keyframe(
        center.msg->id, center.msg->pcd_path, center.msg->pose, submap.cloud,
        center.msg.get(), center.cloud->size(), submap.frame_count);
      center.processed = true;
      ++processed_count;
    }
    prune_online_keyframe_buffer();
    return processed_count;
  }

  void online_flush_timer_callback()
  {
    if (!has_last_online_input_time_ || pending_online_keyframes() == 0) {
      return;
    }
    const double idle_sec = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - last_online_input_time_).count();
    if (idle_sec < descriptor_submap_flush_timeout_sec_) {
      return;
    }

    const std::size_t pending_before = pending_online_keyframes();
    const std::size_t flushed = process_pending_online_keyframes(true);
    RCLCPP_INFO(
      get_logger(),
      "BTC descriptor submap idle flush: pending=%zu processed=%zu idle=%.2fs",
      pending_before, flushed, idle_sec);
  }

  void keyframe_callback(const fastlio_loop_backend::msg::Keyframe::SharedPtr msg)
  {
    try {
      ensure_session(msg->session_dir);
    } catch (const std::exception & e) {
      RCLCPP_ERROR(get_logger(), "Failed to prepare BTC session: %s", e.what());
      return;
    }

    auto raw_cloud = std::make_shared<RawCloud>();
    pcl::fromROSMsg(msg->cloud, *raw_cloud);
    if (raw_cloud->empty()) {
      RCLCPP_WARN(get_logger(), "Skip empty keyframe %u", msg->id);
      return;
    }

    if (descriptor_submap_half_window_ == 0) {
      process_keyframe(
        msg->id, msg->pcd_path, msg->pose, *raw_cloud, msg.get(), raw_cloud->size(), 1);
      return;
    }

    last_online_input_time_ = std::chrono::steady_clock::now();
    has_last_online_input_time_ = true;
    online_keyframes_.push_back(OnlineKeyframeRecord{msg, std::move(raw_cloud), false});
    // 正常流式处理只消费已经拥有完整未来窗口的中心帧。
    process_pending_online_keyframes(false);
  }

  void process_keyframe(
    const std::uint32_t external_id,
    const std::string & pcd_path,
    const geometry_msgs::msg::Pose & pose,
    const RawCloud & raw_cloud,
    const fastlio_loop_backend::msg::Keyframe * source_msg,
    const std::size_t center_raw_points,
    const std::size_t descriptor_submap_frames)
  {
    (void)pose;
    if (!btc_manager_) {
      reset_manager();
    }

    auto btc_cloud = make_btc_cloud(raw_cloud);
    if (btc_cloud->empty()) {
      RCLCPP_DEBUG(get_logger(), "Skip keyframe %u: BTC cloud is empty after filtering", external_id);
      write_debug_stats(
        external_id, -1, pcd_path, center_raw_points, 0, "filtered_empty", false,
        std::pair<int, double>{-1, 0.0}, 0, 0, descriptor_submap_frames, raw_cloud.size());
      return;
    }

    const int internal_id = static_cast<int>(records_.size());
    std::vector<BTC> descriptors;
    btc_manager_->GenerateBtcDescs(btc_cloud, internal_id, descriptors);
    const auto & binary_descriptors = btc_manager_->history_binary_list_.back();
    publish_current_descriptors(
      external_id, *btc_cloud, binary_descriptors, descriptors);
    if (descriptors.size() < static_cast<std::size_t>(min_btc_descriptors_)) {
      RCLCPP_DEBUG(
        get_logger(), "Skip sparse BTC descriptor: keyframe=%u btc=%zu threshold=%d",
        external_id, descriptors.size(), min_btc_descriptors_);
      write_debug_stats(
        external_id, internal_id, pcd_path, center_raw_points, btc_cloud->size(), "sparse", false,
        std::pair<int, double>{-1, 0.0}, 0, 0, descriptor_submap_frames, raw_cloud.size());
      btc_manager_->AddBtcDescs(descriptors);
      records_.push_back(DatabaseRecord{external_id, pcd_path});
      return;
    }

    std::vector<BtcLoopCandidate> loop_candidates;
    btc_manager_->SearchLoopCandidates(
      descriptors, static_cast<std::size_t>(top_k_candidates_), loop_candidates);

    bool emitted_loop = false;
    std::uint32_t output_candidate_id = 0;
    std::string debug_status = "no_loop";
    std::pair<int, double> loop_result{-1, 0.0};
    std::size_t best_loop_pairs_count = 0;
    // candidate_verify 已经给出连续几何分数；节点只执行用户配置的输出下限，
    // 不再用 BTC 内部单候选接受阈值截断 rank 2~K，给跨描述子融合保留召回率。
    const double output_score_threshold = min_loop_score_;
    for (std::size_t rank = 0; rank < loop_candidates.size(); ++rank) {
      const auto & loop = loop_candidates[rank];
      if (rank == 0) {
        loop_result = {loop.candidate_id, loop.verify_score};
        best_loop_pairs_count = loop.success_matches.size();
      }
      if (loop.verify_score < output_score_threshold || loop.candidate_id < 0 ||
        static_cast<std::size_t>(loop.candidate_id) >= records_.size())
      {
        continue;
      }

      const auto & candidate = records_[static_cast<std::size_t>(loop.candidate_id)];
      if (!emitted_loop) {
        output_candidate_id = candidate.external_id;
      }
      emitted_loop = true;
      debug_status = "emitted_top_k";
      publish_or_write_candidate(
        external_id, candidate.external_id, pcd_path, candidate.pcd_path,
        loop.verify_score, loop.relative_pose, loop.success_matches.size(), source_msg);
    }
    if (!emitted_loop && loop_result.first >= 0 && loop_result.second < output_score_threshold) {
      debug_status = "node_score_threshold";
    } else if (!emitted_loop && loop_result.first >= 0 &&
      static_cast<std::size_t>(loop_result.first) >= records_.size())
    {
      debug_status = "invalid_candidate_id";
    }
    write_debug_stats(
      external_id, internal_id, pcd_path, center_raw_points, btc_cloud->size(), debug_status, emitted_loop,
      loop_result, best_loop_pairs_count, output_candidate_id,
      descriptor_submap_frames, raw_cloud.size());

    btc_manager_->AddBtcDescs(descriptors);
    records_.push_back(DatabaseRecord{external_id, pcd_path});
  }

  BtcCloud::Ptr make_btc_cloud(const RawCloud & raw_cloud) const
  {
    auto filtered = std::make_shared<BtcCloud>();
    filtered->reserve(raw_cloud.size());
    const double min_range_sq = min_range_m_ * min_range_m_;
    const double max_range_sq = max_range_m_ * max_range_m_;

    for (const auto & point : raw_cloud.points) {
      if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
        continue;
      }
      // BTC 原实现按 Z-up 工作，先把原始 Y-up 点云统一到 X前、Y左、Z上。
      const Eigen::Vector3d source_point{point.x, point.y, point.z};
      const Eigen::Vector3d btc_point = source_to_btc_ * source_point;
      if (enable_range_filter_) {
        const double range_sq =
          btc_point.x() * btc_point.x() + btc_point.y() * btc_point.y();
        if (range_sq < min_range_sq || range_sq > max_range_sq) {
          continue;
        }
      }
      if (enable_z_filter_ && (btc_point.z() < min_z_m_ || btc_point.z() > max_z_m_)) {
        continue;
      }
      BtcPoint out;
      out.x = static_cast<float>(btc_point.x());
      out.y = static_cast<float>(btc_point.y());
      out.z = static_cast<float>(btc_point.z());
      out.intensity = point.intensity;
      filtered->push_back(out);
    }

    filtered->width = static_cast<std::uint32_t>(filtered->size());
    filtered->height = 1;
    filtered->is_dense = false;

    if (voxel_leaf_size_ <= 0.0 || filtered->empty()) {
      return filtered;
    }

    pcl::VoxelGrid<BtcPoint> voxel;
    voxel.setInputCloud(filtered);
    voxel.setLeafSize(
      static_cast<float>(voxel_leaf_size_),
      static_cast<float>(voxel_leaf_size_),
      static_cast<float>(voxel_leaf_size_));
    auto downsampled = std::make_shared<BtcCloud>();
    voxel.filter(*downsampled);
    return downsampled;
  }

  bool visualization_enabled_for(const std::uint32_t keyframe_id) const
  {
    if (!publish_descriptor_visualization_) {
      return false;
    }
    if (visualization_start_keyframe_id_ >= 0 &&
      keyframe_id < static_cast<std::uint32_t>(visualization_start_keyframe_id_))
    {
      return false;
    }
    if (visualization_end_keyframe_id_ >= 0 &&
      keyframe_id > static_cast<std::uint32_t>(visualization_end_keyframe_id_))
    {
      return false;
    }
    return true;
  }

  void publish_current_descriptors(
    const std::uint32_t keyframe_id, const BtcCloud & current_cloud,
    const std::vector<BinaryDescriptor> & binary_list,
    const std::vector<BTC> & descriptors)
  {
    if (!visualization_enabled_for(keyframe_id)) {
      return;
    }

    const auto stamp = now();
    sensor_msgs::msg::PointCloud2 cloud_msg;
    pcl::toROSMsg(current_cloud, cloud_msg);
    cloud_msg.header.frame_id = descriptor_visualization_frame_id_;
    cloud_msg.header.stamp = stamp;
    current_cloud_pub_->publish(cloud_msg);

    // intensity 直接保存 summary，RViz 可按 Intensity 给 Binary 关键点着色。
    pcl::PointCloud<pcl::PointXYZI> key_points;
    key_points.reserve(binary_list.size());
    for (const auto & binary : binary_list) {
      pcl::PointXYZI point;
      point.x = static_cast<float>(binary.location_.x());
      point.y = static_cast<float>(binary.location_.y());
      point.z = static_cast<float>(binary.location_.z());
      point.intensity = static_cast<float>(binary.summary_);
      key_points.push_back(point);
    }
    pcl::toROSMsg(key_points, cloud_msg);
    cloud_msg.header.frame_id = descriptor_visualization_frame_id_;
    cloud_msg.header.stamp = stamp;
    key_points_pub_->publish(cloud_msg);

    visualization_msgs::msg::MarkerArray descriptor_array;
    visualization_msgs::msg::Marker clear_descriptor;
    clear_descriptor.header.frame_id = descriptor_visualization_frame_id_;
    clear_descriptor.header.stamp = stamp;
    clear_descriptor.action = visualization_msgs::msg::Marker::DELETEALL;
    descriptor_array.markers.push_back(clear_descriptor);

    visualization_msgs::msg::Marker triangle_lines;
    triangle_lines.header.frame_id = descriptor_visualization_frame_id_;
    triangle_lines.header.stamp = stamp;
    triangle_lines.ns = "btc_descriptor_line";
    triangle_lines.id = 0;
    triangle_lines.type = visualization_msgs::msg::Marker::LINE_LIST;
    triangle_lines.action = visualization_msgs::msg::Marker::ADD;
    triangle_lines.pose.orientation.w = 1.0;
    triangle_lines.scale.x = descriptor_line_width_;
    triangle_lines.color.r = 0.1F;
    triangle_lines.color.g = 1.0F;
    triangle_lines.color.b = 0.15F;
    triangle_lines.color.a = 0.8F;
    triangle_lines.points.reserve(descriptors.size() * 6);
    const auto append_edge = [&triangle_lines](
      const Eigen::Vector3d & begin, const Eigen::Vector3d & end)
      {
        geometry_msgs::msg::Point point;
        point.x = begin.x();
        point.y = begin.y();
        point.z = begin.z();
        triangle_lines.points.push_back(point);
        point.x = end.x();
        point.y = end.y();
        point.z = end.z();
        triangle_lines.points.push_back(point);
      };
    for (const auto & descriptor : descriptors) {
      const auto & a = descriptor.binary_A_.location_;
      const auto & b = descriptor.binary_B_.location_;
      const auto & c = descriptor.binary_C_.location_;
      append_edge(a, b);
      append_edge(b, c);
      append_edge(c, a);
    }
    descriptor_array.markers.push_back(std::move(triangle_lines));
    descriptor_line_pub_->publish(descriptor_array);

    visualization_msgs::msg::MarkerArray summary_array;
    visualization_msgs::msg::Marker clear_summary;
    clear_summary.header.frame_id = descriptor_visualization_frame_id_;
    clear_summary.header.stamp = stamp;
    clear_summary.action = visualization_msgs::msg::Marker::DELETEALL;
    summary_array.markers.push_back(clear_summary);
    summary_array.markers.reserve(binary_list.size() + 1);
    int marker_id = 0;
    for (const auto & binary : binary_list) {
      visualization_msgs::msg::Marker text;
      text.header.frame_id = descriptor_visualization_frame_id_;
      text.header.stamp = stamp;
      text.ns = "btc_binary_summary";
      text.id = marker_id++;
      text.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
      text.action = visualization_msgs::msg::Marker::ADD;
      text.pose.position.x = binary.location_.x();
      text.pose.position.y = binary.location_.y();
      text.pose.position.z = binary.location_.z() + 0.12;
      text.pose.orientation.w = 1.0;
      text.scale.z = binary_summary_text_scale_;
      text.color.r = 1.0F;
      text.color.g = 0.85F;
      text.color.b = 0.1F;
      text.color.a = 1.0F;
      text.text = std::to_string(static_cast<int>(binary.summary_));
      summary_array.markers.push_back(std::move(text));
    }
    binary_summary_pub_->publish(summary_array);

    RCLCPP_INFO(
      get_logger(), "BTC visualization: keyframe=%u cloud=%zu binary=%zu triangles=%zu",
      keyframe_id, current_cloud.size(), binary_list.size(), descriptors.size());

    if (offline_mode_ && descriptor_visualization_rate_hz_ > 0.0) {
      // 小步等待，使低速逐帧观察时 Ctrl-C 仍能快速结束。
      const auto deadline = std::chrono::steady_clock::now() +
        std::chrono::duration<double>(1.0 / descriptor_visualization_rate_hz_);
      while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
      }
    }
  }

  void publish_or_write_candidate(
    const std::uint32_t current_id,
    const std::uint32_t candidate_id,
    const std::string & current_pcd_path,
    const std::string & candidate_pcd_path,
    const double score,
    const std::pair<Eigen::Vector3d, Eigen::Matrix3d> & transform,
    const std::size_t match_count,
    const fastlio_loop_backend::msg::Keyframe * source_msg)
  {
    const Eigen::Matrix3d btc_to_source = source_to_btc_.inverse();
    const Eigen::Vector3d source_translation = btc_to_source * transform.first;
    const Eigen::Matrix3d source_rotation = btc_to_source * transform.second * source_to_btc_;
    const auto initial_guess = transform_to_pose(source_translation, source_rotation);
    // yaw_diff 始终表达在 BTC 的 Z-up 坐标系，verifier 可直接作为绕 Z 的初值使用。
    const double yaw_diff_deg = yaw_deg_from_rotation(transform.second);

    RCLCPP_INFO(
      get_logger(),
      "BTC loop candidate: current=%u candidate=%u score=%.3f matches=%zu yaw=%.1f",
      current_id, candidate_id, score, match_count, yaw_diff_deg);

    if (write_loop_edges_) {
      write_loop_edge(
        current_id, candidate_id, yaw_diff_deg, score, current_pcd_path, candidate_pcd_path, initial_guess);
    }
    if (source_msg && publish_loop_candidates_ && loop_candidate_pub_) {
      fastlio_loop_backend::msg::LoopCandidate candidate_msg;
      candidate_msg.header = source_msg->header;
      candidate_msg.current_id = current_id;
      candidate_msg.candidate_id = candidate_id;
      candidate_msg.yaw_diff_deg = yaw_diff_deg;
      candidate_msg.sc_distance = 0.0;
      candidate_msg.session_dir = session_dir_.string();
      candidate_msg.current_pcd_path = current_pcd_path;
      candidate_msg.candidate_pcd_path = candidate_pcd_path;
      candidate_msg.source = candidate_source_;
      candidate_msg.descriptor_score = score;
      candidate_msg.has_initial_guess = publish_initial_guess_;
      if (publish_initial_guess_) {
        candidate_msg.initial_guess = initial_guess;
      }
      loop_candidate_pub_->publish(candidate_msg);
    }
  }

  void ensure_session(const std::string & session_dir)
  {
    const auto resolved_session = session_dir.empty() ? std::filesystem::path(".") : std::filesystem::path(session_dir);
    if (resolved_session == session_dir_) {
      return;
    }

    // 必须在切换路径、输出流和 BTC 数据库之前补齐旧 session 的尾帧，
    // 否则尾帧会被写入新 session，或在清缓存时永久丢失。
    if (!offline_mode_) {
      const std::size_t pending_before = pending_online_keyframes();
      if (pending_before > 0) {
        const std::size_t flushed = process_pending_online_keyframes(true);
        RCLCPP_INFO(
          get_logger(), "BTC descriptor submap session-switch flush: pending=%zu processed=%zu",
          pending_before, flushed);
      }
    }

    session_dir_ = resolved_session;
    online_keyframes_.clear();
    has_last_online_input_time_ = false;
    reset_manager();
    loop_edges_path_ = resolve_session_path(loop_edges_file_);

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
        loop_edges_stream_
          << "# current_id candidate_id yaw_diff_deg sc_distance current_pcd candidate_pcd "
          << "source descriptor_score has_initial_guess tx ty tz qx qy qz qw\n";
        loop_edges_stream_.flush();
      }
    }
    if (write_debug_stats_) {
      debug_stats_path_ = resolve_session_path(debug_stats_file_);
      debug_stats_stream_.close();
      bool needs_header =
        overwrite_debug_stats_ || !std::filesystem::exists(debug_stats_path_) ||
        std::filesystem::file_size(debug_stats_path_) == 0;
      bool truncate_file = overwrite_debug_stats_;

      if (!overwrite_debug_stats_ && std::filesystem::exists(debug_stats_path_) &&
        std::filesystem::file_size(debug_stats_path_) > 0)
      {
        std::ifstream existing_stream(debug_stats_path_);
        std::string existing_header;
        if (!existing_stream || !std::getline(existing_stream, existing_header)) {
          throw std::runtime_error("failed to read debug CSV header: " + debug_stats_path_.string());
        }
        if (!existing_header.empty() && existing_header.back() == '\r') {
          existing_header.pop_back();
        }
        if (existing_header != debug_stats_header_line()) {
          // 旧版 CSV（例如 46 列）不能和新 schema 混写；保留原文件并选择空闲备份名。
          std::filesystem::path backup_path = debug_stats_path_.string() + ".schema_backup";
          std::size_t suffix = 1;
          while (std::filesystem::exists(backup_path)) {
            backup_path =
              debug_stats_path_.string() + ".schema_backup." + std::to_string(suffix++);
          }
          std::filesystem::rename(debug_stats_path_, backup_path);
          RCLCPP_WARN(
            get_logger(),
            "BTC debug CSV schema mismatch; preserved old file as %s and rebuilt %s",
            backup_path.string().c_str(), debug_stats_path_.string().c_str());
          needs_header = true;
          truncate_file = true;
        }
      }

      const auto open_mode = truncate_file ?
        (std::ios::out | std::ios::trunc) : (std::ios::out | std::ios::app);
      debug_stats_stream_.open(debug_stats_path_, open_mode);
      if (!debug_stats_stream_) {
        throw std::runtime_error("failed to open " + debug_stats_path_.string());
      }
      if (needs_header) {
        write_debug_stats_header(debug_stats_stream_);
        debug_stats_stream_.flush();
      }
    }

    RCLCPP_INFO(get_logger(), "BTC session: %s", session_dir_.string().c_str());
  }

  std::filesystem::path resolve_session_path(const std::string & path) const
  {
    return resolve_path(session_dir_, std::filesystem::path(path));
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

  void write_loop_edge(
    const std::uint32_t current_id,
    const std::uint32_t candidate_id,
    const double yaw_diff_deg,
    const double score,
    const std::string & current_pcd_path,
    const std::string & candidate_pcd_path,
    const geometry_msgs::msg::Pose & initial_guess)
  {
    if (!loop_edges_stream_) {
      return;
    }
    loop_edges_stream_ << current_id << ' ' << candidate_id << ' '
                       << std::fixed << std::setprecision(6) << yaw_diff_deg << ' '
                       << 0.0 << ' ' << current_pcd_path << ' ' << candidate_pcd_path << ' '
                       << candidate_source_ << ' ' << score << ' ' << (publish_initial_guess_ ? 1 : 0) << ' '
                       << std::setprecision(9)
                       << initial_guess.position.x << ' ' << initial_guess.position.y << ' '
                       << initial_guess.position.z << ' ' << initial_guess.orientation.x << ' '
                       << initial_guess.orientation.y << ' ' << initial_guess.orientation.z << ' '
                       << initial_guess.orientation.w << '\n';
    loop_edges_stream_.flush();
  }

  std::string debug_stats_header_line() const
  {
    return
      "external_id,internal_id,status,emitted_loop,output_candidate_id,pcd_path,"
      "raw_points,filtered_points,input_points,plane_count,binary_descriptor_count,btc_descriptor_count,"
      "database_frames_before,selector_db_entries,selector_skip_near_rejected,"
      "selector_rough_checked,selector_rough_rejected,selector_rough_passed,"
      "selector_similarity_checked,selector_similarity_rejected,selector_similarity_passed,"
      "selector_useful_matches,selector_voted_frames,selector_vote_threshold_passed,"
      "selector_vote_threshold_rejected,selector_max_vote,selector_max_vote_frame,"
      "selector_candidate_count,verify_calls,verify_vote_threshold_passed,"
      "verify_vote_threshold_rejected,verify_max_vote,verify_max_vote_frame,"
      "verify_max_success_matches,best_score,best_candidate_internal_id,best_match_count,"
      "passed_icp_threshold,loop_result_internal_id,loop_result_score,loop_pairs_count,"
      "min_loop_score,btc_icp_threshold,skip_near_num,rough_dis_threshold,similarity_threshold,"
      "descriptor_submap_frames,descriptor_submap_raw_points,descriptor_submap_half_window";
  }

  void write_debug_stats_header(std::ostream & out) const
  {
    out << debug_stats_header_line() << '\n';
  }

  void write_debug_stats(
    const std::uint32_t external_id,
    const int internal_id,
    const std::string & pcd_path,
    const std::size_t raw_points,
    const std::size_t filtered_points,
    const std::string & status,
    const bool emitted_loop,
    const std::pair<int, double> & loop_result,
    const std::size_t loop_pairs_count,
    const std::uint32_t output_candidate_id,
    const std::size_t descriptor_submap_frames,
    const std::size_t descriptor_submap_raw_points)
  {
    if (!write_debug_stats_ || !debug_stats_stream_) {
      return;
    }

    const BtcDebugStats stats = btc_manager_ ? btc_manager_->LastDebugStats() : BtcDebugStats{};
    debug_stats_stream_ << external_id << ',' << internal_id << ',' << status << ','
                        << (emitted_loop ? 1 : 0) << ',' << output_candidate_id << ','
                        << pcd_path << ',' << raw_points << ',' << filtered_points << ','
                        << stats.input_points << ',' << stats.plane_count << ','
                        << stats.binary_descriptor_count << ',' << stats.btc_descriptor_count << ','
                        << records_.size() << ',' << stats.selector_db_entries << ','
                        << stats.selector_skip_near_rejected << ',' << stats.selector_rough_checked << ','
                        << stats.selector_rough_rejected << ',' << stats.selector_rough_passed << ','
                        << stats.selector_similarity_checked << ',' << stats.selector_similarity_rejected << ','
                        << stats.selector_similarity_passed << ',' << stats.selector_useful_matches << ','
                        << stats.selector_voted_frames << ',' << stats.selector_vote_threshold_passed << ','
                        << stats.selector_vote_threshold_rejected << ',' << std::fixed << std::setprecision(6)
                        << stats.selector_max_vote << ',' << stats.selector_max_vote_frame << ','
                        << stats.selector_candidate_count << ',' << stats.verify_calls << ','
                        << stats.verify_vote_threshold_passed << ',' << stats.verify_vote_threshold_rejected << ','
                        << stats.verify_max_vote << ',' << stats.verify_max_vote_frame << ','
                        << stats.verify_max_success_matches << ',' << stats.best_score << ','
                        << stats.best_candidate_id << ',' << stats.best_match_count << ','
                        << (stats.passed_icp_threshold ? 1 : 0) << ','
                        << loop_result.first << ',' << loop_result.second << ',' << loop_pairs_count << ','
                        << min_loop_score_ << ',' << btc_config_.icp_threshold_ << ','
                        << btc_config_.skip_near_num_ << ',' << btc_config_.rough_dis_threshold_ << ','
                        << btc_config_.similarity_threshold_ << ',' << descriptor_submap_frames << ','
                        << descriptor_submap_raw_points << ',' << descriptor_submap_half_window_ << '\n';
    debug_stats_stream_.flush();
  }

  bool offline_mode_{false};
  std::string session_dir_param_;
  std::string poses_file_{"poses_raw.txt"};
  std::string keyframe_topic_;
  std::string loop_candidate_topic_;
  bool publish_loop_candidates_{true};
  bool write_loop_edges_{true};
  std::string loop_edges_file_{"loop_edges_btc.txt"};
  bool overwrite_loop_edges_{false};
  std::string candidate_source_{"btc"};
  int top_k_candidates_{5};
  int descriptor_submap_half_window_{2};
  double descriptor_submap_flush_timeout_sec_{3.0};
  int min_btc_descriptors_{4};
  double min_loop_score_{0.0};
  bool publish_initial_guess_{true};
  bool write_debug_stats_{true};
  std::string debug_stats_file_{"btc_debug_stats.csv"};
  bool overwrite_debug_stats_{false};
  bool publish_descriptor_visualization_{false};
  std::string descriptor_visualization_frame_id_{"btc_descriptor_frame"};
  std::string current_cloud_topic_{"/cloud_current"};
  std::string key_points_topic_{"/cloud_key_points"};
  std::string descriptor_line_topic_{"/descriptor_line"};
  std::string binary_summary_topic_{"/binary_summary"};
  double descriptor_visualization_rate_hz_{0.0};
  int visualization_start_keyframe_id_{-1};
  int visualization_end_keyframe_id_{-1};
  bool stop_after_visualization_end_{false};
  double binary_summary_text_scale_{0.35};
  double descriptor_line_width_{0.035};

  std::string source_forward_axis_{"z"};
  std::string source_left_axis_{"x"};
  std::string source_up_axis_{"y"};
  double source_forward_sign_{1.0};
  double source_left_sign_{1.0};
  double source_up_sign_{1.0};
  Eigen::Matrix3d source_to_btc_{Eigen::Matrix3d::Identity()};

  bool enable_range_filter_{true};
  double min_range_m_{1.0};
  double max_range_m_{35.0};
  bool enable_z_filter_{false};
  double min_z_m_{-5.0};
  double max_z_m_{5.0};
  double voxel_leaf_size_{0.25};

  ConfigSetting btc_config_;
  std::unique_ptr<BtcDescManager> btc_manager_;
  std::vector<DatabaseRecord> records_;
  std::deque<OnlineKeyframeRecord> online_keyframes_;
  std::chrono::steady_clock::time_point last_online_input_time_{};
  bool has_last_online_input_time_{false};

  std::filesystem::path session_dir_;
  std::filesystem::path loop_edges_path_;
  std::filesystem::path debug_stats_path_;
  std::ofstream loop_edges_stream_;
  std::ofstream debug_stats_stream_;

  rclcpp::Subscription<fastlio_loop_backend::msg::Keyframe>::SharedPtr keyframe_sub_;
  rclcpp::Publisher<fastlio_loop_backend::msg::LoopCandidate>::SharedPtr loop_candidate_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr current_cloud_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr key_points_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr descriptor_line_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr binary_summary_pub_;
  rclcpp::TimerBase::SharedPtr online_flush_timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<BtcLoopDetectorNode>();
  if (node->offline_mode()) {
    node->run_offline();
  } else {
    rclcpp::spin(node);
  }
  rclcpp::shutdown();
  return 0;
}
