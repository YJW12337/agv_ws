#include <livox_ros_driver2/msg/custom_msg.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace
{

double stamp_to_sec(const builtin_interfaces::msg::Time & stamp)
{
  return static_cast<double>(stamp.sec) + static_cast<double>(stamp.nanosec) * 1e-9;
}

double yaw_from_odom(const nav_msgs::msg::Odometry & odom)
{
  const auto & q = odom.pose.pose.orientation;
  const double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
  const double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
  return std::atan2(siny_cosp, cosy_cosp);
}

double normalize_angle_rad(double angle)
{
  while (angle > M_PI) {
    angle -= 2.0 * M_PI;
  }
  while (angle < -M_PI) {
    angle += 2.0 * M_PI;
  }
  return angle;
}

double rad_to_deg(const double rad)
{
  return rad * 180.0 / M_PI;
}

struct Rpy
{
  double roll{0.0};
  double pitch{0.0};
  double yaw{0.0};
};

Rpy rpy_from_odom(const nav_msgs::msg::Odometry & odom)
{
  const auto & q = odom.pose.pose.orientation;
  Rpy rpy;
  const double sinr_cosp = 2.0 * (q.w * q.x + q.y * q.z);
  const double cosr_cosp = 1.0 - 2.0 * (q.x * q.x + q.y * q.y);
  rpy.roll = std::atan2(sinr_cosp, cosr_cosp);

  const double sinp = 2.0 * (q.w * q.y - q.z * q.x);
  if (std::abs(sinp) >= 1.0) {
    rpy.pitch = std::copysign(M_PI / 2.0, sinp);
  } else {
    rpy.pitch = std::asin(sinp);
  }

  rpy.yaw = yaw_from_odom(odom);
  return rpy;
}

double max_offset_time_sec(const livox_ros_driver2::msg::CustomMsg & msg)
{
  uint32_t max_offset = 0;
  for (const auto & point : msg.points) {
    max_offset = std::max(max_offset, point.offset_time);
  }
  return static_cast<double>(max_offset) * 1e-9;
}

enum class RawLidarMsgType
{
  LivoxCustom,
  PointCloud2,
};

enum class PointCloud2TimestampMode
{
  Auto,
  Absolute,
  Relative,
};

std::string to_lower_copy(std::string value)
{
  std::transform(
    value.begin(), value.end(), value.begin(),
    [](const unsigned char c) { return static_cast<char>(std::tolower(c)); });
  return value;
}

RawLidarMsgType parse_raw_lidar_msg_type(const std::string & value)
{
  const std::string normalized = to_lower_copy(value);
  if (normalized == "livox_custom" || normalized == "livox" || normalized == "custommsg") {
    return RawLidarMsgType::LivoxCustom;
  }
  if (normalized == "pointcloud2" || normalized == "pc2" || normalized == "sensor_msgs/pointcloud2") {
    return RawLidarMsgType::PointCloud2;
  }
  throw std::runtime_error(
    "raw_lidar_msg_type must be one of livox_custom or pointcloud2, got " + value);
}

PointCloud2TimestampMode parse_pointcloud2_timestamp_mode(const std::string & value)
{
  const std::string normalized = to_lower_copy(value);
  if (normalized == "auto") {
    return PointCloud2TimestampMode::Auto;
  }
  if (normalized == "absolute" || normalized == "abs") {
    return PointCloud2TimestampMode::Absolute;
  }
  if (normalized == "relative" || normalized == "rel") {
    return PointCloud2TimestampMode::Relative;
  }
  throw std::runtime_error(
    "pointcloud2_timestamp_mode must be auto, absolute, or relative, got " + value);
}

const char * to_string(const RawLidarMsgType type)
{
  return type == RawLidarMsgType::PointCloud2 ? "pointcloud2" : "livox_custom";
}

int pointcloud2_point_count(const sensor_msgs::msg::PointCloud2 & msg)
{
  const auto count = static_cast<uint64_t>(msg.width) * static_cast<uint64_t>(msg.height);
  if (count > static_cast<uint64_t>(std::numeric_limits<int>::max())) {
    return std::numeric_limits<int>::max();
  }
  return static_cast<int>(count);
}

int pointcloud2_field_index(
  const sensor_msgs::msg::PointCloud2 & msg,
  const std::string & field_name)
{
  for (std::size_t i = 0; i < msg.fields.size(); ++i) {
    if (msg.fields[i].name == field_name) {
      return static_cast<int>(i);
    }
  }
  return -1;
}

template<typename T>
bool pointcloud2_field_range(
  const sensor_msgs::msg::PointCloud2 & msg,
  const std::string & field_name,
  double & min_value,
  double & max_value)
{
  try {
    sensor_msgs::PointCloud2ConstIterator<T> iter(msg, field_name);
    sensor_msgs::PointCloud2ConstIterator<T> iter_end(msg, field_name);
    iter_end += pointcloud2_point_count(msg);

    bool has_value = false;
    for (; iter != iter_end; ++iter) {
      const double value = static_cast<double>(*iter);
      if (!std::isfinite(value)) {
        continue;
      }
      if (!has_value) {
        min_value = value;
        max_value = value;
        has_value = true;
      } else {
        min_value = std::min(min_value, value);
        max_value = std::max(max_value, value);
      }
    }
    return has_value;
  } catch (const std::runtime_error &) {
    return false;
  }
}

bool pointcloud2_timestamp_range_sec(
  const sensor_msgs::msg::PointCloud2 & msg,
  const std::string & field_name,
  double & min_timestamp,
  double & max_timestamp)
{
  const int field_index = pointcloud2_field_index(msg, field_name);
  if (field_index < 0) {
    return false;
  }

  const auto datatype = msg.fields[static_cast<std::size_t>(field_index)].datatype;
  if (datatype == sensor_msgs::msg::PointField::FLOAT64) {
    return pointcloud2_field_range<double>(msg, field_name, min_timestamp, max_timestamp);
  }
  if (datatype == sensor_msgs::msg::PointField::FLOAT32) {
    return pointcloud2_field_range<float>(msg, field_name, min_timestamp, max_timestamp);
  }
  return false;
}

std::string join_warnings(const std::vector<std::string> & warnings)
{
  if (warnings.empty()) {
    return "OK";
  }
  std::ostringstream out;
  for (std::size_t i = 0; i < warnings.size(); ++i) {
    if (i > 0) {
      out << '|';
    }
    out << warnings[i];
  }
  return out.str();
}

std::string make_timestamp_session_name()
{
  const auto now = std::chrono::system_clock::now();
  const std::time_t now_time = std::chrono::system_clock::to_time_t(now);
  std::tm local_time {};
  localtime_r(&now_time, &local_time);

  std::ostringstream out;
  out << std::put_time(&local_time, "%Y-%m-%d_%H-%M-%S");
  return out.str();
}

}  // namespace

class FastlioRuntimeLoggerNode final : public rclcpp::Node
{
public:
  FastlioRuntimeLoggerNode()
  : Node("fastlio_runtime_logger_node")
  {
    raw_lidar_topic_ = declare_parameter<std::string>("raw_lidar_topic", "/livox/lidar");
    raw_lidar_msg_type_param_ =
      declare_parameter<std::string>("raw_lidar_msg_type", "livox_custom");
    pointcloud2_timestamp_field_ =
      declare_parameter<std::string>("pointcloud2_timestamp_field", "timestamp");
    pointcloud2_timestamp_mode_param_ =
      declare_parameter<std::string>("pointcloud2_timestamp_mode", "auto");
    pointcloud2_default_scan_duration_sec_ =
      declare_parameter<double>("pointcloud2_default_scan_duration_sec", 0.1);
    imu_topic_ = declare_parameter<std::string>("imu_topic", "/livox/imu");
    odom_topic_ = declare_parameter<std::string>("odom_topic", "/Odometry");
    effective_cloud_topic_ = declare_parameter<std::string>("effective_cloud_topic", "/cloud_effected");
    mapping_quality_topic_ =
      declare_parameter<std::string>("mapping_quality_topic", "/fastlio/mapping_quality");
    output_root_dir_ =
      declare_parameter<std::string>("output_root_dir", "mapping_sessions");
    session_name_ = declare_parameter<std::string>("session_name", "");
    output_dir_ = declare_parameter<std::string>("output_dir", "");
    log_file_name_ = declare_parameter<std::string>("log_file_name", "fastlio_runtime_log.csv");
    imu_timing_log_enable_ = declare_parameter<bool>("imu_timing_log_enable", false);
    imu_timing_log_file_name_ =
      declare_parameter<std::string>("imu_timing_log_file_name", "rslidar_imu_timing_log.csv");
    imu_timing_warn_wall_gap_ms_ =
      declare_parameter<double>("imu_timing_warn_wall_gap_ms", 50.0);
    imu_timing_warn_stamp_gap_ms_ =
      declare_parameter<double>("imu_timing_warn_stamp_gap_ms", 50.0);
    imu_timing_burst_wall_interval_ms_ =
      declare_parameter<double>("imu_timing_burst_wall_interval_ms", 1.0);
    imu_timing_burst_stamp_interval_ms_ =
      declare_parameter<double>("imu_timing_burst_stamp_interval_ms", 2.0);
    imu_qos_reliable_ = declare_parameter<bool>("imu_qos_reliable", false);
    imu_qos_depth_ = declare_parameter<int>("imu_qos_depth", 20);
    max_match_time_diff_sec_ = declare_parameter<double>("max_match_time_diff_sec", 0.5);
    imu_diff_warn_sec_ = declare_parameter<double>("imu_diff_warn_sec", 0.05);
    process_time_warn_ms_ = declare_parameter<double>("process_time_warn_ms", 200.0);
    min_imu_count_for_scan_ = declare_parameter<int>("min_imu_count_for_scan", 1);
    min_raw_points_ = declare_parameter<int>("min_raw_points", 1000);
    min_effective_points_ = declare_parameter<int>("min_effective_points", 10);
    min_effective_ratio_ = declare_parameter<double>("min_effective_ratio", 0.01);
    max_mean_residual_m_ = declare_parameter<double>("max_mean_residual_m", 0.15);
    max_p95_residual_m_ = declare_parameter<double>("max_p95_residual_m", 0.30);
    max_position_sigma_m_ = declare_parameter<double>("max_position_sigma_m", 0.50);
    max_rotation_sigma_deg_ = declare_parameter<double>("max_rotation_sigma_deg", 5.0);
    max_odom_accel_mps2_ = declare_parameter<double>("max_odom_accel_mps2", 5.0);
    max_yaw_accel_degps2_ = declare_parameter<double>("max_yaw_accel_degps2", 300.0);
    buffer_keep_sec_ = declare_parameter<double>("buffer_keep_sec", 15.0);

    validate_parameters();
    prepare_log_file();

    if (raw_lidar_msg_type_ == RawLidarMsgType::PointCloud2) {
      raw_lidar_pc2_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        raw_lidar_topic_, rclcpp::SensorDataQoS(),
        std::bind(&FastlioRuntimeLoggerNode::raw_pointcloud2_callback, this, std::placeholders::_1));
    } else {
      raw_lidar_livox_sub_ = create_subscription<livox_ros_driver2::msg::CustomMsg>(
        raw_lidar_topic_, rclcpp::QoS(100),
        std::bind(&FastlioRuntimeLoggerNode::raw_livox_callback, this, std::placeholders::_1));
    }
    auto imu_qos = rclcpp::QoS(rclcpp::KeepLast(std::max(1, imu_qos_depth_)));
    if (imu_qos_reliable_) {
      imu_qos.reliable();
    } else {
      imu_qos.best_effort();
    }
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      imu_topic_, imu_qos,
      std::bind(&FastlioRuntimeLoggerNode::imu_callback, this, std::placeholders::_1));
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic_, rclcpp::QoS(100),
      std::bind(&FastlioRuntimeLoggerNode::odom_callback, this, std::placeholders::_1));
    effective_cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      effective_cloud_topic_, rclcpp::QoS(100),
      std::bind(&FastlioRuntimeLoggerNode::effective_cloud_callback, this, std::placeholders::_1));
    mapping_quality_sub_ = create_subscription<std_msgs::msg::Float64MultiArray>(
      mapping_quality_topic_, rclcpp::QoS(20),
      std::bind(&FastlioRuntimeLoggerNode::mapping_quality_callback, this, std::placeholders::_1));

    RCLCPP_INFO(
      get_logger(),
      "FAST-LIO runtime log: lidar=%s type=%s imu=%s imu_qos=%s depth=%d odom=%s effective=%s quality=%s file=%s",
      raw_lidar_topic_.c_str(), to_string(raw_lidar_msg_type_), imu_topic_.c_str(),
      imu_qos_reliable_ ? "reliable" : "best_effort", std::max(1, imu_qos_depth_),
      odom_topic_.c_str(), effective_cloud_topic_.c_str(), mapping_quality_topic_.c_str(),
      log_path_.string().c_str());
  }

private:
  struct LidarRecord
  {
    std::string frame_id;
    double stamp{0.0};
    double end_stamp{0.0};
    double scan_duration_sec{0.0};
    double period_sec{std::numeric_limits<double>::quiet_NaN()};
    double latest_imu_time{std::numeric_limits<double>::quiet_NaN()};
    double latest_received_imu_time{std::numeric_limits<double>::quiet_NaN()};
    double lidar_imu_time_diff{std::numeric_limits<double>::quiet_NaN()};
    int imu_count_for_scan{0};
    int raw_points{0};
    std::chrono::steady_clock::time_point received_wall_time;
  };

  struct CloudPointCount
  {
    double stamp{0.0};
    int points{0};
  };

  struct MatchedPointCount
  {
    int points{-1};
    double stamp{std::numeric_limits<double>::quiet_NaN()};
    double stamp_diff{std::numeric_limits<double>::quiet_NaN()};
  };

  struct MappingQualityRecord
  {
    double stamp{std::numeric_limits<double>::quiet_NaN()};
    double residual_mean_m{std::numeric_limits<double>::quiet_NaN()};
    double residual_rms_m{std::numeric_limits<double>::quiet_NaN()};
    double residual_p95_m{std::numeric_limits<double>::quiet_NaN()};
    double residual_max_m{std::numeric_limits<double>::quiet_NaN()};
    int undistorted_points{-1};
    int downsampled_points{-1};
    int effective_points{-1};
    double effective_ratio{std::numeric_limits<double>::quiet_NaN()};
    int map_points{-1};
  };

  struct MatchedMappingQuality : MappingQualityRecord
  {
    double stamp_diff{std::numeric_limits<double>::quiet_NaN()};
    bool matched{false};
  };

  struct OdomPoseSample
  {
    double stamp{std::numeric_limits<double>::quiet_NaN()};
    double x{0.0};
    double y{0.0};
    double z{0.0};
    double roll{0.0};
    double pitch{0.0};
    double yaw{0.0};
    double speed_mps{std::numeric_limits<double>::quiet_NaN()};
    double yaw_rate_degps{std::numeric_limits<double>::quiet_NaN()};
  };

  struct OdomDeltaMetrics
  {
    double dt_sec{std::numeric_limits<double>::quiet_NaN()};
    double delta_m{std::numeric_limits<double>::quiet_NaN()};
    double delta_xy_m{std::numeric_limits<double>::quiet_NaN()};
    double delta_z_m{std::numeric_limits<double>::quiet_NaN()};
    double delta_roll_deg{std::numeric_limits<double>::quiet_NaN()};
    double delta_pitch_deg{std::numeric_limits<double>::quiet_NaN()};
    double delta_yaw_deg{std::numeric_limits<double>::quiet_NaN()};
    double speed_mps{std::numeric_limits<double>::quiet_NaN()};
    double yaw_rate_degps{std::numeric_limits<double>::quiet_NaN()};
    double accel_mps2{std::numeric_limits<double>::quiet_NaN()};
    double yaw_accel_degps2{std::numeric_limits<double>::quiet_NaN()};
  };

  void validate_parameters()
  {
    raw_lidar_msg_type_ = parse_raw_lidar_msg_type(raw_lidar_msg_type_param_);
    pointcloud2_timestamp_mode_ = parse_pointcloud2_timestamp_mode(pointcloud2_timestamp_mode_param_);
    if (pointcloud2_default_scan_duration_sec_ < 0.0) {
      throw std::runtime_error("pointcloud2_default_scan_duration_sec must be non-negative");
    }
    if (max_match_time_diff_sec_ < 0.0) {
      throw std::runtime_error("max_match_time_diff_sec must be non-negative");
    }
    if (imu_diff_warn_sec_ < 0.0) {
      throw std::runtime_error("imu_diff_warn_sec must be non-negative");
    }
    if (process_time_warn_ms_ < 0.0) {
      throw std::runtime_error("process_time_warn_ms must be non-negative");
    }
    if (min_effective_ratio_ < 0.0 || max_mean_residual_m_ < 0.0 ||
      max_p95_residual_m_ < 0.0 || max_position_sigma_m_ < 0.0 ||
      max_rotation_sigma_deg_ < 0.0 || max_odom_accel_mps2_ < 0.0 ||
      max_yaw_accel_degps2_ < 0.0)
    {
      throw std::runtime_error("mapping quality thresholds must be non-negative");
    }
    if (buffer_keep_sec_ <= 0.0) {
      throw std::runtime_error("buffer_keep_sec must be positive");
    }
    if (imu_qos_depth_ <= 0) {
      throw std::runtime_error("imu_qos_depth must be positive");
    }
    if (imu_timing_warn_wall_gap_ms_ < 0.0 || imu_timing_warn_stamp_gap_ms_ < 0.0 ||
      imu_timing_burst_wall_interval_ms_ < 0.0 || imu_timing_burst_stamp_interval_ms_ < 0.0)
    {
      throw std::runtime_error("imu timing thresholds must be non-negative");
    }
  }

  void prepare_log_file()
  {
    if (!output_dir_.empty()) {
      session_dir_ = std::filesystem::path(output_dir_);
    } else {
      const auto resolved_session_name = session_name_.empty() ? make_timestamp_session_name() : session_name_;
      session_dir_ = std::filesystem::path(output_root_dir_) / resolved_session_name;
    }

    log_dir_ = session_dir_ / "log";
    log_path_ = log_dir_ / log_file_name_;
    std::filesystem::create_directories(log_dir_);

    const bool need_header = !std::filesystem::exists(log_path_) || std::filesystem::file_size(log_path_) == 0;
    log_stream_.open(log_path_, std::ios::app);
    if (!log_stream_) {
      throw std::runtime_error("failed to open " + log_path_.string());
    }
    log_stream_ << std::fixed << std::setprecision(9);
    if (need_header) {
      log_stream_
        << "frame_id,lidar_header_time,lidar_end_time,lidar_scan_duration_sec,lidar_period_sec,"
        << "latest_imu_time,latest_received_imu_time,lidar_imu_time_diff,imu_count_for_scan,"
        << "raw_points,effective_points,effective_cloud_time,effective_cloud_time_diff,"
        << "odom_header_time,odom_lidar_end_time_diff,total_process_time_ms,"
        << "x,y,z,roll,pitch,yaw,warning_type,"
        << "lidar_imu_diff,process_time_ms,odom_dt_sec,odom_delta_m,odom_delta_xy_m,"
        << "odom_delta_z_m,odom_delta_roll_deg,odom_delta_pitch_deg,odom_delta_yaw_deg,"
        << "odom_speed_mps,odom_yaw_rate_degps,"
        << "mapping_quality_time,mapping_quality_time_diff,match_residual_mean_m,"
        << "match_residual_rms_m,match_residual_p95_m,match_residual_max_m,"
        << "undistorted_points,downsampled_points,quality_effective_points,effective_ratio,map_points,"
        << "pose_cov_x,pose_cov_y,pose_cov_z,pose_cov_roll,pose_cov_pitch,pose_cov_yaw,"
        << "position_sigma_max_m,rotation_sigma_max_deg,odom_accel_mps2,odom_yaw_accel_degps2\n";
      log_stream_.flush();
    }

    if (imu_timing_log_enable_) {
      imu_timing_log_path_ = log_dir_ / imu_timing_log_file_name_;
      const bool imu_need_header = !std::filesystem::exists(imu_timing_log_path_) ||
        std::filesystem::file_size(imu_timing_log_path_) == 0;
      imu_timing_log_stream_.open(imu_timing_log_path_, std::ios::app);
      if (!imu_timing_log_stream_) {
        throw std::runtime_error("failed to open " + imu_timing_log_path_.string());
      }
      imu_timing_log_stream_ << std::fixed << std::setprecision(9);
      if (imu_need_header) {
        imu_timing_log_stream_
          << "row,source,recv_wall_sec,header_stamp,wall_interval_ms,stamp_interval_ms,"
          << "wall_minus_stamp_delta_ms,warning_type\n";
        imu_timing_log_stream_.flush();
      }
    }
  }

  void imu_callback(const sensor_msgs::msg::Imu::SharedPtr msg)
  {
    const double stamp = stamp_to_sec(msg->header.stamp);
    write_imu_timing(stamp);
    latest_imu_time_ = stamp;
    imu_times_.push_back(stamp);
    prune_imu_buffer(stamp);
  }

  void write_imu_timing(const double stamp)
  {
    if (!imu_timing_log_enable_ || !imu_timing_log_stream_.is_open()) {
      return;
    }

    const auto wall_now = std::chrono::steady_clock::now();
    const double wall_sec =
      std::chrono::duration<double>(wall_now.time_since_epoch()).count();
    double wall_interval_ms = std::numeric_limits<double>::quiet_NaN();
    double stamp_interval_ms = std::numeric_limits<double>::quiet_NaN();
    double wall_minus_stamp_delta_ms = std::numeric_limits<double>::quiet_NaN();
    std::vector<std::string> warnings;

    if (has_last_imu_timing_) {
      wall_interval_ms = std::chrono::duration<double, std::milli>(
        wall_now - last_imu_timing_wall_time_).count();
      stamp_interval_ms = (stamp - last_imu_timing_stamp_) * 1000.0;
      wall_minus_stamp_delta_ms = wall_interval_ms - stamp_interval_ms;
      if (stamp_interval_ms < 0.0) {
        warnings.emplace_back("STAMP_LOOPBACK");
      }
      if (imu_timing_warn_wall_gap_ms_ > 0.0 &&
        wall_interval_ms > imu_timing_warn_wall_gap_ms_)
      {
        warnings.emplace_back("WALL_GAP");
      }
      if (imu_timing_warn_stamp_gap_ms_ > 0.0 &&
        stamp_interval_ms > imu_timing_warn_stamp_gap_ms_)
      {
        warnings.emplace_back("STAMP_GAP");
      }
      // wall 很小但 stamp 正常推进，说明回调正在批量消化之前积压的 IMU。
      if (imu_timing_burst_wall_interval_ms_ > 0.0 &&
        imu_timing_burst_stamp_interval_ms_ > 0.0 &&
        wall_interval_ms < imu_timing_burst_wall_interval_ms_ &&
        stamp_interval_ms > imu_timing_burst_stamp_interval_ms_)
      {
        warnings.emplace_back("BURST_ARRIVAL");
      }
    }

    imu_timing_log_stream_
      << imu_timing_row_++ << ",runtime_logger_sub,"
      << wall_sec << ','
      << stamp << ','
      << wall_interval_ms << ','
      << stamp_interval_ms << ','
      << wall_minus_stamp_delta_ms << ','
      << join_warnings(warnings) << '\n';
    if (!warnings.empty() || imu_timing_row_ % 100 == 0) {
      imu_timing_log_stream_.flush();
    }

    last_imu_timing_wall_time_ = wall_now;
    last_imu_timing_stamp_ = stamp;
    has_last_imu_timing_ = true;
  }

  void raw_livox_callback(const livox_ros_driver2::msg::CustomMsg::SharedPtr msg)
  {
    const double stamp = stamp_to_sec(msg->header.stamp);
    const double scan_duration_sec = max_offset_time_sec(*msg);
    const double end_stamp = stamp + scan_duration_sec;
    LidarRecord record;
    record.frame_id = msg->header.frame_id;
    record.stamp = stamp;
    record.end_stamp = end_stamp;
    record.scan_duration_sec = scan_duration_sec;
    record.period_sec = std::isfinite(last_lidar_stamp_) ? stamp - last_lidar_stamp_ :
      std::numeric_limits<double>::quiet_NaN();
    record.latest_imu_time = latest_imu_at_or_before(end_stamp);
    record.latest_received_imu_time = latest_imu_time_;
    record.lidar_imu_time_diff =
      std::isfinite(record.latest_imu_time) ? record.latest_imu_time - end_stamp :
      std::numeric_limits<double>::quiet_NaN();
    record.raw_points = static_cast<int>(msg->point_num);
    record.received_wall_time = std::chrono::steady_clock::now();

    record.imu_count_for_scan = count_imu_between(stamp, end_stamp);
    last_lidar_stamp_ = stamp;

    lidar_records_.push_back(record);
    prune_lidar_buffer(end_stamp);
  }

  void raw_pointcloud2_callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    const double header_stamp = stamp_to_sec(msg->header.stamp);
    double end_stamp = header_stamp + pointcloud2_default_scan_duration_sec_;
    double scan_duration_sec = pointcloud2_default_scan_duration_sec_;

    double min_point_time = std::numeric_limits<double>::quiet_NaN();
    double max_point_time = std::numeric_limits<double>::quiet_NaN();
    if (pointcloud2_timestamp_range_sec(
        *msg, pointcloud2_timestamp_field_, min_point_time, max_point_time))
    {
      const bool use_absolute_time = pointcloud2_timestamp_mode_ == PointCloud2TimestampMode::Absolute ||
        (pointcloud2_timestamp_mode_ == PointCloud2TimestampMode::Auto &&
        std::abs(min_point_time - header_stamp) <=
        std::max(0.5, pointcloud2_default_scan_duration_sec_ * 5.0));
      end_stamp = use_absolute_time ? max_point_time : header_stamp + max_point_time;
      if (end_stamp < header_stamp) {
        end_stamp = header_stamp;
      }
      scan_duration_sec = end_stamp - header_stamp;
    } else if (!warned_pointcloud2_timestamp_missing_) {
      warned_pointcloud2_timestamp_missing_ = true;
      RCLCPP_WARN(
        get_logger(),
        "PointCloud2 raw lidar has no usable '%s' timestamp field, fallback scan duration %.3f s",
        pointcloud2_timestamp_field_.c_str(), pointcloud2_default_scan_duration_sec_);
    }

    LidarRecord record;
    record.frame_id = msg->header.frame_id;
    record.stamp = header_stamp;
    record.end_stamp = end_stamp;
    record.scan_duration_sec = scan_duration_sec;
    record.period_sec = std::isfinite(last_lidar_stamp_) ? header_stamp - last_lidar_stamp_ :
      std::numeric_limits<double>::quiet_NaN();
    record.latest_imu_time = latest_imu_at_or_before(end_stamp);
    record.latest_received_imu_time = latest_imu_time_;
    record.lidar_imu_time_diff =
      std::isfinite(record.latest_imu_time) ? record.latest_imu_time - end_stamp :
      std::numeric_limits<double>::quiet_NaN();
    record.raw_points = pointcloud2_point_count(*msg);
    record.received_wall_time = std::chrono::steady_clock::now();

    record.imu_count_for_scan = count_imu_between(header_stamp, end_stamp);
    last_lidar_stamp_ = header_stamp;

    lidar_records_.push_back(record);
    prune_lidar_buffer(end_stamp);
  }

  void effective_cloud_callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    CloudPointCount count;
    count.stamp = stamp_to_sec(msg->header.stamp);
    count.points = static_cast<int>(msg->width * msg->height);
    effective_counts_.push_back(count);
    prune_effective_buffer(count.stamp);
  }

  void mapping_quality_callback(const std_msgs::msg::Float64MultiArray::SharedPtr msg)
  {
    if (msg->data.size() < 10) {
      if (!warned_mapping_quality_layout_) {
        warned_mapping_quality_layout_ = true;
        RCLCPP_WARN(
          get_logger(), "mapping quality array needs 10 fields, got %zu", msg->data.size());
      }
      return;
    }

    MappingQualityRecord quality;
    quality.stamp = msg->data[0];
    quality.residual_mean_m = msg->data[1];
    quality.residual_rms_m = msg->data[2];
    quality.residual_p95_m = msg->data[3];
    quality.residual_max_m = msg->data[4];
    quality.undistorted_points = static_cast<int>(msg->data[5]);
    quality.downsampled_points = static_cast<int>(msg->data[6]);
    quality.effective_points = static_cast<int>(msg->data[7]);
    quality.effective_ratio = msg->data[8];
    quality.map_points = static_cast<int>(msg->data[9]);
    mapping_quality_records_.push_back(quality);
    prune_mapping_quality_buffer(quality.stamp);
  }

  void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    if (lidar_records_.empty()) {
      return;
    }

    const double odom_stamp = stamp_to_sec(msg->header.stamp);
    auto lidar_it = nearest_lidar_record(odom_stamp);
    if (lidar_it == lidar_records_.end()) {
      return;
    }

    const double lidar_odom_diff = std::abs(lidar_it->end_stamp - odom_stamp);
    if (lidar_odom_diff > max_match_time_diff_sec_) {
      prune_lidar_buffer(odom_stamp - max_match_time_diff_sec_);
      return;
    }

    const MatchedPointCount effective = nearest_effective_points(odom_stamp);
    const MatchedMappingQuality quality = nearest_mapping_quality(odom_stamp);
    const auto wall_now = std::chrono::steady_clock::now();
    const double total_process_time_ms =
      std::chrono::duration<double, std::milli>(wall_now - lidar_it->received_wall_time).count();

    std::vector<std::string> warnings;
    if (!std::isfinite(lidar_it->latest_imu_time)) {
      warnings.emplace_back("NO_IMU");
    } else if (std::abs(lidar_it->lidar_imu_time_diff) > imu_diff_warn_sec_) {
      warnings.emplace_back("LIDAR_IMU_TIME_DIFF");
    }
    if (lidar_it->imu_count_for_scan < min_imu_count_for_scan_) {
      warnings.emplace_back("LOW_IMU_COUNT");
    }
    if (lidar_it->raw_points < min_raw_points_) {
      warnings.emplace_back("LOW_RAW_POINTS");
    }
    if (effective.points >= 0 && effective.points < min_effective_points_) {
      warnings.emplace_back("LOW_EFFECTIVE_POINTS");
    } else if (effective.points < 0) {
      warnings.emplace_back("NO_EFFECTIVE_CLOUD");
    }
    if (std::isfinite(effective.stamp_diff) && effective.stamp_diff > max_match_time_diff_sec_ * 0.5) {
      warnings.emplace_back("EFFECTIVE_CLOUD_STALE");
    }
    if (total_process_time_ms > process_time_warn_ms_) {
      warnings.emplace_back("PROCESS_TIME_HIGH");
    }
    if (lidar_odom_diff > max_match_time_diff_sec_ * 0.5) {
      warnings.emplace_back("ODOM_LIDAR_STALE");
    }
    if (!quality.matched) {
      warnings.emplace_back("NO_MAPPING_QUALITY");
    } else {
      if (quality.stamp_diff > max_match_time_diff_sec_ * 0.5) {
        warnings.emplace_back("MAPPING_QUALITY_STALE");
      }
      if (std::isfinite(quality.effective_ratio) && quality.effective_ratio < min_effective_ratio_) {
        warnings.emplace_back("LOW_EFFECTIVE_RATIO");
      }
      if (std::isfinite(quality.residual_mean_m) && quality.residual_mean_m > max_mean_residual_m_) {
        warnings.emplace_back("MATCH_RESIDUAL_MEAN_HIGH");
      }
      if (std::isfinite(quality.residual_p95_m) && quality.residual_p95_m > max_p95_residual_m_) {
        warnings.emplace_back("MATCH_RESIDUAL_P95_HIGH");
      }
    }

    const auto & p = msg->pose.pose.position;
    const Rpy rpy = rpy_from_odom(*msg);
    const OdomDeltaMetrics odom_delta = compute_odom_delta(odom_stamp, p.x, p.y, p.z, rpy);
    const auto & covariance = msg->pose.covariance;
    const double cov_x = covariance[0];
    const double cov_y = covariance[7];
    const double cov_z = covariance[14];
    const double cov_roll = covariance[21];
    const double cov_pitch = covariance[28];
    const double cov_yaw = covariance[35];
    const double position_sigma_max_m = std::sqrt(std::max(
      0.0, std::max({cov_x, cov_y, cov_z})));
    const double rotation_sigma_max_deg = rad_to_deg(std::sqrt(std::max(
      0.0, std::max({cov_roll, cov_pitch, cov_yaw}))));
    if (position_sigma_max_m > max_position_sigma_m_) {
      warnings.emplace_back("POSITION_SIGMA_HIGH");
    }
    if (rotation_sigma_max_deg > max_rotation_sigma_deg_) {
      warnings.emplace_back("ROTATION_SIGMA_HIGH");
    }
    if (std::isfinite(odom_delta.accel_mps2) && odom_delta.accel_mps2 > max_odom_accel_mps2_) {
      warnings.emplace_back("ODOM_ACCEL_JUMP");
    }
    if (std::isfinite(odom_delta.yaw_accel_degps2) &&
      odom_delta.yaw_accel_degps2 > max_yaw_accel_degps2_)
    {
      warnings.emplace_back("ODOM_YAW_ACCEL_JUMP");
    }
    log_stream_
      << lidar_it->frame_id << ','
      << lidar_it->stamp << ','
      << lidar_it->end_stamp << ','
      << lidar_it->scan_duration_sec << ','
      << lidar_it->period_sec << ','
      << lidar_it->latest_imu_time << ','
      << lidar_it->latest_received_imu_time << ','
      << lidar_it->lidar_imu_time_diff << ','
      << lidar_it->imu_count_for_scan << ','
      << lidar_it->raw_points << ','
      << effective.points << ','
      << effective.stamp << ','
      << effective.stamp_diff << ','
      << odom_stamp << ','
      << odom_stamp - lidar_it->end_stamp << ','
      << std::setprecision(3) << total_process_time_ms << std::setprecision(9) << ','
      << p.x << ','
      << p.y << ','
      << p.z << ','
      << rpy.roll << ','
      << rpy.pitch << ','
      << rpy.yaw << ','
      << join_warnings(warnings) << ','
      << lidar_it->lidar_imu_time_diff << ','
      << std::setprecision(3) << total_process_time_ms << std::setprecision(9) << ','
      << odom_delta.dt_sec << ','
      << odom_delta.delta_m << ','
      << odom_delta.delta_xy_m << ','
      << odom_delta.delta_z_m << ','
      << odom_delta.delta_roll_deg << ','
      << odom_delta.delta_pitch_deg << ','
      << odom_delta.delta_yaw_deg << ','
      << odom_delta.speed_mps << ','
      << odom_delta.yaw_rate_degps << ','
      << quality.stamp << ','
      << quality.stamp_diff << ','
      << quality.residual_mean_m << ','
      << quality.residual_rms_m << ','
      << quality.residual_p95_m << ','
      << quality.residual_max_m << ','
      << quality.undistorted_points << ','
      << quality.downsampled_points << ','
      << quality.effective_points << ','
      << quality.effective_ratio << ','
      << quality.map_points << ','
      << cov_x << ','
      << cov_y << ','
      << cov_z << ','
      << cov_roll << ','
      << cov_pitch << ','
      << cov_yaw << ','
      << position_sigma_max_m << ','
      << rotation_sigma_max_deg << ','
      << odom_delta.accel_mps2 << ','
      << odom_delta.yaw_accel_degps2 << '\n';
    log_stream_.flush();

    last_odom_pose_ = OdomPoseSample{
      odom_stamp, p.x, p.y, p.z, rpy.roll, rpy.pitch, rpy.yaw,
      odom_delta.speed_mps, odom_delta.yaw_rate_degps};
    has_last_odom_pose_ = true;
    lidar_records_.erase(lidar_records_.begin(), std::next(lidar_it));
  }

  OdomDeltaMetrics compute_odom_delta(
    const double stamp, const double x, const double y, const double z, const Rpy & rpy) const
  {
    OdomDeltaMetrics metrics;
    if (!has_last_odom_pose_ || !std::isfinite(last_odom_pose_.stamp)) {
      return metrics;
    }

    metrics.dt_sec = stamp - last_odom_pose_.stamp;
    if (metrics.dt_sec <= 0.0) {
      return metrics;
    }

    const double dx = x - last_odom_pose_.x;
    const double dy = y - last_odom_pose_.y;
    const double dz = z - last_odom_pose_.z;
    const double droll = normalize_angle_rad(rpy.roll - last_odom_pose_.roll);
    const double dpitch = normalize_angle_rad(rpy.pitch - last_odom_pose_.pitch);
    const double dyaw = normalize_angle_rad(rpy.yaw - last_odom_pose_.yaw);

    metrics.delta_m = std::sqrt(dx * dx + dy * dy + dz * dz);
    metrics.delta_xy_m = std::hypot(dx, dy);
    metrics.delta_z_m = dz;
    metrics.delta_roll_deg = rad_to_deg(droll);
    metrics.delta_pitch_deg = rad_to_deg(dpitch);
    metrics.delta_yaw_deg = rad_to_deg(dyaw);
    metrics.speed_mps = metrics.delta_m / metrics.dt_sec;
    metrics.yaw_rate_degps = std::abs(metrics.delta_yaw_deg) / metrics.dt_sec;
    if (std::isfinite(last_odom_pose_.speed_mps)) {
      metrics.accel_mps2 = std::abs(metrics.speed_mps - last_odom_pose_.speed_mps) / metrics.dt_sec;
    }
    if (std::isfinite(last_odom_pose_.yaw_rate_degps)) {
      metrics.yaw_accel_degps2 =
        std::abs(metrics.yaw_rate_degps - last_odom_pose_.yaw_rate_degps) / metrics.dt_sec;
    }
    return metrics;
  }

  int count_imu_between(const double start_time, const double end_time) const
  {
    return static_cast<int>(std::count_if(
      imu_times_.begin(), imu_times_.end(),
      [start_time, end_time](const double stamp) {
        return stamp > start_time && stamp <= end_time;
      }));
  }

  double latest_imu_at_or_before(const double stamp) const
  {
    const auto it = std::upper_bound(imu_times_.begin(), imu_times_.end(), stamp);
    if (it == imu_times_.begin()) {
      return std::numeric_limits<double>::quiet_NaN();
    }
    return *std::prev(it);
  }

  std::deque<LidarRecord>::iterator nearest_lidar_record(const double stamp)
  {
    return std::min_element(
      lidar_records_.begin(), lidar_records_.end(),
      [stamp](const LidarRecord & a, const LidarRecord & b) {
        // FAST-LIO 的 Odometry 使用 lidar_end_time，必须按帧结束时间配对。
        return std::abs(a.end_stamp - stamp) < std::abs(b.end_stamp - stamp);
      });
  }

  MatchedPointCount nearest_effective_points(const double stamp) const
  {
    MatchedPointCount match;
    if (effective_counts_.empty()) {
      return match;
    }
    const auto it = std::min_element(
      effective_counts_.begin(), effective_counts_.end(),
      [stamp](const CloudPointCount & a, const CloudPointCount & b) {
        return std::abs(a.stamp - stamp) < std::abs(b.stamp - stamp);
      });
    match.stamp = it->stamp;
    match.stamp_diff = std::abs(it->stamp - stamp);
    if (match.stamp_diff > max_match_time_diff_sec_) {
      return match;
    }
    match.points = it->points;
    return match;
  }

  MatchedMappingQuality nearest_mapping_quality(const double stamp) const
  {
    MatchedMappingQuality match;
    if (mapping_quality_records_.empty()) {
      return match;
    }
    const auto it = std::min_element(
      mapping_quality_records_.begin(), mapping_quality_records_.end(),
      [stamp](const MappingQualityRecord & a, const MappingQualityRecord & b) {
        return std::abs(a.stamp - stamp) < std::abs(b.stamp - stamp);
      });
    match.stamp_diff = std::abs(it->stamp - stamp);
    if (match.stamp_diff > max_match_time_diff_sec_) {
      return match;
    }
    static_cast<MappingQualityRecord &>(match) = *it;
    match.matched = true;
    return match;
  }

  void prune_imu_buffer(const double newest_stamp)
  {
    while (!imu_times_.empty() && imu_times_.front() < newest_stamp - buffer_keep_sec_) {
      imu_times_.pop_front();
    }
  }

  void prune_lidar_buffer(const double newest_stamp)
  {
    while (!lidar_records_.empty() && lidar_records_.front().end_stamp < newest_stamp - buffer_keep_sec_) {
      lidar_records_.pop_front();
    }
  }

  void prune_effective_buffer(const double newest_stamp)
  {
    while (!effective_counts_.empty() && effective_counts_.front().stamp < newest_stamp - buffer_keep_sec_) {
      effective_counts_.pop_front();
    }
  }

  void prune_mapping_quality_buffer(const double newest_stamp)
  {
    while (!mapping_quality_records_.empty() &&
      mapping_quality_records_.front().stamp < newest_stamp - buffer_keep_sec_)
    {
      mapping_quality_records_.pop_front();
    }
  }

  std::string raw_lidar_topic_;
  std::string raw_lidar_msg_type_param_;
  std::string pointcloud2_timestamp_field_;
  std::string pointcloud2_timestamp_mode_param_;
  std::string imu_topic_;
  std::string odom_topic_;
  std::string effective_cloud_topic_;
  std::string mapping_quality_topic_;
  std::string output_root_dir_;
  std::string session_name_;
  std::string output_dir_;
  std::string log_file_name_;
  std::string imu_timing_log_file_name_;
  double max_match_time_diff_sec_{0.5};
  double imu_diff_warn_sec_{0.05};
  double process_time_warn_ms_{200.0};
  int min_imu_count_for_scan_{1};
  int min_raw_points_{1000};
  int min_effective_points_{10};
  double min_effective_ratio_{0.01};
  double max_mean_residual_m_{0.15};
  double max_p95_residual_m_{0.30};
  double max_position_sigma_m_{0.50};
  double max_rotation_sigma_deg_{5.0};
  double max_odom_accel_mps2_{5.0};
  double max_yaw_accel_degps2_{300.0};
  double buffer_keep_sec_{15.0};
  double pointcloud2_default_scan_duration_sec_{0.1};
  bool imu_timing_log_enable_{false};
  bool imu_qos_reliable_{false};
  int imu_qos_depth_{20};
  double imu_timing_warn_wall_gap_ms_{50.0};
  double imu_timing_warn_stamp_gap_ms_{50.0};
  double imu_timing_burst_wall_interval_ms_{1.0};
  double imu_timing_burst_stamp_interval_ms_{2.0};

  std::filesystem::path session_dir_;
  std::filesystem::path log_dir_;
  std::filesystem::path log_path_;
  std::filesystem::path imu_timing_log_path_;
  std::ofstream log_stream_;
  std::ofstream imu_timing_log_stream_;

  double latest_imu_time_{std::numeric_limits<double>::quiet_NaN()};
  double last_lidar_stamp_{std::numeric_limits<double>::quiet_NaN()};
  double last_imu_timing_stamp_{std::numeric_limits<double>::quiet_NaN()};
  uint64_t imu_timing_row_{0};
  bool has_last_odom_pose_{false};
  bool has_last_imu_timing_{false};
  bool warned_pointcloud2_timestamp_missing_{false};
  bool warned_mapping_quality_layout_{false};
  RawLidarMsgType raw_lidar_msg_type_{RawLidarMsgType::LivoxCustom};
  PointCloud2TimestampMode pointcloud2_timestamp_mode_{PointCloud2TimestampMode::Auto};
  OdomPoseSample last_odom_pose_;
  std::chrono::steady_clock::time_point last_imu_timing_wall_time_;
  std::deque<double> imu_times_;
  std::deque<LidarRecord> lidar_records_;
  std::deque<CloudPointCount> effective_counts_;
  std::deque<MappingQualityRecord> mapping_quality_records_;

  rclcpp::Subscription<livox_ros_driver2::msg::CustomMsg>::SharedPtr raw_lidar_livox_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr raw_lidar_pc2_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr effective_cloud_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr mapping_quality_sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<FastlioRuntimeLoggerNode>());
  rclcpp::shutdown();
  return 0;
}
