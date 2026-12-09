#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/io/pcd_io.h>
#include <pcl_conversions/pcl_conversions.h>

#include <Eigen/Geometry>

#include <fastlio_loop_backend/msg/keyframe.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <ctime>
#include <deque>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <memory>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>

namespace
{
using Point = pcl::PointXYZINormal;
using Cloud = pcl::PointCloud<Point>;

double stamp_to_sec(const builtin_interfaces::msg::Time & stamp)
{
  return static_cast<double>(stamp.sec) + static_cast<double>(stamp.nanosec) * 1e-9;
}

Eigen::Vector3d position_from_odom(const nav_msgs::msg::Odometry & odom)
{
  const auto & p = odom.pose.pose.position;
  return Eigen::Vector3d{p.x, p.y, p.z};
}

Eigen::Quaterniond orientation_from_odom(const nav_msgs::msg::Odometry & odom)
{
  const auto & q = odom.pose.pose.orientation;
  Eigen::Quaterniond quat{q.w, q.x, q.y, q.z};
  if (quat.norm() < std::numeric_limits<double>::epsilon()) {
    return Eigen::Quaterniond::Identity();
  }
  quat.normalize();
  return quat;
}

double rotation_delta_deg(const Eigen::Quaterniond & a, const Eigen::Quaterniond & b)
{
  Eigen::Quaterniond delta = a.inverse() * b;
  delta.normalize();
  const double sin_half = delta.vec().norm();
  const double cos_half = std::abs(delta.w());
  return 2.0 * std::atan2(sin_half, cos_half) * 180.0 / M_PI;
}

std::string make_keyframe_name(const std::size_t index)
{
  std::ostringstream out;
  out << std::setw(6) << std::setfill('0') << index << ".pcd";
  return out.str();
}

std::size_t count_existing_pose_lines(const std::filesystem::path & poses_path)
{
  std::ifstream in(poses_path);
  std::size_t count = 0;
  std::string line;
  while (std::getline(in, line)) {
    if (!line.empty() && line.front() != '#') {
      ++count;
    }
  }
  return count;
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

class KeyframeSaverNode final : public rclcpp::Node
{
public:
  KeyframeSaverNode()
  : Node("keyframe_saver_node")
  {
    cloud_topic_ = declare_parameter<std::string>("cloud_topic", "/cloud_registered_body");
    odom_topic_ = declare_parameter<std::string>("odom_topic", "/Odometry");
    keyframe_topic_ = declare_parameter<std::string>("keyframe_topic", "/fastlio_loop/keyframe");
    output_root_dir_ =
      declare_parameter<std::string>("output_root_dir", "mapping_sessions");
    session_name_ = declare_parameter<std::string>("session_name", "");
    output_dir_ = declare_parameter<std::string>("output_dir", "");
    translation_threshold_m_ = declare_parameter<double>("translation_threshold_m", 0.35);
    rotation_threshold_deg_ = declare_parameter<double>("rotation_threshold_deg", 12.0);
    time_threshold_sec_ = declare_parameter<double>("time_threshold_sec", 0.5);
    // 定时兜底也要真动过才存：原地静止时 position 不变，若只看时间就会每秒落一个
    // 完全重复的关键帧（实测导航时静止约 1.3MB/s 写盘、5 分钟 323MB / 248 帧），
    // 既浪费磁盘，也让位姿图/scan-context 里塞满同一位姿的重复节点。
    min_motion_for_time_keyframe_m_ =
      declare_parameter<double>("min_motion_for_time_keyframe_m", 0.05);
    min_rotation_for_time_keyframe_deg_ =
      declare_parameter<double>("min_rotation_for_time_keyframe_deg", 1.0);
    max_pair_time_diff_sec_ = declare_parameter<double>("max_pair_time_diff_sec", 0.03);
    sync_buffer_size_ = declare_parameter<int>("sync_buffer_size", 300);
    min_points_ = static_cast<std::size_t>(declare_parameter<int>("min_points", 30));
    save_first_keyframe_ = declare_parameter<bool>("save_first_keyframe", true);
    reset_session_ = declare_parameter<bool>("reset_session", false);
    use_sensor_origin_in_pcd_ = declare_parameter<bool>("use_sensor_origin_in_pcd", false);

    validate_parameters();
    prepare_session();

    rclcpp::SensorDataQoS sensor_qos;
    cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      cloud_topic_, sensor_qos,
      std::bind(&KeyframeSaverNode::cloud_callback, this, std::placeholders::_1));

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic_, rclcpp::QoS(100),
      std::bind(&KeyframeSaverNode::odom_callback, this, std::placeholders::_1));

    keyframe_pub_ = create_publisher<fastlio_loop_backend::msg::Keyframe>(keyframe_topic_, rclcpp::QoS(20));

    RCLCPP_INFO(
      get_logger(),
      "Saving FAST-LIO2 keyframes: cloud=%s odom=%s pub=%s output=%s thresholds=(%.2f m, %.1f deg, %.2f s) sync<=%.3f s",
      cloud_topic_.c_str(), odom_topic_.c_str(), keyframe_topic_.c_str(), session_dir_.string().c_str(),
      translation_threshold_m_, rotation_threshold_deg_, time_threshold_sec_, max_pair_time_diff_sec_);
  }

private:
  struct SyncedPair
  {
    sensor_msgs::msg::PointCloud2::SharedPtr cloud;
    nav_msgs::msg::Odometry::SharedPtr odom;
    double cloud_stamp{0.0};
    double odom_stamp{0.0};
    double stamp_diff{0.0};
  };

  void validate_parameters()
  {
    if (translation_threshold_m_ <= 0.0) {
      throw std::runtime_error("translation_threshold_m must be positive");
    }
    if (rotation_threshold_deg_ <= 0.0) {
      throw std::runtime_error("rotation_threshold_deg must be positive");
    }
    if (time_threshold_sec_ <= 0.0) {
      throw std::runtime_error("time_threshold_sec must be positive");
    }
    if (min_motion_for_time_keyframe_m_ < 0.0) {
      throw std::runtime_error("min_motion_for_time_keyframe_m must be non-negative");
    }
    if (min_rotation_for_time_keyframe_deg_ < 0.0) {
      throw std::runtime_error("min_rotation_for_time_keyframe_deg must be non-negative");
    }
    if (max_pair_time_diff_sec_ < 0.0) {
      throw std::runtime_error("max_pair_time_diff_sec must be non-negative");
    }
    if (sync_buffer_size_ <= 0) {
      throw std::runtime_error("sync_buffer_size must be positive");
    }
  }

  void prepare_session()
  {
    if (!output_dir_.empty()) {
      session_dir_ = std::filesystem::path(output_dir_);
    } else {
      const auto resolved_session_name = session_name_.empty() ? make_timestamp_session_name() : session_name_;
      session_dir_ = std::filesystem::path(output_root_dir_) / resolved_session_name;
    }
    keyframes_dir_ = session_dir_ / "keyframes";
    descriptors_dir_ = session_dir_ / "sc_descriptors";
    poses_path_ = session_dir_ / "poses_raw.txt";

    std::filesystem::create_directories(keyframes_dir_);
    std::filesystem::create_directories(descriptors_dir_);

    next_index_ = 0;
    const bool poses_exist = std::filesystem::exists(poses_path_);
    if (poses_exist && !reset_session_) {
      next_index_ = count_existing_pose_lines(poses_path_);
      poses_stream_.open(poses_path_, std::ios::app);
    } else {
      poses_stream_.open(poses_path_, std::ios::trunc);
      poses_stream_ << "# index stamp_sec pcd_file x y z qx qy qz qw cloud_stamp odom_stamp stamp_diff_sec\n";
    }

    if (!poses_stream_) {
      throw std::runtime_error("failed to open " + poses_path_.string());
    }
  }

  void cloud_callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      cloud_buffer_.push_back(msg);
      prune_buffers_locked();
    }
    try_save_keyframe();
  }

  void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      odom_buffer_.push_back(msg);
      prune_buffers_locked();
    }
    try_save_keyframe();
  }

  void prune_buffers_locked()
  {
    while (cloud_buffer_.size() > static_cast<std::size_t>(sync_buffer_size_)) {
      cloud_buffer_.pop_front();
    }
    while (odom_buffer_.size() > static_cast<std::size_t>(sync_buffer_size_)) {
      odom_buffer_.pop_front();
    }
    while (!cloud_buffer_.empty() &&
      stamp_to_sec(cloud_buffer_.front()->header.stamp) <= last_processed_cloud_stamp_)
    {
      cloud_buffer_.pop_front();
    }
    while (!odom_buffer_.empty() && last_processed_cloud_stamp_ >= 0.0 &&
      stamp_to_sec(odom_buffer_.front()->header.stamp) < last_processed_cloud_stamp_ - max_pair_time_diff_sec_)
    {
      odom_buffer_.pop_front();
    }
  }

  bool take_next_synced_pair_locked(SyncedPair & pair)
  {
    prune_buffers_locked();
    while (!cloud_buffer_.empty()) {
      auto cloud = cloud_buffer_.front();
      const double cloud_stamp = stamp_to_sec(cloud->header.stamp);
      if (cloud_stamp <= last_processed_cloud_stamp_) {
        cloud_buffer_.pop_front();
        continue;
      }
      if (cloud->width * cloud->height < min_points_) {
        last_processed_cloud_stamp_ = cloud_stamp;
        cloud_buffer_.pop_front();
        continue;
      }

      if (odom_buffer_.empty()) {
        return false;
      }

      auto best_it = odom_buffer_.end();
      double best_diff = std::numeric_limits<double>::infinity();
      for (auto it = odom_buffer_.begin(); it != odom_buffer_.end(); ++it) {
        const double diff = std::abs(stamp_to_sec((*it)->header.stamp) - cloud_stamp);
        if (diff < best_diff) {
          best_diff = diff;
          best_it = it;
        }
      }

      const double newest_odom_stamp = stamp_to_sec(odom_buffer_.back()->header.stamp);
      if (best_it == odom_buffer_.end() || best_diff > max_pair_time_diff_sec_) {
        if (newest_odom_stamp > cloud_stamp + max_pair_time_diff_sec_) {
          last_processed_cloud_stamp_ = cloud_stamp;
          cloud_buffer_.pop_front();
          continue;
        }
        return false;
      }

      pair.cloud = cloud;
      pair.odom = *best_it;
      pair.cloud_stamp = cloud_stamp;
      pair.odom_stamp = stamp_to_sec(pair.odom->header.stamp);
      pair.stamp_diff = pair.cloud_stamp - pair.odom_stamp;
      last_processed_cloud_stamp_ = cloud_stamp;
      cloud_buffer_.pop_front();
      while (!odom_buffer_.empty() &&
        stamp_to_sec(odom_buffer_.front()->header.stamp) < cloud_stamp - max_pair_time_diff_sec_)
      {
        odom_buffer_.pop_front();
      }
      return true;
    }
    return false;
  }

  void try_save_keyframe()
  {
    if (save_disabled_) return;
    while (true) {
      SyncedPair pair;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!take_next_synced_pair_locked(pair)) {
          return;
        }
      }

      const auto position = position_from_odom(*pair.odom);
      const auto orientation = orientation_from_odom(*pair.odom);
      const double stamp = pair.odom_stamp > 0.0 ? pair.odom_stamp : pair.cloud_stamp;

      double distance = 0.0;
      double rotation = 0.0;
      double elapsed = 0.0;
      bool should_save = false;
      std::string reason;

      if (!has_last_keyframe_) {
        should_save = save_first_keyframe_;
        reason = "first";
      } else {
        distance = (position - last_position_).norm();
        rotation = rotation_delta_deg(last_orientation_, orientation);
        elapsed = stamp - last_stamp_;

        if (distance >= translation_threshold_m_) {
          should_save = true;
          reason = "distance";
        } else if (rotation >= rotation_threshold_deg_) {
          should_save = true;
          reason = "rotation";
        } else if (
          elapsed >= time_threshold_sec_ &&
          (distance >= min_motion_for_time_keyframe_m_ ||
          rotation >= min_rotation_for_time_keyframe_deg_))
        {
          should_save = true;
          reason = "time";
        }
      }

      if (!should_save) {
        continue;
      }

      save_keyframe(
        *pair.cloud, *pair.odom, position, orientation, stamp, distance, rotation, elapsed, reason,
        pair.cloud_stamp, pair.odom_stamp, pair.stamp_diff);
    }
  }

  void save_keyframe(
    const sensor_msgs::msg::PointCloud2 & cloud,
    const nav_msgs::msg::Odometry & odom,
    const Eigen::Vector3d & position,
    const Eigen::Quaterniond & orientation,
    const double stamp,
    const double distance,
    const double rotation,
    const double elapsed,
    const std::string & reason,
    const double cloud_stamp,
    const double odom_stamp,
    const double stamp_diff)
  {
    if (save_disabled_) return;
    const auto pcd_name = make_keyframe_name(next_index_);
    const auto pcd_path = keyframes_dir_ / pcd_name;

    Cloud pcl_cloud;
    pcl::fromROSMsg(cloud, pcl_cloud);

    Eigen::Vector4f origin = Eigen::Vector4f::Zero();
    Eigen::Quaternionf sensor_orientation = Eigen::Quaternionf::Identity();
    if (use_sensor_origin_in_pcd_) {
      origin = Eigen::Vector4f{
        static_cast<float>(position.x()),
        static_cast<float>(position.y()),
        static_cast<float>(position.z()),
        0.0f};
      sensor_orientation = orientation.cast<float>();
    }

    pcl::PCDWriter writer;
    int result = -1;
    try {
      result = writer.writeBinary<Point>(pcd_path.string(), pcl_cloud);
    } catch (const std::exception & exc) {
      RCLCPP_ERROR(get_logger(), "写关键帧 PCD 异常，停止保存: %s (%s)",
                   pcd_path.string().c_str(), exc.what());
      save_disabled_ = true;
      return;
    } catch (...) {
      RCLCPP_ERROR(get_logger(), "写关键帧 PCD 未知异常，停止保存: %s",
                   pcd_path.string().c_str());
      save_disabled_ = true;
      return;
    }
    if (result != 0) {
      RCLCPP_ERROR(get_logger(), "Failed to write keyframe PCD: %s (result=%d)",
                   pcd_path.string().c_str(), result);
      save_disabled_ = true;
      return;
    }

    poses_stream_ << next_index_ << ' ' << std::fixed << std::setprecision(9) << stamp << ' '
                  << "keyframes/" << pcd_name << ' '
                  << std::setprecision(12)
                  << position.x() << ' ' << position.y() << ' ' << position.z() << ' '
                  << orientation.x() << ' ' << orientation.y() << ' ' << orientation.z() << ' '
                  << orientation.w() << ' '
                  << std::setprecision(9) << cloud_stamp << ' ' << odom_stamp << ' ' << stamp_diff << '\n';
    poses_stream_.flush();
    if (!poses_stream_) {
      RCLCPP_ERROR(get_logger(), "关键帧 poses 写入失败（可能磁盘满），停止保存: %s",
                   poses_path_.string().c_str());
      save_disabled_ = true;
      return;
    }

    fastlio_loop_backend::msg::Keyframe keyframe_msg;
    keyframe_msg.header = odom.header;
    keyframe_msg.id = static_cast<std::uint32_t>(next_index_);
    keyframe_msg.cloud = cloud;
    keyframe_msg.pose = odom.pose.pose;
    keyframe_msg.session_dir = session_dir_.string();
    keyframe_msg.pcd_path = (std::filesystem::path("keyframes") / pcd_name).string();
    keyframe_pub_->publish(keyframe_msg);

    last_position_ = position;
    last_orientation_ = orientation;
    last_stamp_ = stamp;
    last_saved_cloud_stamp_ = stamp_to_sec(cloud.header.stamp);
    has_last_keyframe_ = true;

    RCLCPP_INFO(
      get_logger(),
      "Saved keyframe %06zu (%s): points=%u dt=%.2f s dist=%.2f m rot=%.1f deg sync=%.4f s pose_frame=%s cloud_frame=%s",
      next_index_, reason.c_str(), cloud.width * cloud.height, elapsed, distance, rotation, stamp_diff,
      odom.header.frame_id.c_str(), cloud.header.frame_id.c_str());

    ++next_index_;
  }

  std::string cloud_topic_;
  std::string odom_topic_;
  std::string keyframe_topic_;
  std::string output_root_dir_;
  std::string session_name_;
  std::string output_dir_;
  double translation_threshold_m_{0.35};
  double rotation_threshold_deg_{12.0};
  double time_threshold_sec_{0.5};
  double min_motion_for_time_keyframe_m_{0.05};
  double min_rotation_for_time_keyframe_deg_{1.0};
  double max_pair_time_diff_sec_{0.03};
  int sync_buffer_size_{300};
  std::size_t min_points_{30};
  bool save_first_keyframe_{true};
  bool reset_session_{false};
  bool use_sensor_origin_in_pcd_{false};

  std::filesystem::path session_dir_;
  std::filesystem::path keyframes_dir_;
  std::filesystem::path descriptors_dir_;
  std::filesystem::path poses_path_;
  std::ofstream poses_stream_;
  std::size_t next_index_{0};
  bool save_disabled_{false};   // 磁盘满/写失败后停止保存，避免 PCL 写异常 abort 整个节点

  std::mutex mutex_;
  std::deque<sensor_msgs::msg::PointCloud2::SharedPtr> cloud_buffer_;
  std::deque<nav_msgs::msg::Odometry::SharedPtr> odom_buffer_;

  bool has_last_keyframe_{false};
  Eigen::Vector3d last_position_{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond last_orientation_{Eigen::Quaterniond::Identity()};
  double last_stamp_{0.0};
  double last_saved_cloud_stamp_{-1.0};
  double last_processed_cloud_stamp_{-1.0};

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Publisher<fastlio_loop_backend::msg::Keyframe>::SharedPtr keyframe_pub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<KeyframeSaverNode>());
  rclcpp::shutdown();
  return 0;
}
