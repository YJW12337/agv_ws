/*********************************************************************************************************************
Copyright (c) 2020 RoboSense
All rights reserved

By downloading, copying, installing or using the software you agree to this license. If you do not agree to this
license, do not download, install, copy or use the software.

License Agreement
For RoboSense LiDAR SDK Library
(3-clause BSD License)

Redistribution and use in source and binary forms, with or without modification, are permitted provided that the
following conditions are met:

1. Redistributions of source code must retain the above copyright notice, this list of conditions and the following
disclaimer.

2. Redistributions in binary form must reproduce the above copyright notice, this list of conditions and the following
disclaimer in the documentation and/or other materials provided with the distribution.

3. Neither the names of the RoboSense, nor Suteng Innovation Technology, nor the names of other contributors may be used
to endorse or promote products derived from this software without specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES,
INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF
THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
*********************************************************************************************************************/

#pragma once

#include "source/source.hpp"

#ifdef ENABLE_IMU_DATA_PARSE
#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <limits>
#include <vector>
#endif

#ifdef ROS_FOUND
#include <ros/ros.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#ifdef ENABLE_IMU_DATA_PARSE
  #include "sensor_msgs/Imu.h"
#endif
namespace robosense
{
namespace lidar
{

inline sensor_msgs::PointCloud2 toRosMsg(const LidarPointCloudMsg& rs_msg, const std::string& frame_id, bool send_by_rows)
{
  sensor_msgs::PointCloud2 ros_msg;

  int fields = 4;
#ifdef POINT_TYPE_XYZIF
  fields = 5;
#elif defined(POINT_TYPE_XYZIRT)
  fields = 6;
#elif defined(POINT_TYPE_XYZIRTF)
  fields = 7;
#endif
  ros_msg.fields.clear();
  ros_msg.fields.reserve(fields);

  if (send_by_rows)
  {
    ros_msg.width = rs_msg.width; 
    ros_msg.height = rs_msg.height; 
  }
  else
  {
    ros_msg.width = rs_msg.height; // exchange width and height to be compatible with pcl::PointCloud<>
    ros_msg.height = rs_msg.width; 
  }

  int offset = 0;
  offset = addPointField(ros_msg, "x", 1, sensor_msgs::PointField::FLOAT32, offset);
  offset = addPointField(ros_msg, "y", 1, sensor_msgs::PointField::FLOAT32, offset);
  offset = addPointField(ros_msg, "z", 1, sensor_msgs::PointField::FLOAT32, offset);
  offset = addPointField(ros_msg, "intensity", 1, sensor_msgs::PointField::FLOAT32, offset);
#if defined(POINT_TYPE_XYZIRT) || defined(POINT_TYPE_XYZIRTF)
  offset = addPointField(ros_msg, "ring", 1, sensor_msgs::PointField::UINT16, offset);
  offset = addPointField(ros_msg, "timestamp", 1, sensor_msgs::PointField::FLOAT64, offset);
#endif

#if defined(POINT_TYPE_XYZIF) || defined(POINT_TYPE_XYZIRTF) 
  offset = addPointField(ros_msg, "feature", 1, sensor_msgs::PointField::UINT8, offset);
#endif

#if 0
  std::cout << "off:" << offset << std::endl;
#endif

  ros_msg.point_step = offset;
  ros_msg.row_step = ros_msg.width * ros_msg.point_step;
  ros_msg.is_dense = rs_msg.is_dense;
  ros_msg.data.resize(ros_msg.point_step * ros_msg.width * ros_msg.height);

  sensor_msgs::PointCloud2Iterator<float> iter_x_(ros_msg, "x");
  sensor_msgs::PointCloud2Iterator<float> iter_y_(ros_msg, "y");
  sensor_msgs::PointCloud2Iterator<float> iter_z_(ros_msg, "z");
  sensor_msgs::PointCloud2Iterator<float> iter_intensity_(ros_msg, "intensity");

#if defined(POINT_TYPE_XYZIRT) || defined(POINT_TYPE_XYZIRTF)
  sensor_msgs::PointCloud2Iterator<uint16_t> iter_ring_(ros_msg, "ring");
  sensor_msgs::PointCloud2Iterator<double> iter_timestamp_(ros_msg, "timestamp");
#endif

#if defined(POINT_TYPE_XYZIF) || defined(POINT_TYPE_XYZIRTF) 
  sensor_msgs::PointCloud2Iterator<uint8_t> iter_feature_(ros_msg, "feature");
#endif

  if (send_by_rows)
  {
    for (size_t i = 0; i < rs_msg.height; i++)
    {
      for (size_t j = 0; j < rs_msg.width; j++)
      {
        const LidarPointCloudMsg::PointT& point = rs_msg.points[i + j * rs_msg.height];

        *iter_x_ = point.x;
        *iter_y_ = point.y;
        *iter_z_ = point.z;
        *iter_intensity_ = point.intensity;

        ++iter_x_;
        ++iter_y_;
        ++iter_z_;
        ++iter_intensity_;

#if defined(POINT_TYPE_XYZIRT) || defined(POINT_TYPE_XYZIRTF)
        *iter_ring_ = point.ring;
        *iter_timestamp_ = point.timestamp;

        ++iter_ring_;
        ++iter_timestamp_;
#endif

#if defined(POINT_TYPE_XYZIF) || defined(POINT_TYPE_XYZIRTF) 
        *iter_feature_ = point.feature;
        ++iter_feature_;
#endif
        
      }
    }
  }
  else
  {
    for (size_t i = 0; i < rs_msg.points.size(); i++)
    {
      const LidarPointCloudMsg::PointT& point = rs_msg.points[i];

      *iter_x_ = point.x;
      *iter_y_ = point.y;
      *iter_z_ = point.z;
      *iter_intensity_ = point.intensity;

      ++iter_x_;
      ++iter_y_;
      ++iter_z_;
      ++iter_intensity_;

#if defined(POINT_TYPE_XYZIRT) || defined(POINT_TYPE_XYZIRTF)
      *iter_ring_ = point.ring;
      *iter_timestamp_ = point.timestamp;

      ++iter_ring_;
      ++iter_timestamp_;
#endif

#if defined(POINT_TYPE_XYZIF) || defined(POINT_TYPE_XYZIRTF) 
        *iter_feature_ = point.feature;
        ++iter_feature_;
#endif
    }
  }

  ros_msg.header.seq = rs_msg.seq;
  ros_msg.header.stamp = ros_msg.header.stamp.fromSec(rs_msg.timestamp);
  ros_msg.header.frame_id = frame_id;

  return ros_msg;
}
#ifdef ENABLE_IMU_DATA_PARSE
sensor_msgs::Imu toRosMsg(const std::shared_ptr<ImuData>& data, const std::string& frame_id)
{
  sensor_msgs::Imu imu_msg;

  imu_msg.header.stamp = imu_msg.header.stamp.fromSec(data->timestamp);
  imu_msg.header.frame_id = frame_id;
  // Set IMU data
  imu_msg.angular_velocity.x = data->angular_velocity_x;
  imu_msg.angular_velocity.y = data->angular_velocity_y;
  imu_msg.angular_velocity.z = data->angular_velocity_z;

  imu_msg.linear_acceleration.x = data->linear_acceleration_x;
  imu_msg.linear_acceleration.y = data->linear_acceleration_y;
  imu_msg.linear_acceleration.z = data->linear_acceleration_z;
  return imu_msg;
}
#endif
class DestinationPointCloudRos : public DestinationPointCloud
{
public:

  virtual void init(const YAML::Node& config);
  virtual void sendPointCloud(const LidarPointCloudMsg& msg);
  virtual ~DestinationPointCloudRos() = default;
#ifdef ENABLE_IMU_DATA_PARSE
  virtual void sendImuData(const std::shared_ptr<ImuData> & data);
#endif
private:
  std::shared_ptr<ros::NodeHandle> nh_;
  ros::Publisher pub_; 
#ifdef ENABLE_IMU_DATA_PARSE
  ros::Publisher imu_pub_; 
#endif
  std::string frame_id_;
  bool send_by_rows_;
};

inline void DestinationPointCloudRos::init(const YAML::Node& config)
{
  yamlRead<bool>(config["ros"], 
      "ros_send_by_rows", send_by_rows_, false);

  bool dense_points;
  yamlRead<bool>(config["driver"], "dense_points", dense_points, false);
  if (dense_points)
    send_by_rows_ = false;

  yamlRead<std::string>(config["ros"], 
      "ros_frame_id", frame_id_, "rslidar");

  std::string ros_send_topic;
  yamlRead<std::string>(config["ros"], 
      "ros_send_point_cloud_topic", ros_send_topic, "rslidar_points");



  nh_ = std::unique_ptr<ros::NodeHandle>(new ros::NodeHandle());
  pub_ = nh_->advertise<sensor_msgs::PointCloud2>(ros_send_topic, 10);
#ifdef ENABLE_IMU_DATA_PARSE
  std::string ros_send_imu_data_topic;
  yamlRead<std::string>(config["ros"], 
      "ros_send_imu_data_topic", ros_send_imu_data_topic, "rslidar_imu_data");
  imu_pub_ = nh_->advertise<sensor_msgs::Imu>(ros_send_imu_data_topic, 1000);
#endif
}

inline void DestinationPointCloudRos::sendPointCloud(const LidarPointCloudMsg& msg)
{
  pub_.publish(toRosMsg(msg, frame_id_, send_by_rows_));
}
#ifdef ENABLE_IMU_DATA_PARSE
inline void DestinationPointCloudRos::sendImuData(const std::shared_ptr<ImuData> & data)
{
  imu_pub_.publish(toRosMsg(data, frame_id_));
}
#endif
}  // namespace lidar
}  // namespace robosense

#endif  // ROS_FOUND

#ifdef ROS2_FOUND
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#ifdef ENABLE_IMU_DATA_PARSE
  #include <sensor_msgs/msg/imu.hpp>
#endif
#include <cstdlib>
#include <sstream>

namespace robosense
{
namespace lidar
{

inline sensor_msgs::msg::PointCloud2 toRosMsg(const LidarPointCloudMsg& rs_msg, const std::string& frame_id, bool send_by_rows)
{
  sensor_msgs::msg::PointCloud2 ros_msg;

  int fields = 4;
#ifdef POINT_TYPE_XYZIF
  fields = 5;
#elif defined(POINT_TYPE_XYZIRT)
  fields = 6;
#elif defined(POINT_TYPE_XYZIRTF)
  fields = 7;
#endif
  ros_msg.fields.clear();
  ros_msg.fields.reserve(fields);

  if (send_by_rows)
  {
    ros_msg.width = rs_msg.width; 
    ros_msg.height = rs_msg.height; 
  }
  else
  {
    ros_msg.width = rs_msg.height; // exchange width and height to be compatible with pcl::PointCloud<>
    ros_msg.height = rs_msg.width; 
  }

  int offset = 0;
  offset = addPointField(ros_msg, "x", 1, sensor_msgs::msg::PointField::FLOAT32, offset);
  offset = addPointField(ros_msg, "y", 1, sensor_msgs::msg::PointField::FLOAT32, offset);
  offset = addPointField(ros_msg, "z", 1, sensor_msgs::msg::PointField::FLOAT32, offset);
  offset = addPointField(ros_msg, "intensity", 1, sensor_msgs::msg::PointField::FLOAT32, offset);

#if defined(POINT_TYPE_XYZIRT) || defined(POINT_TYPE_XYZIRTF)
  offset = addPointField(ros_msg, "ring", 1, sensor_msgs::msg::PointField::UINT16, offset);
  offset = addPointField(ros_msg, "timestamp", 1, sensor_msgs::msg::PointField::FLOAT64, offset);
#endif

#if defined(POINT_TYPE_XYZIF) || defined(POINT_TYPE_XYZIRTF) 
  offset = addPointField(ros_msg, "feature", 1, sensor_msgs::msg::PointField::UINT8, offset);
#endif

#if 0
  std::cout << "off:" << offset << std::endl;
#endif

  ros_msg.point_step = offset;
  ros_msg.row_step = ros_msg.width * ros_msg.point_step;
  ros_msg.is_dense = rs_msg.is_dense;
  ros_msg.data.resize(ros_msg.point_step * ros_msg.width * ros_msg.height);

  sensor_msgs::PointCloud2Iterator<float> iter_x_(ros_msg, "x");
  sensor_msgs::PointCloud2Iterator<float> iter_y_(ros_msg, "y");
  sensor_msgs::PointCloud2Iterator<float> iter_z_(ros_msg, "z");
  sensor_msgs::PointCloud2Iterator<float> iter_intensity_(ros_msg, "intensity");
#if defined(POINT_TYPE_XYZIRT) || defined(POINT_TYPE_XYZIRTF)
  sensor_msgs::PointCloud2Iterator<uint16_t> iter_ring_(ros_msg, "ring");
  sensor_msgs::PointCloud2Iterator<double> iter_timestamp_(ros_msg, "timestamp");
#endif

#if defined(POINT_TYPE_XYZIF) || defined(POINT_TYPE_XYZIRTF) 
  sensor_msgs::PointCloud2Iterator<uint8_t> iter_feature_(ros_msg, "feature");
#endif

  if (send_by_rows)
  {
    for (size_t i = 0; i < rs_msg.height; i++)
    {
      for (size_t j = 0; j < rs_msg.width; j++)
      {
        const LidarPointCloudMsg::PointT& point = rs_msg.points[i + j * rs_msg.height];

        *iter_x_ = point.x;
        *iter_y_ = point.y;
        *iter_z_ = point.z;
        *iter_intensity_ = point.intensity;

        ++iter_x_;
        ++iter_y_;
        ++iter_z_;
        ++iter_intensity_;

#if defined(POINT_TYPE_XYZIRT) || defined(POINT_TYPE_XYZIRTF)
      *iter_ring_ = point.ring;
      *iter_timestamp_ = point.timestamp;

      ++iter_ring_;
      ++iter_timestamp_;
#endif

#if defined(POINT_TYPE_XYZIF) || defined(POINT_TYPE_XYZIRTF) 
        *iter_feature_ = point.feature;
        ++iter_feature_;
#endif

      }
    }
  }
  else
  {
    for (size_t i = 0; i < rs_msg.points.size(); i++)
    {
      const LidarPointCloudMsg::PointT& point = rs_msg.points[i];

      *iter_x_ = point.x;
      *iter_y_ = point.y;
      *iter_z_ = point.z;
      *iter_intensity_ = point.intensity;

      ++iter_x_;
      ++iter_y_;
      ++iter_z_;
      ++iter_intensity_;

#if defined(POINT_TYPE_XYZIRT) || defined(POINT_TYPE_XYZIRTF)
      *iter_ring_ = point.ring;
      *iter_timestamp_ = point.timestamp;

      ++iter_ring_;
      ++iter_timestamp_;
#endif

#if defined(POINT_TYPE_XYZIF) || defined(POINT_TYPE_XYZIRTF) 
      *iter_feature_ = point.feature;
      ++iter_feature_;
#endif
    }
  }

  ros_msg.header.stamp.sec = (uint32_t)floor(rs_msg.timestamp);
  ros_msg.header.stamp.nanosec = (uint32_t)round((rs_msg.timestamp - ros_msg.header.stamp.sec) * 1e9);
  ros_msg.header.frame_id = frame_id;

  return ros_msg;
}
#ifdef ENABLE_IMU_DATA_PARSE
sensor_msgs::msg::Imu toRosMsg(const std::shared_ptr<ImuData>& data, const std::string& frame_id)
{
  sensor_msgs::msg::Imu imu_msg;

  imu_msg.header.stamp = rclcpp::Time(static_cast<uint64_t>(data->timestamp * 1e9));
  imu_msg.header.frame_id = frame_id;
  // Set IMU data
  imu_msg.angular_velocity.x = data->angular_velocity_x;
  imu_msg.angular_velocity.y = data->angular_velocity_y;
  imu_msg.angular_velocity.z = data->angular_velocity_z;

  imu_msg.linear_acceleration.x = data->linear_acceleration_x;
  imu_msg.linear_acceleration.y = data->linear_acceleration_y;
  imu_msg.linear_acceleration.z = data->linear_acceleration_z;
  return imu_msg;
}
#endif
class DestinationPointCloudRos : virtual public DestinationPointCloud
{
public:

  virtual void init(const YAML::Node& config);
  virtual void sendPointCloud(const LidarPointCloudMsg& msg);
#ifdef ENABLE_IMU_DATA_PARSE
  virtual void sendImuData(const std::shared_ptr<ImuData> & data);
#endif
  virtual ~DestinationPointCloudRos() = default;

private:
#ifdef ENABLE_IMU_DATA_PARSE
  void writeImuPublishTiming(
      double header_stamp,
      std::chrono::steady_clock::time_point publish_wall_time,
      double publish_duration_ms);
#endif
  std::shared_ptr<rclcpp::Node> node_ptr_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_;
#ifdef ENABLE_IMU_DATA_PARSE
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  bool imu_timing_log_enable_ = false;
  std::string imu_timing_log_path_ = "mapping_sessions/rslidar_sdk_imu_publish_timing.csv";
  double imu_timing_warn_wall_gap_ms_ = 50.0;
  double imu_timing_warn_stamp_gap_ms_ = 50.0;
  double imu_timing_burst_wall_interval_ms_ = 1.0;
  double imu_timing_burst_stamp_interval_ms_ = 2.0;
  double imu_timing_warn_publish_ms_ = 10.0;
  bool has_last_imu_timing_ = false;
  double last_imu_publish_stamp_ = std::numeric_limits<double>::quiet_NaN();
  uint64_t imu_timing_row_ = 0;
  std::chrono::steady_clock::time_point last_imu_publish_wall_time_;
  std::ofstream imu_timing_log_;
#endif
  std::string frame_id_;
  bool send_by_rows_;
};

inline void DestinationPointCloudRos::init(const YAML::Node& config)
{
  yamlRead<bool>(config["ros"], 
      "ros_send_by_rows", send_by_rows_, false);

  bool dense_points;
  yamlRead<bool>(config["driver"], "dense_points", dense_points, false);
  if (dense_points)
    send_by_rows_ = false;

  yamlRead<std::string>(config["ros"], 
      "ros_frame_id", frame_id_, "rslidar");

  std::string ros_send_topic;
  yamlRead<std::string>(config["ros"], 
      "ros_send_point_cloud_topic", ros_send_topic, "rslidar_points");

  size_t ros_queue_length;
  yamlRead<size_t>(config["ros"], "ros_queue_length", ros_queue_length, 100);

  // 点云发布端 QoS。默认保持 RELIABLE（兼容老配置），导航配置里显式设 false。
  // BEST_EFFORT 的意义：发布线程不会因为任何订阅者没来得及 ACK 而阻塞。
  // 一帧点云 ~2.2MB，RELIABLE + 慢订阅者(i.e. 推理/可视化) 会把 publish 拖到 200ms+，
  // 驱动内部队列随即打满、丢帧，RSS 跟着每一帧往上爬。点云本来就是"要最新的"，
  // 丢旧帧比排队更正确，所以导航链路一律用 BEST_EFFORT。
  bool ros_cloud_qos_reliable = true;
  yamlRead<bool>(config["ros"], "ros_cloud_qos_reliable", ros_cloud_qos_reliable, true);
  rclcpp::QoS cloud_qos(rclcpp::KeepLast(std::max<size_t>(1, ros_queue_length)));
  if (ros_cloud_qos_reliable)
  {
    cloud_qos.reliable();
  }
  else
  {
    cloud_qos.best_effort();
  }

  static int node_index = 0;
  std::stringstream node_name;
  node_name << "rslidar_points_destination_" << node_index++;

  node_ptr_.reset(new rclcpp::Node(node_name.str()));

  pub_ = node_ptr_->create_publisher<sensor_msgs::msg::PointCloud2>(ros_send_topic, cloud_qos);
  RCLCPP_INFO(
      node_ptr_->get_logger(), "rslidar SDK point cloud publisher QoS: topic=%s reliability=%s depth=%zu",
      ros_send_topic.c_str(), ros_cloud_qos_reliable ? "reliable" : "best_effort",
      std::max<size_t>(1, ros_queue_length));
  // 把 malloc 调优是否真的传进本进程打出来：launch 的 additional_env 配错了不会有任何提示，
  // 排查内存时第一个要确认的就是这三个值，否则会在「改了没效果」上兜圈子。
  {
    const char* mmap_th = std::getenv("MALLOC_MMAP_THRESHOLD_");
    const char* trim_th = std::getenv("MALLOC_TRIM_THRESHOLD_");
    const char* arenas = std::getenv("MALLOC_ARENA_MAX");
    RCLCPP_INFO(
        node_ptr_->get_logger(),
        "rslidar SDK malloc tuning: MALLOC_MMAP_THRESHOLD_=%s MALLOC_TRIM_THRESHOLD_=%s MALLOC_ARENA_MAX=%s",
        mmap_th ? mmap_th : "(unset)", trim_th ? trim_th : "(unset)", arenas ? arenas : "(unset)");
  }

#ifdef ENABLE_IMU_DATA_PARSE
  std::string ros_send_imu_data_topic;
  yamlRead<std::string>(config["ros"], 
      "ros_send_imu_data_topic", ros_send_imu_data_topic, "rslidar_imu_data");
  size_t ros_imu_queue_length = 20;
  bool ros_imu_qos_reliable = false;
  yamlRead<size_t>(config["ros"], "ros_imu_queue_length", ros_imu_queue_length, 20);
  yamlRead<bool>(config["ros"], "ros_imu_qos_reliable", ros_imu_qos_reliable, false);
  auto imu_qos = rclcpp::QoS(rclcpp::KeepLast(std::max<size_t>(1, ros_imu_queue_length)));
  if (ros_imu_qos_reliable)
  {
    imu_qos.reliable();
  }
  else
  {
    imu_qos.best_effort();
  }
  imu_pub_ = node_ptr_->create_publisher<sensor_msgs::msg::Imu>(ros_send_imu_data_topic, imu_qos);
  RCLCPP_INFO(
      node_ptr_->get_logger(), "rslidar SDK IMU publisher QoS: topic=%s reliability=%s depth=%zu",
      ros_send_imu_data_topic.c_str(), ros_imu_qos_reliable ? "reliable" : "best_effort",
      std::max<size_t>(1, ros_imu_queue_length));
  yamlRead<bool>(config["ros"], "ros_imu_timing_log_enable", imu_timing_log_enable_, false);
  yamlRead<std::string>(
      config["ros"], "ros_imu_timing_log_path", imu_timing_log_path_,
      "mapping_sessions/rslidar_sdk_imu_publish_timing.csv");
  yamlRead<double>(config["ros"], "ros_imu_timing_warn_wall_gap_ms", imu_timing_warn_wall_gap_ms_, 50.0);
  yamlRead<double>(config["ros"], "ros_imu_timing_warn_stamp_gap_ms", imu_timing_warn_stamp_gap_ms_, 50.0);
  yamlRead<double>(config["ros"], "ros_imu_timing_burst_wall_interval_ms", imu_timing_burst_wall_interval_ms_, 1.0);
  yamlRead<double>(config["ros"], "ros_imu_timing_burst_stamp_interval_ms", imu_timing_burst_stamp_interval_ms_, 2.0);
  yamlRead<double>(config["ros"], "ros_imu_timing_warn_publish_ms", imu_timing_warn_publish_ms_, 10.0);
  if (imu_timing_log_enable_)
  {
    imu_timing_log_.open(imu_timing_log_path_, std::ios::out);
    if (!imu_timing_log_.is_open())
    {
      RCLCPP_WARN(
          node_ptr_->get_logger(), "Cannot open rslidar SDK IMU timing log: %s",
          imu_timing_log_path_.c_str());
      imu_timing_log_enable_ = false;
    }
    else
    {
      imu_timing_log_ << std::fixed << std::setprecision(9)
          << "row,source,publish_wall_sec,header_stamp,wall_interval_ms,stamp_interval_ms,"
          << "wall_minus_stamp_delta_ms,publish_duration_ms,warning_type\n";
      imu_timing_log_.flush();
      RCLCPP_INFO(
          node_ptr_->get_logger(), "rslidar SDK IMU timing log: %s",
          imu_timing_log_path_.c_str());
    }
  }
#endif

}

inline void DestinationPointCloudRos::sendPointCloud(const LidarPointCloudMsg& msg)
{
  pub_->publish(toRosMsg(msg, frame_id_, send_by_rows_));
}
#ifdef ENABLE_IMU_DATA_PARSE
inline void DestinationPointCloudRos::writeImuPublishTiming(
    double header_stamp,
    std::chrono::steady_clock::time_point publish_wall_time,
    double publish_duration_ms)
{
  if (!imu_timing_log_enable_ || !imu_timing_log_.is_open())
    return;

  const double publish_wall_sec =
      std::chrono::duration<double>(publish_wall_time.time_since_epoch()).count();
  double wall_interval_ms = std::numeric_limits<double>::quiet_NaN();
  double stamp_interval_ms = std::numeric_limits<double>::quiet_NaN();
  double wall_minus_stamp_delta_ms = std::numeric_limits<double>::quiet_NaN();
  std::vector<std::string> warnings;

  if (has_last_imu_timing_)
  {
    wall_interval_ms = std::chrono::duration<double, std::milli>(
        publish_wall_time - last_imu_publish_wall_time_).count();
    stamp_interval_ms = (header_stamp - last_imu_publish_stamp_) * 1000.0;
    wall_minus_stamp_delta_ms = wall_interval_ms - stamp_interval_ms;

    if (stamp_interval_ms < 0.0)
      warnings.emplace_back("STAMP_LOOPBACK");
    if (imu_timing_warn_wall_gap_ms_ > 0.0 && wall_interval_ms > imu_timing_warn_wall_gap_ms_)
      warnings.emplace_back("WALL_GAP");
    if (imu_timing_warn_stamp_gap_ms_ > 0.0 && stamp_interval_ms > imu_timing_warn_stamp_gap_ms_)
      warnings.emplace_back("STAMP_GAP");
    // 发布端 wall 间隔很小但 stamp 正常推进，说明 SDK 正在批量吐出积压 IMU。
    if (imu_timing_burst_wall_interval_ms_ > 0.0 &&
        imu_timing_burst_stamp_interval_ms_ > 0.0 &&
        wall_interval_ms < imu_timing_burst_wall_interval_ms_ &&
        stamp_interval_ms > imu_timing_burst_stamp_interval_ms_)
    {
      warnings.emplace_back("BURST_PUBLISH");
    }
  }
  if (imu_timing_warn_publish_ms_ > 0.0 && publish_duration_ms > imu_timing_warn_publish_ms_)
  {
    warnings.emplace_back("PUBLISH_SLOW");
  }

  imu_timing_log_
      << imu_timing_row_++ << ",rslidar_sdk_pub,"
      << publish_wall_sec << ","
      << header_stamp << ","
      << wall_interval_ms << ","
      << stamp_interval_ms << ","
      << wall_minus_stamp_delta_ms << ","
      << publish_duration_ms << ",";
  if (warnings.empty())
  {
    imu_timing_log_ << "OK\n";
  }
  else
  {
    for (size_t i = 0; i < warnings.size(); ++i)
    {
      if (i > 0) imu_timing_log_ << "|";
      imu_timing_log_ << warnings[i];
    }
    imu_timing_log_ << "\n";
  }
  if (!warnings.empty() || imu_timing_row_ % 100 == 0)
  {
    imu_timing_log_.flush();
  }

  last_imu_publish_wall_time_ = publish_wall_time;
  last_imu_publish_stamp_ = header_stamp;
  has_last_imu_timing_ = true;
}

inline void DestinationPointCloudRos::sendImuData(const std::shared_ptr<ImuData> & data)
{
  const auto publish_wall_time = std::chrono::steady_clock::now();
  const auto imu_msg = toRosMsg(data, frame_id_);
  imu_pub_->publish(imu_msg);
  const auto publish_done_time = std::chrono::steady_clock::now();
  const double publish_duration_ms =
      std::chrono::duration<double, std::milli>(publish_done_time - publish_wall_time).count();
  writeImuPublishTiming(data->timestamp, publish_wall_time, publish_duration_ms);
}
#endif
}  // namespace lidar
}  // namespace robosense

#endif
