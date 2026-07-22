#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include <geometry_msgs/msg/vector3.hpp>
#include <livox_ros_driver2/msg/custom_msg.hpp>
#include <livox_ros_driver2/msg/custom_point.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

namespace
{
double stampToSec(const builtin_interfaces::msg::Time &stamp)
{
  return static_cast<double>(stamp.sec) + static_cast<double>(stamp.nanosec) * 1e-9;
}

builtin_interfaces::msg::Time secToStamp(double sec)
{
  builtin_interfaces::msg::Time stamp;
  stamp.sec = static_cast<int32_t>(std::floor(sec));
  stamp.nanosec = static_cast<uint32_t>((sec - static_cast<double>(stamp.sec)) * 1e9);
  return stamp;
}

uint64_t secToNanosec(double sec)
{
  if (!std::isfinite(sec) || sec <= 0.0)
    return 0;
  return static_cast<uint64_t>(std::llround(sec * 1e9));
}

uint8_t clampReflectivity(float intensity)
{
  if (!std::isfinite(intensity))
    return 0;
  const float clamped = std::clamp(intensity, 0.0f, 255.0f);
  return static_cast<uint8_t>(std::lround(clamped));
}

bool hasField(const sensor_msgs::msg::PointCloud2 &msg, const std::string &name)
{
  return std::any_of(msg.fields.begin(), msg.fields.end(),
                     [&](const auto &field) { return field.name == name; });
}

std::array<double, 9> readMatrixParam(rclcpp::Node &node, const std::string &name)
{
  const std::vector<double> identity{1.0, 0.0, 0.0,
                                     0.0, 1.0, 0.0,
                                     0.0, 0.0, 1.0};
  const auto values = node.declare_parameter<std::vector<double>>(name, identity);
  std::array<double, 9> matrix{};
  if (values.size() != 9)
  {
    RCLCPP_WARN(node.get_logger(), "Parameter %s must contain 9 values. Use identity.", name.c_str());
    std::copy(identity.begin(), identity.end(), matrix.begin());
    return matrix;
  }
  std::copy(values.begin(), values.end(), matrix.begin());
  return matrix;
}

geometry_msgs::msg::Vector3 applyMatrix(const std::array<double, 9> &m, const geometry_msgs::msg::Vector3 &v)
{
  geometry_msgs::msg::Vector3 out;
  out.x = m[0] * v.x + m[1] * v.y + m[2] * v.z;
  out.y = m[3] * v.x + m[4] * v.y + m[5] * v.z;
  out.z = m[6] * v.x + m[7] * v.y + m[8] * v.z;
  return out;
}
}  // namespace

class RsairyToLivoxBridge : public rclcpp::Node
{
public:
  RsairyToLivoxBridge() : Node("rsairy_to_livox_bridge")
  {
    input_cloud_topic_ = declare_parameter<std::string>("input_cloud_topic", "/rslidar_points");
    input_imu_topic_ = declare_parameter<std::string>("input_imu_topic", "/rslidar_imu_data");
    output_lidar_topic_ = declare_parameter<std::string>("output_lidar_topic", "/livox/lidar");
    output_imu_topic_ = declare_parameter<std::string>("output_imu_topic", "/livox/imu");
    output_frame_id_ = declare_parameter<std::string>("output_frame_id", "livox");
    timestamp_field_ = declare_parameter<std::string>("timestamp_field", "timestamp");

    min_range_ = declare_parameter<double>("min_range", 0.2);
    max_range_ = declare_parameter<double>("max_range", 80.0);
    point_filter_num_ = std::max<int>(1, static_cast<int>(declare_parameter<int>("point_filter_num", 1)));
    enable_roi_ = declare_parameter<bool>("enable_roi", false);
    roi_min_x_ = declare_parameter<double>("roi_min_x", -1000.0);
    roi_max_x_ = declare_parameter<double>("roi_max_x", 1000.0);
    roi_min_y_ = declare_parameter<double>("roi_min_y", -1000.0);
    roi_max_y_ = declare_parameter<double>("roi_max_y", 1000.0);
    roi_min_z_ = declare_parameter<double>("roi_min_z", -1000.0);
    roi_max_z_ = declare_parameter<double>("roi_max_z", 1000.0);
    max_line_ = std::max<int>(1, static_cast<int>(declare_parameter<int>("max_line", 96)));
    line_modulo_ = declare_parameter<bool>("line_modulo", false);
    livox_tag_ = static_cast<uint8_t>(declare_parameter<int>("livox_tag", 0x10));
    publish_empty_cloud_ = declare_parameter<bool>("publish_empty_cloud", false);

    imu_time_offset_ = declare_parameter<double>("imu_time_offset", 0.0);
    imu_acc_scale_ = declare_parameter<double>("imu_acc_scale", 9.80665);
    imu_gyro_scale_ = declare_parameter<double>("imu_gyro_scale", 1.0);
    imu_acc_transform_ = readMatrixParam(*this, "imu_acc_transform");
    imu_gyro_transform_ = readMatrixParam(*this, "imu_gyro_transform");

    auto sensor_qos = rclcpp::SensorDataQoS();
    cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      input_cloud_topic_, sensor_qos, std::bind(&RsairyToLivoxBridge::cloudCallback, this, std::placeholders::_1));
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      input_imu_topic_, sensor_qos, std::bind(&RsairyToLivoxBridge::imuCallback, this, std::placeholders::_1));

    lidar_pub_ = create_publisher<livox_ros_driver2::msg::CustomMsg>(output_lidar_topic_, rclcpp::QoS(20).reliable());
    imu_pub_ = create_publisher<sensor_msgs::msg::Imu>(output_imu_topic_, rclcpp::QoS(200).reliable());

    RCLCPP_INFO(get_logger(), "RSAIRY bridge: %s -> %s, %s -> %s",
                input_cloud_topic_.c_str(), output_lidar_topic_.c_str(),
                input_imu_topic_.c_str(), output_imu_topic_.c_str());
  }

private:
  void cloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    if (!hasField(*msg, timestamp_field_))
    {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000,
                            "Input cloud has no '%s' field. Rebuild rslidar_sdk with POINT_TYPE=XYZIRT.",
                            timestamp_field_.c_str());
      return;
    }
    if (!hasField(*msg, "x") || !hasField(*msg, "y") || !hasField(*msg, "z"))
      return;

    const bool has_intensity = hasField(*msg, "intensity");
    const bool has_ring = hasField(*msg, "ring");
    const size_t point_count = static_cast<size_t>(msg->width) * static_cast<size_t>(msg->height);
    if (point_count == 0)
      return;

    double min_time = std::numeric_limits<double>::max();
    double max_time = -std::numeric_limits<double>::max();
    sensor_msgs::PointCloud2ConstIterator<double> ts_scan(*msg, timestamp_field_);
    for (size_t i = 0; i < point_count; ++i, ++ts_scan)
    {
      const double t = *ts_scan;
      if (!std::isfinite(t) || t <= 0.0)
        continue;
      min_time = std::min(min_time, t);
      max_time = std::max(max_time, t);
    }
    if (min_time == std::numeric_limits<double>::max())
    {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Input cloud has no valid point timestamps.");
      return;
    }

    livox_ros_driver2::msg::CustomMsg out;
    out.header.stamp = secToStamp(min_time);
    out.header.frame_id = output_frame_id_;
    out.timebase = secToNanosec(min_time);
    out.lidar_id = 0;
    out.rsvd = {0, 0, 0};
    out.points.reserve(point_count / static_cast<size_t>(point_filter_num_) + 1);

    sensor_msgs::PointCloud2ConstIterator<float> iter_x(*msg, "x");
    sensor_msgs::PointCloud2ConstIterator<float> iter_y(*msg, "y");
    sensor_msgs::PointCloud2ConstIterator<float> iter_z(*msg, "z");
    sensor_msgs::PointCloud2ConstIterator<double> iter_ts(*msg, timestamp_field_);
    std::unique_ptr<sensor_msgs::PointCloud2ConstIterator<float>> iter_intensity;
    std::unique_ptr<sensor_msgs::PointCloud2ConstIterator<uint16_t>> iter_ring;
    if (has_intensity)
      iter_intensity = std::make_unique<sensor_msgs::PointCloud2ConstIterator<float>>(*msg, "intensity");
    if (has_ring)
      iter_ring = std::make_unique<sensor_msgs::PointCloud2ConstIterator<uint16_t>>(*msg, "ring");

    const double min_range_sq = min_range_ * min_range_;
    const double max_range_sq = max_range_ * max_range_;
    for (size_t i = 0; i < point_count; ++i)
    {
      const float x = *iter_x;
      const float y = *iter_y;
      const float z = *iter_z;
      const double t = *iter_ts;
      const float intensity = iter_intensity ? **iter_intensity : 0.0f;
      const uint16_t ring = iter_ring ? **iter_ring : 0;

      ++iter_x;
      ++iter_y;
      ++iter_z;
      ++iter_ts;
      if (iter_intensity)
        ++(*iter_intensity);
      if (iter_ring)
        ++(*iter_ring);

      if (i % static_cast<size_t>(point_filter_num_) != 0)
        continue;

      if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z) || !std::isfinite(t))
        continue;

      const double range_sq = static_cast<double>(x) * x + static_cast<double>(y) * y + static_cast<double>(z) * z;
      if (range_sq < min_range_sq || range_sq > max_range_sq)
        continue;

      // 先在桥接侧裁剪 ROI，减少 FAST-LIO 后续去畸变、建图和发布压力。
      if (enable_roi_ &&
          (x < roi_min_x_ || x > roi_max_x_ ||
           y < roi_min_y_ || y > roi_max_y_ ||
           z < roi_min_z_ || z > roi_max_z_))
      {
        continue;
      }

      const double offset_ns_d = (t - min_time) * 1e9;
      if (offset_ns_d < 0.0 || offset_ns_d > static_cast<double>(std::numeric_limits<uint32_t>::max()))
        continue;

      livox_ros_driver2::msg::CustomPoint point;
      point.x = x;
      point.y = y;
      point.z = z;
      point.reflectivity = clampReflectivity(intensity);
      point.tag = livox_tag_;
      const uint16_t line = line_modulo_ ? static_cast<uint16_t>(ring % max_line_) : ring;
      if (line >= static_cast<uint16_t>(max_line_))
        continue;
      point.line = static_cast<uint8_t>(line);
      point.offset_time = static_cast<uint32_t>(std::llround(offset_ns_d));
      out.points.push_back(point);
    }

    out.point_num = static_cast<uint32_t>(out.points.size());
    if (out.point_num > 0 || publish_empty_cloud_)
      lidar_pub_->publish(out);

    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
                         "Livox cloud: in=%zu out=%u duration=%.6fs first=%.6f last=%.6f",
                         point_count, out.point_num, max_time - min_time, min_time, max_time);
  }

  void imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg)
  {
    sensor_msgs::msg::Imu out = *msg;
    const double t = stampToSec(msg->header.stamp) + imu_time_offset_;
    out.header.stamp = secToStamp(t);
    out.header.frame_id = output_frame_id_;

    auto acc = applyMatrix(imu_acc_transform_, msg->linear_acceleration);
    auto gyro = applyMatrix(imu_gyro_transform_, msg->angular_velocity);
    out.linear_acceleration.x = acc.x * imu_acc_scale_;
    out.linear_acceleration.y = acc.y * imu_acc_scale_;
    out.linear_acceleration.z = acc.z * imu_acc_scale_;
    out.angular_velocity.x = gyro.x * imu_gyro_scale_;
    out.angular_velocity.y = gyro.y * imu_gyro_scale_;
    out.angular_velocity.z = gyro.z * imu_gyro_scale_;

    imu_pub_->publish(out);
  }

  std::string input_cloud_topic_;
  std::string input_imu_topic_;
  std::string output_lidar_topic_;
  std::string output_imu_topic_;
  std::string output_frame_id_;
  std::string timestamp_field_;
  double min_range_ = 0.2;
  double max_range_ = 80.0;
  int point_filter_num_ = 1;
  bool enable_roi_ = false;
  double roi_min_x_ = -1000.0;
  double roi_max_x_ = 1000.0;
  double roi_min_y_ = -1000.0;
  double roi_max_y_ = 1000.0;
  double roi_min_z_ = -1000.0;
  double roi_max_z_ = 1000.0;
  int max_line_ = 96;
  bool line_modulo_ = false;
  uint8_t livox_tag_ = 0x10;
  bool publish_empty_cloud_ = false;
  double imu_time_offset_ = 0.0;
  double imu_acc_scale_ = 9.80665;
  double imu_gyro_scale_ = 1.0;
  std::array<double, 9> imu_acc_transform_{};
  std::array<double, 9> imu_gyro_transform_{};

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Publisher<livox_ros_driver2::msg::CustomMsg>::SharedPtr lidar_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<RsairyToLivoxBridge>());
  rclcpp::shutdown();
  return 0;
}
