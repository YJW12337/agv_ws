#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <unordered_set>
#include <vector>

#include <Eigen/Dense>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <std_msgs/msg/header.hpp>
#include <tf2/time.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

namespace
{

struct PointXYZ
{
  float x{0.0F};
  float y{0.0F};
  float z{0.0F};
};

struct VoxelKey
{
  int64_t x{0};
  int64_t y{0};
  int64_t z{0};

  bool operator==(const VoxelKey & other) const
  {
    return x == other.x && y == other.y && z == other.z;
  }
};

struct VoxelKeyHash
{
  size_t operator()(const VoxelKey & key) const
  {
    // 三个大质数用于降低规则点云落入相同哈希桶的概率。
    const auto hx = std::hash<int64_t>{}(key.x * 73856093LL);
    const auto hy = std::hash<int64_t>{}(key.y * 19349663LL);
    const auto hz = std::hash<int64_t>{}(key.z * 83492791LL);
    return hx ^ (hy << 1U) ^ (hz << 2U);
  }
};

Eigen::Affine3d transform_to_affine(const geometry_msgs::msg::TransformStamped & msg)
{
  Eigen::Affine3d transform = Eigen::Affine3d::Identity();
  transform.translation() = Eigen::Vector3d(
    msg.transform.translation.x,
    msg.transform.translation.y,
    msg.transform.translation.z);
  Eigen::Quaterniond quaternion(
    msg.transform.rotation.w,
    msg.transform.rotation.x,
    msg.transform.rotation.y,
    msg.transform.rotation.z);
  if (!std::isfinite(quaternion.norm()) || quaternion.norm() < 1e-9) {
    quaternion = Eigen::Quaterniond::Identity();
  } else {
    quaternion.normalize();
  }
  transform.linear() = quaternion.toRotationMatrix();
  return transform;
}

VoxelKey make_voxel_key(const Eigen::Vector3d & point, const double voxel_size)
{
  return VoxelKey{
    static_cast<int64_t>(std::floor(point.x() / voxel_size)),
    static_cast<int64_t>(std::floor(point.y() / voxel_size)),
    static_cast<int64_t>(std::floor(point.z() / voxel_size))};
}

}  // namespace

class LocalObstacleCloudFilterNode final : public rclcpp::Node
{
public:
  LocalObstacleCloudFilterNode()
  : Node("local_obstacle_cloud_filter_node")
  {
    input_topic_ = declare_parameter<std::string>("input_topic", "/cloud_registered_imu_raw");
    obstacle_topic_ =
      declare_parameter<std::string>("obstacle_topic", "/fastlio_nav2/local_obstacles");
    clearing_topic_ =
      declare_parameter<std::string>("clearing_topic", "/fastlio_nav2/local_clearing");
    height_reference_frame_ =
      declare_parameter<std::string>("height_reference_frame", "base_link");

    min_obstacle_height_ = declare_parameter<double>("min_obstacle_height", 0.45);
    max_obstacle_height_ = declare_parameter<double>("max_obstacle_height", 0.60);
    obstacle_min_range_ = declare_parameter<double>("obstacle_min_range", 0.50);
    obstacle_max_range_ = declare_parameter<double>("obstacle_max_range", 3.00);
    raytrace_min_range_ = declare_parameter<double>("raytrace_min_range", 0.50);
    raytrace_max_range_ = declare_parameter<double>("raytrace_max_range", 3.50);
    obstacle_voxel_size_ = declare_parameter<double>("obstacle_voxel_size", 0.05);
    clearing_voxel_size_ = declare_parameter<double>("clearing_voxel_size", 0.10);
    transform_timeout_sec_ = declare_parameter<double>("transform_timeout_sec", 0.10);
    obstacle_fov_deg_ = declare_parameter<double>("obstacle_fov_deg", 90.0);

    // ---- 车身包围盒过滤 (替代粗糙的 min_range 圆柱盲区) ----
    robot_body_filter_enabled_ =
      declare_parameter<bool>("robot_body_filter_enabled", true);
    robot_body_x_min_ = declare_parameter<double>("robot_body_x_min", -0.50);
    robot_body_x_max_ = declare_parameter<double>("robot_body_x_max", 0.50);
    robot_body_y_min_ = declare_parameter<double>("robot_body_y_min", -0.42);
    robot_body_y_max_ = declare_parameter<double>("robot_body_y_max", 0.42);
    robot_body_z_min_ = declare_parameter<double>("robot_body_z_min", -0.40);
    robot_body_z_max_ = declare_parameter<double>("robot_body_z_max", 0.90);

    validate_parameters();

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    const auto qos = rclcpp::SensorDataQoS();
    obstacle_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(obstacle_topic_, qos);
    clearing_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(clearing_topic_, qos);
    // 输入是原始 /rslidar_points 转 ROS 轴后的稳定云，由 raw_rslidar_to_ros_cloud.py 按
    // BEST_EFFORT 发布，订阅必须同样 BEST_EFFORT（RELIABLE 与 BEST_EFFORT 在 ROS2 里不兼容、
    // 不会连接）。模式F 下这个 topic 由 fastlio_odom_to_base_node 用 RELIABLE 转发，
    // RELIABLE 发布 + BEST_EFFORT 订阅仍能连上，保持 BEST_EFFORT 两种上游都兼容。
    // 输出小障碍/清障云保持 SensorDataQoS 兼容 Nav2 订阅。
    create_cloud_subscription();

    // ---- 断流看门狗 ----
    // 2026-10-30 实测过：bridge -> 本节点的点云投递静默停掉 294 s，期间局部代价地图
    // 只能反复拿最后一帧陈旧点云去 raytrace，每秒刷一条 "Sensor origin ... out of map
    // bounds ... cannot raytrace"，局部避障事实上已经失效，而本节点日志一片空白，
    // 完全看不出来。这里主动检测：断流报警 + 超过阈值重建订阅（DDS 读取端假死自愈）。
    stall_warn_sec_ = declare_parameter<double>("stall_warn_sec", 3.0);
    stall_resubscribe_sec_ = declare_parameter<double>("stall_resubscribe_sec", 10.0);
    last_cloud_steady_ = std::chrono::steady_clock::now();
    start_steady_ = last_cloud_steady_;
    watchdog_timer_ = create_wall_timer(
      std::chrono::seconds(1),
      std::bind(&LocalObstacleCloudFilterNode::check_stream_watchdog, this));

    RCLCPP_INFO(
      get_logger(),
      "局部障碍点云过滤已启动：%s -> [%s, %s]，高度参考=%s 范围=[%.2f, %.2f] m，"
      "障碍距离=[%.2f, %.2f] m，清障距离=[%.2f, %.2f] m，"
      "车身包围盒=%s [x=%.2f~%.2f, y=%.2f~%.2f, z=%.2f~%.2f]",
      input_topic_.c_str(), obstacle_topic_.c_str(), clearing_topic_.c_str(),
      height_reference_frame_.c_str(), min_obstacle_height_, max_obstacle_height_,
      obstacle_min_range_, obstacle_max_range_, raytrace_min_range_, raytrace_max_range_,
      robot_body_filter_enabled_ ? "ON" : "OFF",
      robot_body_x_min_, robot_body_x_max_,
      robot_body_y_min_, robot_body_y_max_,
      robot_body_z_min_, robot_body_z_max_);
  }

private:
  void validate_parameters() const
  {
    if (input_topic_.empty() || obstacle_topic_.empty() || clearing_topic_.empty()) {
      throw std::runtime_error("input_topic、obstacle_topic 和 clearing_topic 不能为空");
    }
    if (height_reference_frame_.empty()) {
      throw std::runtime_error("height_reference_frame 不能为空");
    }
    if (min_obstacle_height_ >= max_obstacle_height_) {
      throw std::runtime_error("min_obstacle_height 必须小于 max_obstacle_height");
    }
    if (obstacle_min_range_ < 0.0 || obstacle_min_range_ >= obstacle_max_range_) {
      throw std::runtime_error("障碍距离范围无效");
    }
    if (raytrace_min_range_ < 0.0 || raytrace_min_range_ >= raytrace_max_range_) {
      throw std::runtime_error("清障距离范围无效");
    }
    if (raytrace_max_range_ < obstacle_max_range_) {
      throw std::runtime_error("raytrace_max_range 不应小于 obstacle_max_range");
    }
    if (obstacle_voxel_size_ <= 0.0 || clearing_voxel_size_ <= 0.0) {
      throw std::runtime_error("体素尺寸必须大于 0");
    }
    if (transform_timeout_sec_ < 0.0) {
      throw std::runtime_error("transform_timeout_sec 不能小于 0");
    }
    if (obstacle_fov_deg_ < 0.0 || obstacle_fov_deg_ > 360.0) {
      throw std::runtime_error("obstacle_fov_deg 必须在 [0, 360] 之间");
    }
  }

  bool lookup_transform(
    const std::string & target_frame,
    const std::string & source_frame,
    const builtin_interfaces::msg::Time & stamp,
    Eigen::Affine3d & target_t_source)
  {
    if (source_frame == target_frame) {
      target_t_source = Eigen::Affine3d::Identity();
      return true;
    }

    try {
      const auto transform = tf_buffer_->lookupTransform(
        target_frame, source_frame, rclcpp::Time(stamp),
        tf2::durationFromSec(transform_timeout_sec_));
      target_t_source = transform_to_affine(transform);
      return true;
    } catch (const tf2::TransformException & error) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "等待 TF %s <- %s：%s",
        target_frame.c_str(), source_frame.c_str(), error.what());
      return false;
    }
  }

  sensor_msgs::msg::PointCloud2 make_cloud(
    const std_msgs::msg::Header & header,
    const std::vector<PointXYZ> & points) const
  {
    sensor_msgs::msg::PointCloud2 output;
    output.header = header;
    sensor_msgs::PointCloud2Modifier modifier(output);
    modifier.setPointCloud2FieldsByString(1, "xyz");
    modifier.resize(points.size());

    sensor_msgs::PointCloud2Iterator<float> iter_x(output, "x");
    sensor_msgs::PointCloud2Iterator<float> iter_y(output, "y");
    sensor_msgs::PointCloud2Iterator<float> iter_z(output, "z");
    for (const auto & point : points) {
      *iter_x = point.x;
      *iter_y = point.y;
      *iter_z = point.z;
      ++iter_x;
      ++iter_y;
      ++iter_z;
    }
    return output;
  }

  void cloud_callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    last_cloud_steady_ = std::chrono::steady_clock::now();
    got_cloud_ = true;
    resubscribe_done_ = false;

    if (msg->header.frame_id.empty()) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "输入点云 frame_id 为空，已丢弃");
      return;
    }

    Eigen::Affine3d reference_t_source = Eigen::Affine3d::Identity();
    if (!lookup_transform(
        height_reference_frame_, msg->header.frame_id, msg->header.stamp, reference_t_source))
    {
      return;
    }

    // 车身包围盒过滤用 base_link 坐标
    Eigen::Affine3d base_t_source = Eigen::Affine3d::Identity();
    const bool have_base_tf = robot_body_filter_enabled_ &&
      lookup_transform("base_link", msg->header.frame_id, msg->header.stamp, base_t_source);

    std::vector<PointXYZ> obstacle_points;
    std::vector<PointXYZ> clearing_points;
    obstacle_points.reserve(msg->width * msg->height / 8U + 1U);
    clearing_points.reserve(msg->width * msg->height / 4U + 1U);

    std::unordered_set<VoxelKey, VoxelKeyHash> obstacle_voxels;
    std::unordered_set<VoxelKey, VoxelKeyHash> clearing_voxels;
    obstacle_voxels.reserve(obstacle_points.capacity());
    clearing_voxels.reserve(clearing_points.capacity());

    const double obstacle_min_sq = obstacle_min_range_ * obstacle_min_range_;
    const double obstacle_max_sq = obstacle_max_range_ * obstacle_max_range_;
    const double raytrace_min_sq = raytrace_min_range_ * raytrace_min_range_;
    const double raytrace_max_sq = raytrace_max_range_ * raytrace_max_range_;

    size_t invalid_points = 0U;
    size_t range_rejected = 0U;
    size_t height_rejected = 0U;
    size_t body_rejected = 0U;

    try {
      sensor_msgs::PointCloud2ConstIterator<float> iter_x(*msg, "x");
      sensor_msgs::PointCloud2ConstIterator<float> iter_y(*msg, "y");
      sensor_msgs::PointCloud2ConstIterator<float> iter_z(*msg, "z");
      for (; iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z) {
        const PointXYZ source_point{*iter_x, *iter_y, *iter_z};
        if (!std::isfinite(source_point.x) ||
          !std::isfinite(source_point.y) ||
          !std::isfinite(source_point.z))
        {
          ++invalid_points;
          continue;
        }

        const Eigen::Vector3d source(
          static_cast<double>(source_point.x),
          static_cast<double>(source_point.y),
          static_cast<double>(source_point.z));
        const double range_sq = source.squaredNorm();
        if (range_sq < raytrace_min_sq || range_sq > raytrace_max_sq) {
          ++range_rejected;
          continue;
        }

        const Eigen::Vector3d reference = reference_t_source * source;

        // 清障云不降采样，保留全部点供 Nav2 VoxelLayer raytracing
        // 完整清除传感器射线穿过的 voxel。降采样会导致射线覆盖率不足，
        // 大量栅格只被 marking 不被 clearing，造成"看到的地方全是障碍"。
        clearing_points.push_back(source_point);

        // ---- 车身包围盒过滤 (base_link 坐标系) ----
        if (robot_body_filter_enabled_ && have_base_tf) {
          const Eigen::Vector3d base = base_t_source * source;
          if (base.x() >= robot_body_x_min_ && base.x() <= robot_body_x_max_ &&
            base.y() >= robot_body_y_min_ && base.y() <= robot_body_y_max_ &&
            base.z() >= robot_body_z_min_ && base.z() <= robot_body_z_max_)
          {
            ++body_rejected;
            continue;
          }
        } else {
          // fallback: TF 不可用时退化为小半径圆柱过滤
          const double body_horizontal_sq =
            reference.x() * reference.x() + reference.y() * reference.y();
          if (body_horizontal_sq < obstacle_min_sq) {
            ++body_rejected;
            continue;
          }
        }

        // 最大距离过滤 (保留，用于限制障碍标记范围)
        const double body_horizontal_sq =
          reference.x() * reference.x() + reference.y() * reference.y();
        if (body_horizontal_sq > obstacle_max_sq) {
          ++body_rejected;
          continue;
        }

        // 只保留小车正前方 FOV 内的障碍点云，忽略侧面和后方
        if (obstacle_fov_deg_ > 0.0 && obstacle_fov_deg_ < 360.0) {
          const double fov_half = (obstacle_fov_deg_ / 2.0) * M_PI / 180.0;
          const double angle = std::atan2(reference.y(), reference.x());
          if (std::abs(angle) > fov_half) {
            continue;
          }
        }
        if (reference.z() < min_obstacle_height_ || reference.z() > max_obstacle_height_) {
          ++height_rejected;
          continue;
        }

        const auto obstacle_key = make_voxel_key(reference, obstacle_voxel_size_);
        if (obstacle_voxels.insert(obstacle_key).second) {
          obstacle_points.push_back(source_point);
        }
      }
    } catch (const std::runtime_error & error) {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "输入点云缺少 float32 x/y/z 字段：%s", error.what());
      return;
    }

    obstacle_pub_->publish(make_cloud(msg->header, obstacle_points));
    clearing_pub_->publish(make_cloud(msg->header, clearing_points));

    const size_t input_points = static_cast<size_t>(msg->width) * msg->height;
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "局部障碍点云：输入=%zu 障碍=%zu 清障=%zu invalid=%zu range_drop=%zu height_drop=%zu body_drop=%zu",
      input_points, obstacle_points.size(), clearing_points.size(),
      invalid_points, range_rejected, height_rejected, body_rejected);
  }

  void create_cloud_subscription()
  {
    cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      input_topic_, rclcpp::QoS(rclcpp::KeepLast(10)).best_effort(),
      std::bind(&LocalObstacleCloudFilterNode::cloud_callback, this, std::placeholders::_1));
  }

  void check_stream_watchdog()
  {
    const auto now = std::chrono::steady_clock::now();
    const double silent_sec = std::chrono::duration<double>(now - last_cloud_steady_).count();

    // 启动阶段雷达驱动要 8~10 s 才出第一帧，这段时间别刷告警。
    if (!got_cloud_ &&
      std::chrono::duration<double>(now - start_steady_).count() < stall_resubscribe_sec_)
    {
      return;
    }
    if (silent_sec < stall_warn_sec_) {
      if (stall_announced_) {
        stall_announced_ = false;
        RCLCPP_INFO(
          get_logger(), "局部避障点云已恢复：断流 %.1f s 后 %s 重新有消息",
          last_stall_sec_, input_topic_.c_str());
      }
      return;
    }

    stall_announced_ = true;
    last_stall_sec_ = silent_sec;
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "局部避障点云断流 %.1f s（%s 无消息）：局部代价地图既不能标记也不能清障，"
      "Nav2 会一直报 Sensor origin out of map bounds；满 %.0f s 自动重建订阅。",
      silent_sec, input_topic_.c_str(), stall_resubscribe_sec_);

    if (silent_sec >= stall_resubscribe_sec_ && !resubscribe_done_) {
      resubscribe_done_ = true;
      cloud_sub_.reset();
      create_cloud_subscription();
      RCLCPP_WARN(
        get_logger(), "点云已静默 %.1f s，已重建对 %s 的订阅（DDS 读取端假死自愈）",
        silent_sec, input_topic_.c_str());
    }
  }

  std::string input_topic_;
  std::string obstacle_topic_;
  std::string clearing_topic_;
  std::string height_reference_frame_;

  double min_obstacle_height_{-0.14};
  double max_obstacle_height_{0.56};
  double obstacle_min_range_{0.50};
  double obstacle_max_range_{3.00};
  double raytrace_min_range_{0.50};
  double raytrace_max_range_{3.50};
  double obstacle_voxel_size_{0.05};
  double clearing_voxel_size_{0.10};
  double transform_timeout_sec_{0.10};
  double obstacle_fov_deg_{90.0};

  // 车身包围盒
  bool robot_body_filter_enabled_{true};
  double robot_body_x_min_{-0.40};
  double robot_body_x_max_{0.50};
  double robot_body_y_min_{-0.42};
  double robot_body_y_max_{0.42};
  double robot_body_z_min_{-0.30};
  double robot_body_z_max_{0.80};

  // 断流看门狗状态
  double stall_warn_sec_{3.0};
  double stall_resubscribe_sec_{10.0};
  bool got_cloud_{false};
  bool stall_announced_{false};
  bool resubscribe_done_{false};
  double last_stall_sec_{0.0};
  std::chrono::steady_clock::time_point last_cloud_steady_{};
  std::chrono::steady_clock::time_point start_steady_{};
  rclcpp::TimerBase::SharedPtr watchdog_timer_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr obstacle_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr clearing_pub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LocalObstacleCloudFilterNode>());
  rclcpp::shutdown();
  return 0;
}
