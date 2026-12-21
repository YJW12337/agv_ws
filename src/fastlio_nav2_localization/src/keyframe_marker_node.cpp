// 独立的关键帧可视化节点：只读 poses_optimized.txt 在 map 系画关键帧小球，
// 不加载任何 PCD，与定位链路（BEVPlace / TEASER）彻底解耦，方案一和方案二都能看到关键帧。
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <rclcpp/rclcpp.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

namespace
{

struct PoseRecord
{
  std::uint32_t id{0};
  double stamp{0.0};
  Eigen::Vector3d translation{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond rotation{Eigen::Quaterniond::Identity()};
};

std::filesystem::path resolve_path(
  const std::filesystem::path & base_dir, const std::filesystem::path & raw_path)
{
  if (raw_path.is_absolute()) {
    return raw_path;
  }
  return base_dir / raw_path;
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

// 与 teaser_feature_relocalization_node 的 input_to_internal_matrix 完全一致：
// 把历史 FAST-LIO 原始轴（-Z 前、-X 左、Y 上）映射到 ROS（X 前、Y 左、Z 上）。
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

Eigen::Matrix4f homogeneous_remap(const Eigen::Matrix3f & linear_remap)
{
  Eigen::Matrix4f remap = Eigen::Matrix4f::Identity();
  remap.block<3, 3>(0, 0) = linear_remap;
  return remap;
}

Eigen::Affine3f pose_to_affine(const PoseRecord & pose)
{
  Eigen::Affine3f transform = Eigen::Affine3f::Identity();
  transform.linear() = pose.rotation.cast<float>().toRotationMatrix();
  transform.translation() = pose.translation.cast<float>();
  return transform;
}

std::vector<PoseRecord> load_poses(
  const std::filesystem::path & session_dir, const std::string & poses_file)
{
  const auto poses_path = resolve_path(session_dir, poses_file);
  std::ifstream in(poses_path);
  if (!in) {
    throw std::runtime_error("failed to open poses file: " + poses_path.string());
  }

  std::vector<PoseRecord> poses;
  std::string line;
  std::size_t line_number = 0;
  while (std::getline(in, line)) {
    ++line_number;
    if (line.empty() || line.front() == '#') {
      continue;
    }

    std::istringstream ss(line);
    PoseRecord pose;
    std::string pcd_path;
    double qx = 0.0;
    double qy = 0.0;
    double qz = 0.0;
    double qw = 1.0;
    if (!(ss >> pose.id >> pose.stamp >> pcd_path >> pose.translation.x() >> pose.translation.y() >>
      pose.translation.z() >> qx >> qy >> qz >> qw))
    {
      throw std::runtime_error(
        "invalid poses line " + std::to_string(line_number) + " in " + poses_path.string());
    }

    pose.rotation = Eigen::Quaterniond{qw, qx, qy, qz};
    if (pose.rotation.norm() < std::numeric_limits<double>::epsilon()) {
      pose.rotation = Eigen::Quaterniond::Identity();
    } else {
      pose.rotation.normalize();
    }
    poses.push_back(pose);
  }
  return poses;
}

}  // namespace

class KeyframeMarkerNode : public rclcpp::Node
{
public:
  KeyframeMarkerNode()
  : Node("keyframe_marker_node")
  {
    session_dir_ = declare_parameter<std::string>("session_dir", "");
    poses_file_ = declare_parameter<std::string>("poses_file", "poses_optimized.txt");
    map_frame_ = declare_parameter<std::string>("map_frame", "map");
    keyframe_marker_topic_ = declare_parameter<std::string>(
      "keyframe_marker_topic", "/fastlio_nav2/teaser/keyframes");
    marker_scale_ = declare_parameter<double>("marker_scale", 0.12);
    marker_publish_period_sec_ = declare_parameter<double>("marker_publish_period_sec", 2.0);

    source_forward_axis_ = declare_parameter<std::string>("source_forward_axis", "z");
    source_forward_sign_ = declare_parameter<double>("source_forward_sign", -1.0);
    source_left_axis_ = declare_parameter<std::string>("source_left_axis", "x");
    source_left_sign_ = declare_parameter<double>("source_left_sign", -1.0);
    source_up_axis_ = declare_parameter<std::string>("source_up_axis", "y");
    source_up_sign_ = declare_parameter<double>("source_up_sign", 1.0);

    // 三轴也可以写成一个字符串传进来，例如 "x,y,z" / "1,1,1"。
    // 原因：launch 生成的 params 文件里裸写的 y 会被 YAML 1.1 当成布尔 true，
    // 报 "parameter is of type bool, setting it to string is not allowed"。
    // 传 "x,y,z" 这种带逗号的字符串不会触发该问题。
    const auto split_axes = [](const std::string & text) {
        std::vector<std::string> parts;
        std::string current;
        for (const char ch : text) {
          if (ch == ',' || ch == ' ' || ch == ';') {
            if (!current.empty()) { parts.push_back(current); current.clear(); }
          } else {
            current.push_back(ch);
          }
        }
        if (!current.empty()) { parts.push_back(current); }
        return parts;
      };
    const std::string axes_order = declare_parameter<std::string>("source_axes_order", "");
    const std::string axes_signs = declare_parameter<std::string>("source_axes_signs", "");
    if (!axes_order.empty()) {
      const auto parts = split_axes(axes_order);
      if (parts.size() != 3) {
        throw std::runtime_error("source_axes_order 需要 3 个轴，例如 x,y,z");
      }
      source_forward_axis_ = parts[0];
      source_left_axis_ = parts[1];
      source_up_axis_ = parts[2];
    }
    if (!axes_signs.empty()) {
      const auto parts = split_axes(axes_signs);
      if (parts.size() != 3) {
        throw std::runtime_error("source_axes_signs 需要 3 个数，例如 -1,-1,1");
      }
      source_forward_sign_ = std::stod(parts[0]);
      source_left_sign_ = std::stod(parts[1]);
      source_up_sign_ = std::stod(parts[2]);
    }

    if (session_dir_.empty()) {
      throw std::runtime_error("session_dir is required");
    }

    const auto remap = input_to_internal_matrix(
      source_forward_axis_, source_forward_sign_,
      source_left_axis_, source_left_sign_,
      source_up_axis_, source_up_sign_);
    raw_fastlio_to_ros_h_ = homogeneous_remap(remap);

    poses_ = load_poses(std::filesystem::path(session_dir_), poses_file_);
    if (poses_.empty()) {
      throw std::runtime_error("poses file has no keyframes");
    }

    // 关键帧加载后不变，用 transient_local 让后启动的 RViz 也能立即收到全部关键帧。
    const auto marker_qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
    keyframe_marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
      keyframe_marker_topic_, marker_qos);
    const auto period = std::chrono::duration<double>(marker_publish_period_sec_);
    keyframe_marker_timer_ = create_wall_timer(
      period, std::bind(&KeyframeMarkerNode::publish_keyframe_markers, this));
    publish_keyframe_markers();

    RCLCPP_INFO(
      get_logger(), "loaded %zu keyframes from %s, publishing markers on '%s' in frame '%s'",
      poses_.size(),
      resolve_path(std::filesystem::path(session_dir_), poses_file_).string().c_str(),
      keyframe_marker_topic_.c_str(), map_frame_.c_str());
  }

private:
  Eigen::Affine3f historical_pose_to_ros(const Eigen::Affine3f & raw_pose) const
  {
    Eigen::Affine3f converted = Eigen::Affine3f::Identity();
    converted.matrix() = raw_fastlio_to_ros_h_ * raw_pose.matrix() * raw_fastlio_to_ros_h_.inverse();
    return converted;
  }

  void publish_keyframe_markers()
  {
    if (!keyframe_marker_pub_ || poses_.empty()) {
      return;
    }
    visualization_msgs::msg::MarkerArray array;
    const auto now = get_clock()->now();
    const std::size_t n = poses_.size();
    array.markers.reserve(n);
    for (std::size_t i = 0; i < n; ++i) {
      const auto ros_pose = historical_pose_to_ros(pose_to_affine(poses_[i]));
      visualization_msgs::msg::Marker marker;
      marker.header.frame_id = map_frame_;
      marker.header.stamp = now;
      marker.ns = "keyframes";
      marker.id = static_cast<int32_t>(i);
      marker.type = visualization_msgs::msg::Marker::SPHERE;
      marker.action = visualization_msgs::msg::Marker::ADD;
      marker.pose.position.x = ros_pose.translation().x();
      marker.pose.position.y = ros_pose.translation().y();
      marker.pose.position.z = ros_pose.translation().z();
      marker.pose.orientation.w = 1.0;
      marker.scale.x = marker.scale.y = marker.scale.z = static_cast<float>(marker_scale_);
      // 按建图时间顺序从蓝渐变到黄；起点绿、终点红，便于看出关键帧采集方向。
      const double t = n > 1 ? static_cast<double>(i) / static_cast<double>(n - 1) : 0.0;
      marker.color.r = static_cast<float>(0.2 + 0.8 * t);
      marker.color.g = static_cast<float>(0.4 + 0.4 * t);
      marker.color.b = static_cast<float>(0.9 * (1.0 - t));
      marker.color.a = 1.0f;
      if (i == 0) {
        marker.color.r = 0.0f; marker.color.g = 1.0f; marker.color.b = 0.0f;
      } else if (i + 1 == n) {
        marker.color.r = 1.0f; marker.color.g = 0.0f; marker.color.b = 0.0f;
      }
      array.markers.push_back(marker);
    }
    keyframe_marker_pub_->publish(array);
  }

  std::string session_dir_;
  std::string poses_file_;
  std::string map_frame_;
  std::string keyframe_marker_topic_;
  double marker_scale_{0.12};
  double marker_publish_period_sec_{2.0};

  std::string source_forward_axis_;
  double source_forward_sign_{-1.0};
  std::string source_left_axis_;
  double source_left_sign_{-1.0};
  std::string source_up_axis_;
  double source_up_sign_{1.0};

  Eigen::Matrix4f raw_fastlio_to_ros_h_{Eigen::Matrix4f::Identity()};
  std::vector<PoseRecord> poses_;

  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr keyframe_marker_pub_;
  rclcpp::TimerBase::SharedPtr keyframe_marker_timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<KeyframeMarkerNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
  } catch (const std::exception & e) {
    RCLCPP_ERROR(rclcpp::get_logger("keyframe_marker_node"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  return 0;
}
