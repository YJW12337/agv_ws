cmake_minimum_required(VERSION 3.8)
project(fastlio_nav2_localization)

if(POLICY CMP0074)
  cmake_policy(SET CMP0074 NEW)
endif()

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(rosidl_default_runtime REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(small_gicp REQUIRED)
find_package(teaserpp REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(positioning_module REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io filters kdtree registration features search)

rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/StartSelected.srv"
  "srv/JoinPaths.srv"
  DEPENDENCIES std_msgs
)

add_executable(pcd_relocalization_node src/pcd_relocalization_node.cpp)
target_include_directories(pcd_relocalization_node PRIVATE ${PCL_INCLUDE_DIRS})
target_link_libraries(pcd_relocalization_node
  ${PCL_LIBRARIES}
  Eigen3::Eigen
  small_gicp::small_gicp
)
ament_target_dependencies(pcd_relocalization_node
  rclcpp
  sensor_msgs
  geometry_msgs
  nav_msgs
  std_msgs
  tf2
  tf2_ros
  pcl_conversions
)

add_executable(initial_submap_localization_node src/pcd_relocalization_node.cpp)
target_compile_definitions(initial_submap_localization_node PRIVATE
  FASTLIO_NAV2_LOCALIZATION_NODE_NAME=\"initial_submap_localization_node\"
  FASTLIO_NAV2_INITIAL_SUBMAP_DEFAULTS
)
target_include_directories(initial_submap_localization_node PRIVATE ${PCL_INCLUDE_DIRS})
target_link_libraries(initial_submap_localization_node
  ${PCL_LIBRARIES}
  Eigen3::Eigen
  small_gicp::small_gicp
)
ament_target_dependencies(initial_submap_localization_node
  rclcpp
  sensor_msgs
  geometry_msgs
  nav_msgs
  std_msgs
  tf2
  tf2_ros
  pcl_conversions
)

add_executable(teaser_feature_relocalization_node src/teaser_feature_relocalization_node.cpp)
target_include_directories(teaser_feature_relocalization_node PRIVATE ${PCL_INCLUDE_DIRS})
target_link_libraries(teaser_feature_relocalization_node
  ${PCL_LIBRARIES}
  Eigen3::Eigen
  small_gicp::small_gicp
  positioning_module::scancontext
  teaserpp::teaser_registration
)
ament_target_dependencies(teaser_feature_relocalization_node
  rclcpp
  sensor_msgs
  geometry_msgs
  nav_msgs
  std_msgs
  visualization_msgs
  tf2
  tf2_ros
  pcl_conversions
)

add_executable(keyframe_marker_node src/keyframe_marker_node.cpp)
target_link_libraries(keyframe_marker_node
  Eigen3::Eigen
)
ament_target_dependencies(keyframe_marker_node
  rclcpp
  visualization_msgs
)

add_executable(fastlio_odom_to_base_node src/fastlio_odom_to_base_node.cpp)
target_link_libraries(fastlio_odom_to_base_node
  Eigen3::Eigen
)
ament_target_dependencies(fastlio_odom_to_base_node
  rclcpp
  sensor_msgs
  geometry_msgs
  nav_msgs
  tf2
  tf2_ros
)

add_executable(local_obstacle_cloud_filter_node src/local_obstacle_cloud_filter_node.cpp)
target_link_libraries(local_obstacle_cloud_filter_node
  Eigen3::Eigen
)
ament_target_dependencies(local_obstacle_cloud_filter_node
  rclcpp
  sensor_msgs
  geometry_msgs
  tf2
  tf2_ros
)

add_executable(cmd_vel_safety_stop_node src/cmd_vel_safety_stop_node.cpp)
target_link_libraries(cmd_vel_safety_stop_node
  Eigen3::Eigen
)
ament_target_dependencies(cmd_vel_safety_stop_node
  rclcpp
  sensor_msgs
  geometry_msgs
  tf2
  tf2_ros
)

add_executable(bevplace_registration_verifier_node src/bevplace_registration_verifier_node.cpp)
target_include_directories(bevplace_registration_verifier_node PRIVATE ${PCL_INCLUDE_DIRS})
target_link_libraries(bevplace_registration_verifier_node
  ${PCL_LIBRARIES}
  Eigen3::Eigen
  small_gicp::small_gicp
)
ament_target_dependencies(bevplace_registration_verifier_node
  rclcpp
  sensor_msgs
  geometry_msgs
  std_msgs
  tf2
  tf2_ros
  pcl_conversions
)

add_executable(raycast_occupancy_grid_node src/raycast_occupancy_grid_node.cpp)
target_include_directories(raycast_occupancy_grid_node PRIVATE ${PCL_INCLUDE_DIRS})
target_link_libraries(raycast_occupancy_grid_node
  ${PCL_LIBRARIES}
  Eigen3::Eigen
)
ament_target_dependencies(raycast_occupancy_grid_node
  rclcpp
  nav_msgs
)

add_executable(path_recorder_node src/path_recorder_node.cpp)
target_link_libraries(path_recorder_node
  Eigen3::Eigen
)
ament_target_dependencies(path_recorder_node
  rclcpp
  nav_msgs
  geometry_msgs
  std_msgs
  std_srvs
  visualization_msgs
  tf2
  tf2_ros
)

add_executable(path_follower_node src/path_follower_node.cpp)
ament_target_dependencies(path_follower_node
  rclcpp
  nav_msgs
  geometry_msgs
  sensor_msgs
  std_msgs
  std_srvs
  tf2
  tf2_ros
)

add_executable(waypoint_docking_node src/waypoint_docking_node.cpp)
ament_target_dependencies(waypoint_docking_node
  rclcpp
  nav_msgs
  geometry_msgs
  std_msgs
  std_srvs
  visualization_msgs
  tf2
  tf2_ros
)
rosidl_target_interfaces(waypoint_docking_node
  ${PROJECT_NAME} "rosidl_typesupport_cpp")

install(TARGETS
  pcd_relocalization_node
  initial_submap_localization_node
  teaser_feature_relocalization_node
  keyframe_marker_node
  fastlio_odom_to_base_node
  local_obstacle_cloud_filter_node
  cmd_vel_safety_stop_node
  bevplace_registration_verifier_node
  raycast_occupancy_grid_node
  path_recorder_node
  path_follower_node
  waypoint_docking_node
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/wait_for_tf_ready_node.py
  scripts/wait_for_nav2_lifecycle_ready_node.py
  scripts/bevplace_relocalization_node.py
  scripts/bevplace_offline_loop.py
  scripts/bevplace_extract_descriptors.py
  scripts/bevplace_prepare_dataset.py
  scripts/bevplace_retrieval_eval.py
  scripts/path_loader.py
  scripts/publish_route_for_rviz.py
  scripts/path_joiner_node.py
  scripts/path_to_dock_points.py
  scripts/map_path_editor.py
  scripts/imu_republish_node.py
  scripts/column_anchor_check_node.py
  scripts/raw_rslidar_to_ros_cloud.py
  scripts/system_memory_watchdog.py
  scripts/rviz2_gl3plus_wrapper.sh
  DESTINATION lib/${PROJECT_NAME}
)

install(FILES
  scripts/RANSAC.py
  scripts/REIN.py
  scripts/kitti_dataset.py
  scripts/main.py
  scripts/nclt_dataset.py
  scripts/requirements.txt
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY scripts/datasets
  DESTINATION lib/${PROJECT_NAME}
  FILES_MATCHING
    PATTERN "*.py"
    PATTERN "*.md"
)

install(DIRECTORY config launch rviz behavior_trees
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
