cmake_minimum_required(VERSION 3.8)
project(fastlio_loop_backend)

if(POLICY CMP0074)
  cmake_policy(SET CMP0074 NEW)
endif()

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(livox_ros_driver2 REQUIRED)
find_package(fast_gicp REQUIRED)
find_package(small_gicp REQUIRED)
find_package(GTSAM REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(positioning_module REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io filters kdtree registration segmentation)

set(msg_files
  "msg/Keyframe.msg"
  "msg/LoopCandidate.msg"
)

rosidl_generate_interfaces(${PROJECT_NAME}
  ${msg_files}
  DEPENDENCIES std_msgs sensor_msgs geometry_msgs
)
ament_export_dependencies(rosidl_default_runtime)

add_library(pose_graph_common STATIC src/pose_graph_common.cpp)
target_include_directories(pose_graph_common PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${GTSAM_INCLUDE_DIR}
)
target_link_libraries(pose_graph_common PUBLIC gtsam Eigen3::Eigen)

add_executable(keyframe_saver_node src/keyframe_saver_node.cpp)
target_include_directories(keyframe_saver_node PRIVATE ${PCL_INCLUDE_DIRS})
target_link_libraries(keyframe_saver_node ${PCL_LIBRARIES} Eigen3::Eigen)
ament_target_dependencies(keyframe_saver_node
  rclcpp
  std_msgs
  geometry_msgs
  nav_msgs
  sensor_msgs
  pcl_conversions
)

add_executable(fastlio_runtime_logger_node src/fastlio_runtime_logger_node.cpp)
ament_target_dependencies(fastlio_runtime_logger_node
  rclcpp
  nav_msgs
  sensor_msgs
  std_msgs
  livox_ros_driver2
)

add_executable(offline_keyframe_replayer_node src/offline_keyframe_replayer_node.cpp)
target_include_directories(offline_keyframe_replayer_node PRIVATE ${PCL_INCLUDE_DIRS})
target_link_libraries(offline_keyframe_replayer_node ${PCL_LIBRARIES} Eigen3::Eigen)
ament_target_dependencies(offline_keyframe_replayer_node
  rclcpp
  std_msgs
  geometry_msgs
  nav_msgs
  sensor_msgs
  pcl_conversions
)

add_executable(map_rebuilder_node src/map_rebuilder_node.cpp)
target_include_directories(map_rebuilder_node PRIVATE ${PCL_INCLUDE_DIRS})
target_link_libraries(map_rebuilder_node ${PCL_LIBRARIES} Eigen3::Eigen)
ament_target_dependencies(map_rebuilder_node
  rclcpp
)

add_executable(dynamic_map_cleaner_node src/dynamic_map_cleaner_node.cpp)
target_include_directories(dynamic_map_cleaner_node PRIVATE ${PCL_INCLUDE_DIRS})
target_link_libraries(dynamic_map_cleaner_node ${PCL_LIBRARIES} Eigen3::Eigen)
ament_target_dependencies(dynamic_map_cleaner_node
  rclcpp
)

add_executable(elevation_map_builder_node src/elevation_map_builder_node.cpp)
target_include_directories(elevation_map_builder_node PRIVATE ${PCL_INCLUDE_DIRS})
target_link_libraries(elevation_map_builder_node ${PCL_LIBRARIES} Eigen3::Eigen)
ament_target_dependencies(elevation_map_builder_node
  rclcpp
)

add_executable(scan_context_node src/scan_context_node.cpp)
target_include_directories(scan_context_node PRIVATE ${PCL_INCLUDE_DIRS})
target_link_libraries(scan_context_node
  ${PCL_LIBRARIES}
  Eigen3::Eigen
  positioning_module::scancontext
)
ament_target_dependencies(scan_context_node
  rclcpp
  sensor_msgs
  pcl_conversions
)

add_executable(btc_loop_detector_node src/btc_loop_detector_node.cpp)
target_include_directories(btc_loop_detector_node PRIVATE ${PCL_INCLUDE_DIRS})
target_link_libraries(btc_loop_detector_node
  ${PCL_LIBRARIES}
  Eigen3::Eigen
  positioning_module::btc
)

ament_target_dependencies(btc_loop_detector_node
  rclcpp
  geometry_msgs
  sensor_msgs
  visualization_msgs
  pcl_conversions
)

add_executable(loop_geometric_verifier_node src/loop_geometric_verifier_node.cpp)
target_include_directories(loop_geometric_verifier_node PRIVATE ${PCL_INCLUDE_DIRS})
target_link_libraries(loop_geometric_verifier_node ${PCL_LIBRARIES} Eigen3::Eigen small_gicp::small_gicp)
ament_target_dependencies(loop_geometric_verifier_node
  rclcpp
  geometry_msgs
  fast_gicp
)

add_executable(loop_candidate_fusion_node src/loop_candidate_fusion_node.cpp)
ament_target_dependencies(loop_candidate_fusion_node
  rclcpp
  geometry_msgs
)

add_executable(online_loop_backend_node src/loop_geometric_verifier_node.cpp)
target_compile_definitions(online_loop_backend_node PRIVATE FASTLIO_LOOP_BACKEND_ONLINE_DEFAULT=1)
target_include_directories(online_loop_backend_node PRIVATE ${PCL_INCLUDE_DIRS})
target_link_libraries(online_loop_backend_node ${PCL_LIBRARIES} Eigen3::Eigen small_gicp::small_gicp)
ament_target_dependencies(online_loop_backend_node
  rclcpp
  geometry_msgs
  fast_gicp
)

add_executable(pose_graph_optimizer_offline_node src/pose_graph_optimizer_offline_node.cpp)
target_link_libraries(pose_graph_optimizer_offline_node pose_graph_common gtsam Eigen3::Eigen)
ament_target_dependencies(pose_graph_optimizer_offline_node
  rclcpp
)

add_executable(isam2_optimizer_online_node src/isam2_optimizer_online_node.cpp)
target_link_libraries(isam2_optimizer_online_node pose_graph_common gtsam Eigen3::Eigen)
ament_target_dependencies(isam2_optimizer_online_node
  rclcpp
)

rosidl_get_typesupport_target(cpp_typesupport_target
  ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(keyframe_saver_node "${cpp_typesupport_target}")
target_link_libraries(offline_keyframe_replayer_node "${cpp_typesupport_target}")
target_link_libraries(scan_context_node "${cpp_typesupport_target}")
target_link_libraries(btc_loop_detector_node "${cpp_typesupport_target}")
target_link_libraries(loop_geometric_verifier_node "${cpp_typesupport_target}")
target_link_libraries(loop_candidate_fusion_node "${cpp_typesupport_target}")
target_link_libraries(online_loop_backend_node "${cpp_typesupport_target}")

install(TARGETS
  keyframe_saver_node
  fastlio_runtime_logger_node
  offline_keyframe_replayer_node
  map_rebuilder_node
  dynamic_map_cleaner_node
  elevation_map_builder_node
  scan_context_node
  btc_loop_detector_node
  loop_geometric_verifier_node
  loop_candidate_fusion_node
  online_loop_backend_node
  pose_graph_optimizer_offline_node
  isam2_optimizer_online_node
  DESTINATION lib/${PROJECT_NAME}
)

install(TARGETS pose_graph_common
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/
  DESTINATION include
)

install(PROGRAMS
  scripts/level_session_map.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

ament_export_include_directories(include)
ament_export_libraries(pose_graph_common)
ament_package()
