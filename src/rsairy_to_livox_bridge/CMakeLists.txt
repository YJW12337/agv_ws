cmake_minimum_required(VERSION 3.8)
project(rsairy_to_livox_bridge)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(livox_ros_driver2 REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io filters segmentation sample_consensus)
find_package(PkgConfig REQUIRED)
pkg_check_modules(OCTOMAP REQUIRED octomap)

add_executable(rsairy_to_livox_bridge_node src/rsairy_to_livox_bridge_node.cpp)
ament_target_dependencies(rsairy_to_livox_bridge_node
  rclcpp
  sensor_msgs
  std_msgs
  livox_ros_driver2
)

add_executable(pcd_map_processor_node src/pcd_map_processor_node.cpp)
target_include_directories(pcd_map_processor_node PRIVATE ${PCL_INCLUDE_DIRS})
target_link_libraries(pcd_map_processor_node ${PCL_LIBRARIES})
ament_target_dependencies(pcd_map_processor_node
  rclcpp
)

add_executable(pcd2octomap_node src/pcd2octomap_node.cpp)
target_include_directories(pcd2octomap_node PRIVATE ${PCL_INCLUDE_DIRS} ${OCTOMAP_INCLUDE_DIRS})
target_link_directories(pcd2octomap_node PRIVATE ${OCTOMAP_LIBRARY_DIRS})
target_link_libraries(pcd2octomap_node ${PCL_LIBRARIES} ${OCTOMAP_LIBRARIES})
ament_target_dependencies(pcd2octomap_node
  rclcpp
)

install(TARGETS
  rsairy_to_livox_bridge_node
  pcd_map_processor_node
  pcd2octomap_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
