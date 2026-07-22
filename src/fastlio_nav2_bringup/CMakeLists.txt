cmake_minimum_required(VERSION 3.8)
project(fastlio_nav2_bringup)

find_package(ament_cmake REQUIRED)

# 本包只负责启动编排和参数安装，不编译业务节点。
install(PROGRAMS
  scripts/nav2_diagnostics_logger_node.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY behavior_trees config launch rviz
  DESTINATION share/${PROJECT_NAME}
)

install(FILES README.md
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
