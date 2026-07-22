cmake_minimum_required(VERSION 3.8)
project(positioning_module)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(Ceres REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core)
find_package(PCL REQUIRED COMPONENTS common filters kdtree)
find_package(TBB REQUIRED)

add_library(positioning_module_scancontext SHARED
  src/Scancontext/Scancontext.cpp
)
add_library(positioning_module::scancontext ALIAS positioning_module_scancontext)

set_target_properties(positioning_module_scancontext
  PROPERTIES EXPORT_NAME scancontext
)
target_compile_features(positioning_module_scancontext PUBLIC cxx_std_17)
target_include_directories(positioning_module_scancontext
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src>
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src/Scancontext>
    $<INSTALL_INTERFACE:include/positioning_module>
    $<INSTALL_INTERFACE:include/positioning_module/Scancontext>
)
target_link_libraries(positioning_module_scancontext
  PUBLIC
    Eigen3::Eigen
    ${PCL_LIBRARIES}
)
target_compile_definitions(positioning_module_scancontext
  PUBLIC
    ${PCL_DEFINITIONS}
)

add_library(positioning_module_btc SHARED
  src/BTC/btc.cpp
  src/BTC/utils.cpp
)
add_library(positioning_module::btc ALIAS positioning_module_btc)

set_target_properties(positioning_module_btc
  PROPERTIES EXPORT_NAME btc
)
target_compile_features(positioning_module_btc PUBLIC cxx_std_17)
target_include_directories(positioning_module_btc
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include/positioning_module>
    $<INSTALL_INTERFACE:include/positioning_module/BTC>
)
target_link_libraries(positioning_module_btc
  PUBLIC
    Ceres::ceres
    Eigen3::Eigen
    ${OpenCV_LIBRARIES}
    ${PCL_LIBRARIES}
    TBB::tbb
)
target_compile_definitions(positioning_module_btc
  PUBLIC
    ${PCL_DEFINITIONS}
)

install(
  TARGETS
    positioning_module_scancontext
    positioning_module_btc
  EXPORT positioning_moduleTargets
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(
  FILES
    include/btc.h
    include/utils.h
  DESTINATION include/positioning_module/BTC
)

install(
  DIRECTORY src/Scancontext/
  DESTINATION include/positioning_module/Scancontext
  FILES_MATCHING
    PATTERN "*.h"
    PATTERN "*.hpp"
)

install(
  FILES README.md
  DESTINATION share/${PROJECT_NAME}
)

ament_export_targets(positioning_moduleTargets HAS_LIBRARY_TARGET)
ament_export_dependencies(Ceres Eigen3 OpenCV PCL TBB)
ament_package()
