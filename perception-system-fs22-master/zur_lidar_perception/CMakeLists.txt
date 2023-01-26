cmake_minimum_required(VERSION 3.5)
project(zur_lidar_perception)

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(PCL 1.8 REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(velodyne_pointcloud REQUIRED)
find_package(geometry_msgs REQUIRED)
include_directories(${PCL_INCLUDE_DIRS})

add_executable(lidar_perception_node src/lidar_perception_node.cpp src/ConeFinder.cpp src/ConeFinder.h src/SystemConfiguration.h src/Cone.cpp src/Cone.h src/BeamSegmentation.cpp src/BeamSegmentation.h)
target_include_directories(lidar_perception_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

ament_target_dependencies(lidar_perception_node rclcpp sensor_msgs velodyne_pointcloud pcl_conversions geometry_msgs)
target_link_libraries(lidar_perception_node ${PCL_LIBRARIES})

install(TARGETS lidar_perception_node
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # uncomment the line when a copyright and license is not present in all source files
  #set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # uncomment the line when this package is not in a git repo
  #set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
