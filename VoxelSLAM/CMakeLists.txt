cmake_minimum_required(VERSION 3.8)
project(voxel_slam)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE "Release")
endif()

# ROS 2 Humble / GTSAM 4.2 build with C++17.
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
find_package(Threads REQUIRED)

# ---- ament / ROS 2 dependencies ----
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(livox_ros_driver2 REQUIRED)
option(VOXELSLAM_ENABLE_LEGACY_LIVOX "Enable SDK1 livox_interfaces subscription" OFF)
if(VOXELSLAM_ENABLE_LEGACY_LIVOX)
  find_package(livox_interfaces REQUIRED)
endif()
find_package(builtin_interfaces REQUIRED)

# ---- third-party ----
find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED)
find_package(GTSAM REQUIRED)

set(ROS_DEPS
  rclcpp
  std_msgs
  sensor_msgs
  geometry_msgs
  nav_msgs
  tf2
  tf2_ros
  pcl_conversions
  builtin_interfaces
  livox_ros_driver2
)
add_executable(voxelslam src/voxelslam.cpp src/BTC.cpp)

target_compile_definitions(voxelslam PRIVATE VOXELSLAM_WITH_LIVOX)
if(VOXELSLAM_ENABLE_LEGACY_LIVOX)
  target_compile_definitions(voxelslam PRIVATE VOXELSLAM_WITH_LEGACY_LIVOX)
  list(APPEND ROS_DEPS livox_interfaces)
endif()

target_include_directories(voxelslam PRIVATE
  ${PCL_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
  ${GTSAM_INCLUDE_DIR}
)

ament_target_dependencies(voxelslam ${ROS_DEPS})

target_link_libraries(voxelslam
  ${PCL_LIBRARIES}
  gtsam
  Eigen3::Eigen
  Threads::Threads
)

option(VOXELSLAM_BUILD_INPUT_TESTS "Build native Livox parser regression checks" OFF)
if(VOXELSLAM_BUILD_INPUT_TESTS)
  enable_testing()
  add_executable(child_support_test tests/test_support.cpp)
  target_include_directories(child_support_test PRIVATE src ${PCL_INCLUDE_DIRS} ${EIGEN3_INCLUDE_DIRS})
  ament_target_dependencies(child_support_test ${ROS_DEPS})
  target_link_libraries(child_support_test ${PCL_LIBRARIES} Eigen3::Eigen Threads::Threads)
  add_test(NAME child_support_test COMMAND child_support_test)
  add_executable(livox_input_test tests/test_livox_input.cpp)
  target_compile_definitions(livox_input_test PRIVATE VOXELSLAM_WITH_LIVOX)
  if(VOXELSLAM_ENABLE_LEGACY_LIVOX)
    target_compile_definitions(livox_input_test PRIVATE VOXELSLAM_WITH_LEGACY_LIVOX)
  endif()
  target_include_directories(livox_input_test PRIVATE src ${PCL_INCLUDE_DIRS} ${EIGEN3_INCLUDE_DIRS})
  ament_target_dependencies(livox_input_test ${ROS_DEPS})
  target_link_libraries(livox_input_test ${PCL_LIBRARIES} Eigen3::Eigen Threads::Threads)
  add_test(NAME livox_input_test COMMAND livox_input_test)
endif()

install(TARGETS voxelslam
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch config rviz_cfg
  DESTINATION share/${PROJECT_NAME})

ament_package()
