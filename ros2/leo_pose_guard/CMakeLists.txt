cmake_minimum_required(VERSION 3.14)
project(leo_pose_guard)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)

add_executable(pose_guard src/node.cpp)
target_compile_features(pose_guard PRIVATE cxx_std_17)
ament_target_dependencies(pose_guard geometry_msgs rclcpp std_msgs)
install(TARGETS pose_guard DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_guard test/test_guard.cpp)
  target_compile_features(test_guard PRIVATE cxx_std_17)
  target_include_directories(test_guard PRIVATE src)
  ament_target_dependencies(test_guard geometry_msgs)
endif()

ament_package()
