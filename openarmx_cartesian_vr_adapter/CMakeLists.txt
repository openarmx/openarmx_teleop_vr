cmake_minimum_required(VERSION 3.16)
project(openarmx_cartesian_vr_adapter)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(trajectory_msgs REQUIRED)

add_executable(cartesian_vr_adapter src/node.cpp)
target_compile_options(cartesian_vr_adapter PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(cartesian_vr_adapter Eigen3::Eigen)
ament_target_dependencies(cartesian_vr_adapter
  geometry_msgs rclcpp std_msgs tf2_ros trajectory_msgs)

add_executable(vr_cartesian_rt_mapper src/vr_cartesian_rt_mapper.cpp)
target_compile_options(vr_cartesian_rt_mapper PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(vr_cartesian_rt_mapper Eigen3::Eigen)
ament_target_dependencies(vr_cartesian_rt_mapper
  geometry_msgs rclcpp std_msgs)

install(TARGETS cartesian_vr_adapter vr_cartesian_rt_mapper
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME})

ament_package()
