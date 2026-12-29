cmake_minimum_required(VERSION 3.8)
project(swerve_robot_controller)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

include_directories(include)
include_directories(${EIGEN3_INCLUDE_DIR})

add_executable(swerve_controller src/swerve_controller.cpp)
ament_target_dependencies(swerve_controller rclcpp geometry_msgs std_msgs ${Eigen_LIBRARIES} tf2 tf2_ros tf2_geometry_msgs nav_msgs sensor_msgs)

install(
  DIRECTORY include
  DESTINATION include
)

install(TARGETS
  swerve_controller
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()