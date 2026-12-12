cmake_minimum_required(VERSION 3.15)
project(V4L2ToYuvRos2)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)

add_executable(v4l2_to_yuv_ros2
    src/v4l2_capture.cpp
    src/main.cpp
    include/v4l2_capture.h
)

target_include_directories(v4l2_to_yuv_ros2 PRIVATE include)
target_link_libraries(v4l2_to_yuv_ros2 SysMsg)
ament_target_dependencies(v4l2_to_yuv_ros2 sensor_msgs)
target_compile_options(v4l2_to_yuv_ros2 PRIVATE -Wall -Wextra)
