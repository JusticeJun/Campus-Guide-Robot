cmake_minimum_required(VERSION 3.8)
project(rover_camera)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgcodecs)

add_library(compressed_preview SHARED src/compressed_preview.cpp)
target_compile_features(compressed_preview PUBLIC cxx_std_17)
target_compile_options(compressed_preview PRIVATE -Wall -Wextra -Wpedantic)
ament_target_dependencies(compressed_preview
  rclcpp rclcpp_components rcl_interfaces sensor_msgs cv_bridge)
target_include_directories(compressed_preview PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(compressed_preview ${OpenCV_LIBS})

rclcpp_components_register_node(compressed_preview
  PLUGIN "rover_camera::CompressedPreview"
  EXECUTABLE camera_preview
  EXECUTOR MultiThreadedExecutor)

install(TARGETS compressed_preview
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

ament_package()
