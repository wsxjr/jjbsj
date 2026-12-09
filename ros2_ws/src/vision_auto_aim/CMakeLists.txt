cmake_minimum_required(VERSION 3.8)
project(vision_auto_aim)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(robomini_interfaces REQUIRED)
find_package(OpenCV REQUIRED)

add_executable(camera_view_node src/camera_view_node.cpp)
target_compile_features(camera_view_node PUBLIC cxx_std_17)
ament_target_dependencies(
  camera_view_node
  rclcpp
  sensor_msgs
  std_msgs
  cv_bridge
  robomini_interfaces
)
target_include_directories(camera_view_node SYSTEM PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(camera_view_node ${OpenCV_LIBS})

install(TARGETS camera_view_node DESTINATION lib/${PROJECT_NAME})

ament_package()
