cmake_minimum_required(VERSION 3.8)
project(target_tracker)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(robomini_interfaces REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(jsoncpp REQUIRED)

add_executable(tracker_node src/tracker_node.cpp)
target_compile_features(tracker_node PUBLIC cxx_std_17)
target_link_libraries(tracker_node Eigen3::Eigen JsonCpp::JsonCpp)
ament_target_dependencies(
  tracker_node
  rclcpp
  sensor_msgs
  std_msgs
  robomini_interfaces
)

install(TARGETS tracker_node DESTINATION lib/${PROJECT_NAME})

ament_package()
