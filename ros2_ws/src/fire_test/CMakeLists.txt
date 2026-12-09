cmake_minimum_required(VERSION 3.8)
project(fire_test)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(robomini_interfaces REQUIRED)

add_executable(continuous_fire_node src/continuous_fire_node.cpp)
target_compile_features(continuous_fire_node PUBLIC cxx_std_17)
ament_target_dependencies(
  continuous_fire_node
  rclcpp
  robomini_interfaces
)

install(
  TARGETS continuous_fire_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
