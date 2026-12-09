cmake_minimum_required(VERSION 3.8)
project(robomini_sim)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(robomini_interfaces REQUIRED)
find_package(jsoncpp REQUIRED)

add_library(robomini_sim_core
  src/json_codec.cpp
  src/rune_state_machine.cpp
)
target_compile_features(robomini_sim_core PUBLIC cxx_std_17)
target_include_directories(robomini_sim_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(robomini_sim_core JsonCpp::JsonCpp)
ament_target_dependencies(
  robomini_sim_core
  builtin_interfaces
  robomini_interfaces
)

add_executable(rune_referee src/rune_referee.cpp)
target_compile_features(rune_referee PUBLIC cxx_std_17)
target_link_libraries(rune_referee robomini_sim_core)
ament_target_dependencies(
  rune_referee
  rclcpp
  std_msgs
  std_srvs
  builtin_interfaces
  sensor_msgs
  robomini_interfaces
)

add_executable(launcher_node src/launcher_node.cpp)
target_compile_features(launcher_node PUBLIC cxx_std_17)
target_link_libraries(launcher_node robomini_sim_core)
ament_target_dependencies(
  launcher_node
  rclcpp
  std_msgs
  sensor_msgs
  robomini_interfaces
)

install(
  TARGETS rune_referee launcher_node
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
ament_export_include_directories(include)
ament_export_libraries(robomini_sim_core)

ament_package()
