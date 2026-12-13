cmake_minimum_required(VERSION 3.8)
project(ur10_dl_circle)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)

# Derin öğrenme ağıyla çember dolaşan node (ağırlıklar include/ur10_dl_circle/ik_weights.hpp'de)
add_executable(ur10_node src/ur10_node.cpp)
target_include_directories(ur10_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_compile_features(ur10_node PUBLIC cxx_std_17)
target_link_libraries(ur10_node Eigen3::Eigen)
ament_target_dependencies(
  ur10_node
  "rclcpp"
  "geometry_msgs"
  "sensor_msgs"
  "trajectory_msgs"
  "visualization_msgs"
)

install(TARGETS ur10_node
  DESTINATION lib/${PROJECT_NAME})

# Ölçüm node'u (Python)
install(PROGRAMS scripts/measure_circle.py
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch urdf
  DESTINATION share/${PROJECT_NAME})

ament_package()
