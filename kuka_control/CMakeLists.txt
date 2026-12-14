cmake_minimum_required(VERSION 3.8)
project(kuka_control)

# Optimized unless asked otherwise: the controller runs at every physics step, and Eigen and KDL
# without optimization are many times slower
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "" FORCE)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(orocos_kdl_vendor REQUIRED)
find_package(orocos_kdl REQUIRED)
find_package(kdl_parser REQUIRED)
find_package(urdf REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(controller_interface REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(control_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rosgraph_msgs REQUIRED)
find_package(ignition-transport11 REQUIRED)
find_package(kuka_interfaces REQUIRED)

# Shared KDL model helpers
add_library(kuka_kdl_model STATIC src/kdl_model.cpp)
set_target_properties(kuka_kdl_model PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(kuka_kdl_model PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  ${EIGEN3_INCLUDE_DIR})
ament_target_dependencies(kuka_kdl_model kdl_parser urdf)
target_link_libraries(kuka_kdl_model orocos-kdl)

# Computed-torque controller plugin
add_library(computed_torque_controller SHARED src/computed_torque_controller.cpp)
target_include_directories(computed_torque_controller PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(computed_torque_controller kuka_kdl_model)
ament_target_dependencies(computed_torque_controller
  rclcpp rclcpp_lifecycle controller_interface hardware_interface pluginlib
  realtime_tools control_msgs trajectory_msgs std_msgs)
pluginlib_export_plugin_description_file(controller_interface computed_torque_controller.xml)

# Cartesian planner (action server)
add_executable(cartesian_planner src/cartesian_planner.cpp)
target_link_libraries(cartesian_planner kuka_kdl_model)
ament_target_dependencies(cartesian_planner
  rclcpp rclcpp_action trajectory_msgs sensor_msgs geometry_msgs nav_msgs kuka_interfaces)

# /clock at a lower rate for the ROS nodes
add_executable(clock_throttle src/clock_throttle.cpp)
ament_target_dependencies(clock_throttle rclcpp rosgraph_msgs)

# Cameras and lidar at a lower rate while nobody needs them
add_executable(sensor_throttle src/sensor_throttle.cpp)
ament_target_dependencies(sensor_throttle rclcpp std_msgs)
target_link_libraries(sensor_throttle ignition-transport11::core)

install(TARGETS computed_torque_controller
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin)
install(TARGETS cartesian_planner clock_throttle sensor_throttle DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

ament_export_include_directories(include)
ament_export_libraries(computed_torque_controller)
ament_export_dependencies(controller_interface hardware_interface rclcpp_lifecycle realtime_tools)
ament_package()
