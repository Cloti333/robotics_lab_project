cmake_minimum_required(VERSION 3.8)
project(kuka_control)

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

install(TARGETS computed_torque_controller
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin)
install(TARGETS cartesian_planner DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

ament_export_include_directories(include)
ament_export_libraries(computed_torque_controller)
ament_export_dependencies(controller_interface hardware_interface rclcpp_lifecycle realtime_tools)
ament_package()
