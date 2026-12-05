cmake_minimum_required(VERSION 3.16)
project(robot_supervised_control)

if(CMAKE_CXX_COMPILER_ID MATCHES "(GNU|Clang)")
  add_compile_options(-Wall -Wextra -Wpedantic -Werror)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(control_msgs REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(controller_interface REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(ruckig REQUIRED)
find_package(pluginlib REQUIRED)
find_package(realtime_tools REQUIRED)

find_path(SNAP7_INCLUDE_DIR snap7.h REQUIRED)
find_library(SNAP7_LIBRARY NAMES snap7 REQUIRED)
add_library(snap7_external UNKNOWN IMPORTED)
set_target_properties(snap7_external PROPERTIES
  IMPORTED_LOCATION "${SNAP7_LIBRARY}"
  INTERFACE_INCLUDE_DIRECTORIES "${SNAP7_INCLUDE_DIR}")

add_library(robot_supervised_control SHARED
  src/supervisor_protocol.cpp
  src/plc_bridge.cpp
  src/rt_executor.cpp
  src/robot_supervisor_system.cpp
  src/robot_cartesian_rt_controller.cpp
)
target_include_directories(robot_supervised_control PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${EIGEN3_INCLUDE_DIRS})
target_link_libraries(robot_supervised_control PUBLIC
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle
  hardware_interface::hardware_interface
  controller_interface::controller_interface
  ${geometry_msgs_TARGETS}
  ruckig::ruckig
  pluginlib::pluginlib
  realtime_tools::realtime_tools
  snap7_external
  pthread)

pluginlib_export_plugin_description_file(hardware_interface plugin_description.xml)
pluginlib_export_plugin_description_file(controller_interface plugin_description.xml)

install(DIRECTORY include/ DESTINATION include)

add_executable(send_wcs_goal src/send_wcs_goal.cpp)
target_include_directories(send_wcs_goal PUBLIC include ${EIGEN3_INCLUDE_DIRS})
ament_target_dependencies(send_wcs_goal rclcpp rclcpp_action sensor_msgs control_msgs)
install(TARGETS send_wcs_goal DESTINATION lib/${PROJECT_NAME})

install(TARGETS robot_supervised_control
  EXPORT export_robot_supervised_control
  LIBRARY DESTINATION lib ARCHIVE DESTINATION lib RUNTIME DESTINATION bin)
install(FILES plugin_description.xml DESTINATION share/${PROJECT_NAME})
install(DIRECTORY config plc launch DESTINATION share/${PROJECT_NAME})
ament_export_targets(export_robot_supervised_control HAS_LIBRARY_TARGET)
ament_export_dependencies(rclcpp rclcpp_lifecycle hardware_interface pluginlib realtime_tools)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_supervisor_protocol test/test_supervisor_protocol.cpp src/supervisor_protocol.cpp)
  target_include_directories(test_supervisor_protocol PUBLIC include)

  ament_add_gtest(test_rt_executor test/test_rt_executor.cpp)
  target_include_directories(test_rt_executor PUBLIC include)
  target_link_libraries(test_rt_executor robot_supervised_control)

  ament_add_gtest(test_robot_kinematics test/test_robot_kinematics.cpp)
  target_include_directories(test_robot_kinematics PUBLIC include ${EIGEN3_INCLUDE_DIRS})

  ament_add_gtest(test_cartesian_controller test/test_cartesian_controller.cpp src/robot_cartesian_rt_controller.cpp)
  target_include_directories(test_cartesian_controller PUBLIC include ${EIGEN3_INCLUDE_DIRS})
  target_link_libraries(test_cartesian_controller
    rclcpp::rclcpp
    rclcpp_lifecycle::rclcpp_lifecycle
    hardware_interface::hardware_interface
    controller_interface::controller_interface
    ${geometry_msgs_TARGETS}
    pluginlib::pluginlib
    realtime_tools::realtime_tools
    ruckig::ruckig)

  ament_add_gtest(test_robot_supervisor_system
    test/test_robot_supervisor_system.cpp
    TIMEOUT 180)
  target_include_directories(test_robot_supervisor_system PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/test)
  target_link_libraries(test_robot_supervisor_system robot_supervised_control)
  ament_target_dependencies(test_robot_supervisor_system
    hardware_interface rclcpp rclcpp_lifecycle)
endif()

ament_package()
