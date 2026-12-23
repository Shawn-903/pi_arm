cmake_minimum_required(VERSION 3.16)
project(pi_arm_hardware LANGUAGES CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(controller_interface REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(pi_arm_can REQUIRED)
find_package(pi_arm_interfaces REQUIRED)
find_package(pi_arm_transmission REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(yaml_cpp_vendor REQUIRED)
find_package(yaml-cpp REQUIRED)

add_library(pi_arm_hardware SHARED
  src/actuator_coordinates.cpp
  src/description_config.cpp
  src/calibration.cpp
  src/software_zero.cpp
  src/zero_reference.cpp
  src/backend.cpp
  src/mock_backend.cpp
  src/axis_test.cpp
  src/torque.cpp
  src/hardware_state_message.cpp
  src/pi_arm_system.cpp
)
target_include_directories(pi_arm_hardware
  PUBLIC
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
    "$<INSTALL_INTERFACE:include>"
)
ament_target_dependencies(pi_arm_hardware
  hardware_interface
  pi_arm_can
  pi_arm_interfaces
  pi_arm_transmission
  pluginlib
  rclcpp
  rclcpp_lifecycle
  sensor_msgs
)
target_link_libraries(pi_arm_hardware yaml-cpp)
target_compile_options(pi_arm_hardware PRIVATE -Wall -Wextra -Wpedantic)

add_library(pi_arm_effort SHARED src/joint_effort_controller.cpp)
ament_target_dependencies(pi_arm_effort controller_interface pi_arm_interfaces pluginlib realtime_tools rclcpp)
pluginlib_export_plugin_description_file(controller_interface effort_plugin.xml)
install(TARGETS pi_arm_effort LIBRARY DESTINATION lib)

add_executable(pi_arm_hardware_monitor_node src/monitor_node.cpp)
target_link_libraries(pi_arm_hardware_monitor_node pi_arm_hardware)
ament_target_dependencies(pi_arm_hardware_monitor_node
  hardware_interface
  pi_arm_interfaces
  rclcpp
)
target_compile_options(pi_arm_hardware_monitor_node PRIVATE -Wall -Wextra -Wpedantic)

pluginlib_export_plugin_description_file(hardware_interface pi_arm_hardware_plugin.xml)

install(
  DIRECTORY include/
  DESTINATION include
)
install(
  PROGRAMS scripts/pi_arm_calibration_candidate
  DESTINATION lib/${PROJECT_NAME}
)
install(
  DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
)
install(
  TARGETS pi_arm_hardware
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(
  TARGETS pi_arm_hardware_monitor_node
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_joint_prediction test/test_joint_prediction.cpp)
  if(TARGET test_joint_prediction)
    ament_target_dependencies(test_joint_prediction pi_arm_transmission)
    target_link_libraries(test_joint_prediction yaml-cpp)
    target_compile_definitions(test_joint_prediction PRIVATE
      PI_ARM_J2_PROFILE="${CMAKE_CURRENT_SOURCE_DIR}/config/j2_prediction.yaml"
      PI_ARM_TEST_CABLE_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/test/cable_kinematics.yaml")
  endif()
  ament_add_gtest(test_system_configuration test/test_system_configuration.cpp)
  if(TARGET test_system_configuration)
    target_link_libraries(test_system_configuration pi_arm_hardware)
    ament_target_dependencies(test_system_configuration hardware_interface rclcpp)
    target_compile_definitions(test_system_configuration PRIVATE
      PI_ARM_TEST_CABLE_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/test/cable_kinematics.yaml"
    )
    target_compile_options(test_system_configuration PRIVATE -Wall -Wextra -Wpedantic)
  endif()
  add_executable(vcan_lifecycle_probe test/vcan_lifecycle_probe.cpp)
  target_link_libraries(vcan_lifecycle_probe pi_arm_hardware)
  ament_target_dependencies(vcan_lifecycle_probe hardware_interface rclcpp rclcpp_lifecycle)
  ament_add_gtest(test_motion_detector test/test_motion_detector.cpp)
  if(TARGET test_motion_detector)
    target_include_directories(test_motion_detector PRIVATE include)
    target_compile_options(test_motion_detector PRIVATE -Wall -Wextra -Wpedantic)
  endif()
  ament_add_gtest(test_backend test/test_backend.cpp)
  if(TARGET test_backend)
    target_link_libraries(test_backend pi_arm_hardware)
    ament_target_dependencies(test_backend pi_arm_can pi_arm_transmission)
    target_compile_definitions(test_backend PRIVATE
      PI_ARM_TEST_CABLE_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/test/cable_kinematics.yaml"
    )
    target_compile_options(test_backend PRIVATE -Wall -Wextra -Wpedantic)
  endif()
  ament_add_gtest(test_motion_write_gate test/test_motion_write_gate.cpp)
  if(TARGET test_motion_write_gate)
    target_include_directories(test_motion_write_gate PRIVATE include)
    target_compile_options(test_motion_write_gate PRIVATE -Wall -Wextra -Wpedantic)
  endif()
endif()

ament_export_include_directories(include)
ament_export_libraries(pi_arm_hardware)
ament_export_dependencies(
  hardware_interface
  pi_arm_can
  pi_arm_interfaces
  pi_arm_transmission
  pluginlib
  rclcpp
  sensor_msgs
)
ament_package()
