cmake_minimum_required(VERSION 3.16)
project(pi_arm_can LANGUAGES CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)

add_library(pi_arm_can SHARED
  src/can_driver.cpp
  src/torque_stream.cpp
  src/protocol.cpp
)
add_library(pi_arm_can::pi_arm_can ALIAS pi_arm_can)
target_include_directories(pi_arm_can
  PUBLIC
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
    "$<INSTALL_INTERFACE:include>"
)
target_compile_options(pi_arm_can PRIVATE -Wall -Wextra -Wpedantic)

add_executable(pi_arm_rom_zero_cli src/rom_zero_cli.cpp)
target_link_libraries(pi_arm_rom_zero_cli PRIVATE pi_arm_can)
target_compile_options(pi_arm_rom_zero_cli PRIVATE -Wall -Wextra -Wpedantic)

install(
  DIRECTORY include/
  DESTINATION include
)
install(
  TARGETS pi_arm_can
  EXPORT export_pi_arm_can
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES DESTINATION include
)
install(
  TARGETS pi_arm_rom_zero_cli
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_gtest(test_pi_arm_can test/test_pi_arm_can.cpp test/test_poll_schedule.cpp)
  if(TARGET test_pi_arm_can)
    target_include_directories(test_pi_arm_can PRIVATE src)
    target_link_libraries(test_pi_arm_can pi_arm_can)
    target_compile_options(test_pi_arm_can PRIVATE -Wall -Wextra -Wpedantic)
  endif()
  ament_add_pytest_test(
    test_vcan_motor_emulator
    test/test_vcan_motor_emulator.py
  )
endif()

ament_export_targets(export_pi_arm_can HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
ament_export_libraries(pi_arm_can)
ament_package()
