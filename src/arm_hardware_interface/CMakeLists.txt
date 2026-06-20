cmake_minimum_required(VERSION 3.8)
project(arm_hardware_interface)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(std_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(pinocchio REQUIRED)
find_package(OpenMP REQUIRED)
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
endif()

# UART Library Path
# CMAKE_CURRENT_SOURCE_DIR = src/arm_hardware_interface
# UART is at workspace_root/UART (两级上层)
get_filename_component(PARENT_DIR ${CMAKE_CURRENT_SOURCE_DIR} DIRECTORY)
get_filename_component(WORKSPACE_ROOT ${PARENT_DIR} DIRECTORY)
set(UART_DIR ${WORKSPACE_ROOT}/UART)

message(STATUS "UART_DIR: ${UART_DIR}")

include_directories(
  include
  include/arm_hardware_interface/mock
)

add_library(arm_hardware_interface SHARED
  src/arm_system_hardware.cpp
  src/arm_hybrid_dm_can_system.cpp
  src/arm_full_dm_can_system.cpp
  src/dm_can_transport.cpp
  src/dm_can_debug_utils.cpp
  src/linux_uart_device.cpp
  ${UART_DIR}/impl/protocol_rx_manager.cpp
  ${UART_DIR}/impl/protocol_tx_manager.cpp
)

target_include_directories(arm_hardware_interface PRIVATE
  ${UART_DIR}
  ${UART_DIR}/impl
  ${UART_DIR}/interface
)

target_link_libraries(arm_hardware_interface
  hardware_interface::hardware_interface
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle
  ${std_msgs_TARGETS}
  pluginlib::pluginlib
  pinocchio::pinocchio
  OpenMP::OpenMP_CXX
)

add_executable(serial_test src/serial_test_node.cpp)
target_include_directories(serial_test PRIVATE
  ${UART_DIR}
  ${UART_DIR}/impl
  ${UART_DIR}/interface
)
target_link_libraries(serial_test
  arm_hardware_interface
  rclcpp::rclcpp
)

add_executable(dm_can_probe src/dm_can_probe.cpp)
target_link_libraries(dm_can_probe
  arm_hardware_interface
)

pluginlib_export_plugin_description_file(hardware_interface arm_hardware_interface.xml)

ament_export_include_directories(include)
ament_export_libraries(arm_hardware_interface)
ament_export_dependencies(hardware_interface rclcpp rclcpp_lifecycle std_msgs pluginlib)

install(
  TARGETS arm_hardware_interface serial_test dm_can_probe
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  FILES arm_hardware_interface.xml
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  ament_add_gtest(joint_coupling_test test/joint_coupling_test.cpp)
  target_include_directories(joint_coupling_test PRIVATE include)
endif()

ament_package()
