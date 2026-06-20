cmake_minimum_required(VERSION 3.8)
project(rcia_engineer_chassis)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)

add_library(chassis_control src/chassis_control.cpp)
target_include_directories(chassis_control PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(chassis_control PUBLIC cxx_std_17)

add_library(dji_can_transport src/dji_can_transport.cpp)
target_include_directories(dji_can_transport PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(dji_can_transport PUBLIC cxx_std_17)

add_executable(vr_chassis_can_node src/vr_chassis_can_node.cpp)
target_compile_features(vr_chassis_can_node PRIVATE cxx_std_17)
target_link_libraries(vr_chassis_can_node chassis_control dji_can_transport)
ament_target_dependencies(vr_chassis_can_node rclcpp sensor_msgs)

install(TARGETS
  chassis_control
  dji_can_transport
  vr_chassis_can_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY include/
  DESTINATION include)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_chassis_control test/test_chassis_control.cpp)
  if(TARGET test_chassis_control)
    target_link_libraries(test_chassis_control chassis_control)
  endif()
endif()

ament_package()
