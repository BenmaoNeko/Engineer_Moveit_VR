cmake_minimum_required(VERSION 3.8)
project(arm_script)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclpy REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(control_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(moveit_ros_move_group REQUIRED)
find_package(moveit_servo REQUIRED)
find_package(joy REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(Eigen3 REQUIRED)

# ---------------------------------------------------------------------------
# vr_redundant_ik：纯 Eigen 求解器小库，被 vr_servo_node 和 gtest 同时引用
# ---------------------------------------------------------------------------
add_library(vr_redundant_ik STATIC src/vr_redundant_ik.cpp)
target_include_directories(vr_redundant_ik PUBLIC include)
target_link_libraries(vr_redundant_ik PUBLIC Eigen3::Eigen)
# 位置无关代码，方便将来可能的动态链接重用
set_target_properties(vr_redundant_ik PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_executable(joy_servo_node src/joy_servo_node.cpp)
ament_target_dependencies(joy_servo_node rclcpp sensor_msgs geometry_msgs control_msgs std_msgs trajectory_msgs std_srvs moveit_servo moveit_msgs moveit_ros_planning_interface)
add_executable(joy_servo_node_v2 src/joy_servo_node_v2.cpp)
ament_target_dependencies(joy_servo_node_v2 rclcpp sensor_msgs geometry_msgs control_msgs std_msgs trajectory_msgs std_srvs moveit_servo moveit_msgs moveit_ros_planning_interface)
add_executable(aruco_servo_bridge src/aruco_servo_bridge.cpp)
ament_target_dependencies(aruco_servo_bridge rclcpp sensor_msgs geometry_msgs std_msgs trajectory_msgs moveit_servo moveit_msgs moveit_ros_planning_interface)
add_executable(vr_servo_node src/vr_servo_node.cpp)
ament_target_dependencies(vr_servo_node rclcpp sensor_msgs geometry_msgs control_msgs std_msgs trajectory_msgs std_srvs moveit_servo moveit_msgs moveit_ros_planning_interface)
target_include_directories(vr_servo_node PRIVATE include)
target_link_libraries(vr_servo_node Eigen3::Eigen vr_redundant_ik)

# Install python scripts
install(PROGRAMS
  scripts/joy_servo_control.py
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/vr_motion_logger.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME vr_motion_logger
)

install(PROGRAMS
  scripts/vr_motion_summarize.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME vr_motion_summarize
)

install(PROGRAMS
  scripts/vr_operability_capture.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME vr_operability_capture
)

install(PROGRAMS
  scripts/fake_vr_publisher.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME fake_vr_publisher
)

install(PROGRAMS
  scripts/joint_monitor.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME joint_monitor
)

install(PROGRAMS
  scripts/run_vr_redundancy_experiment.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME run_vr_redundancy_experiment
)

# Install launch files
install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

install(TARGETS joy_servo_node joy_servo_node_v2 aruco_servo_bridge vr_servo_node
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_vr_pose_follow_math test/test_vr_pose_follow_math.cpp)
  target_include_directories(test_vr_pose_follow_math PRIVATE include)
  target_link_libraries(test_vr_pose_follow_math Eigen3::Eigen)

  ament_add_gtest(test_vr_redundant_ik test/test_vr_redundant_ik.cpp)
  target_link_libraries(test_vr_redundant_ik vr_redundant_ik)

  ament_add_gtest(test_vr_joint_trajectory_smoothing test/test_vr_joint_trajectory_smoothing.cpp)
  target_include_directories(test_vr_joint_trajectory_smoothing PRIVATE include)
  target_link_libraries(test_vr_joint_trajectory_smoothing vr_redundant_ik)

  ament_add_gtest(test_vr_servo_status_policy test/test_vr_servo_status_policy.cpp)
  target_include_directories(test_vr_servo_status_policy PRIVATE include)
endif()

ament_package()
