cmake_minimum_required(VERSION 3.15)
project(aruco_teleop)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# ---- ROS2 依赖 ----
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)

# ---- 原有依赖 ----
find_package(realsense2 REQUIRED)
find_package(OpenCV REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(nlohmann_json REQUIRED)

# ---- Foxglove WebSocket (通过 FetchContent 获取, 手动编译) ----
include(FetchContent)
FetchContent_Declare(
    foxglove_websocket
    GIT_REPOSITORY https://github.com/foxglove/ws-protocol.git
    GIT_TAG main
    CONFIGURE_COMMAND ""
    BUILD_COMMAND ""
)
FetchContent_Populate(foxglove_websocket)

# 手动创建 foxglove_websocket 目标 (避免与系统 websocketpp 冲突)
set(FOXGLOVE_SRC_DIR ${foxglove_websocket_SOURCE_DIR}/cpp/foxglove-websocket)
add_library(foxglove_ws
    ${FOXGLOVE_SRC_DIR}/src/base64.cpp
    ${FOXGLOVE_SRC_DIR}/src/parameter.cpp
    ${FOXGLOVE_SRC_DIR}/src/serialization.cpp
    ${FOXGLOVE_SRC_DIR}/src/server_factory.cpp
)
target_include_directories(foxglove_ws PUBLIC
    ${FOXGLOVE_SRC_DIR}/include
)
target_link_libraries(foxglove_ws
    nlohmann_json::nlohmann_json
    ssl
    crypto
)
# websocketpp 头文件
find_path(WEBSOCKETPP_INCLUDE_DIR websocketpp/server.hpp)
target_include_directories(foxglove_ws SYSTEM PUBLIC ${WEBSOCKETPP_INCLUDE_DIR})
target_compile_definitions(foxglove_ws PUBLIC ASIO_STANDALONE)

# ---- 主程序 (ROS2 Node) ----
add_executable(aruco_teleop_node src/main.cpp)

target_include_directories(aruco_teleop_node PRIVATE
    ${OpenCV_INCLUDE_DIRS}
    ${EIGEN3_INCLUDE_DIR}
)

target_link_libraries(aruco_teleop_node
    ${realsense2_LIBRARY}
    ${OpenCV_LIBS}
    Eigen3::Eigen
    foxglove_ws
    pthread
    z
)

ament_target_dependencies(aruco_teleop_node
    rclcpp
    geometry_msgs
    std_msgs
)

# 字典诊断工具
add_executable(dict_scanner src/dict_scanner.cpp)
target_link_libraries(dict_scanner
    ${realsense2_LIBRARY}
    ${OpenCV_LIBS}
)

# ---- Install ----
install(TARGETS aruco_teleop_node dict_scanner
    DESTINATION lib/${PROJECT_NAME}
)

ament_package()