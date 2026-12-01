cmake_minimum_required(VERSION 3.16)
project(drone_control_cpp CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Tìm các gói thư viện Gazebo Transport và Gazebo Messages
find_package(gz-transport13 REQUIRED)
find_package(gz-msgs10 REQUIRED)

# Thư viện Core Controller (Giao tiếp trực tiếp với Gazebo Sim & QGroundControl)
add_library(drone_lib STATIC
    src/comm/gz_bridge.cpp
    src/comm/mavlink_bridge.cpp
    src/controllers/altitude_controller.cpp
    src/core/vehicle_commander.cpp
    src/utils/data_logger.cpp
    src/sound/drone_sound.cpp
    src/control/waypoint_navigator.cpp
    src/estimation/state_estimator.cpp
)

target_include_directories(drone_lib PUBLIC 
    include 
    third_party
    third_party/mavlink
)
target_link_libraries(drone_lib PUBLIC
    gz-transport13::gz-transport13
    gz-msgs10::gz-msgs10
    pthread
    dl
    m
)
target_compile_options(drone_lib PUBLIC -Wno-address-of-packed-member)

# Hardware-In-The-Loop (HITL) Gateway kết nối ESP32 với Gazebo Sim
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/experiments/06_hitl_esp32_bridge.cpp")
    add_executable(06_hitl_esp32_bridge experiments/06_hitl_esp32_bridge.cpp)
    target_link_libraries(06_hitl_esp32_bridge PRIVATE drone_lib)
endif()

# Đội hình phân tán 4 Drone (Distributed Formation + HITL)
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/experiments/07_hitl_formation_bridge.cpp")
    add_executable(07_hitl_formation_bridge experiments/07_hitl_formation_bridge.cpp)
    target_link_libraries(07_hitl_formation_bridge PRIVATE drone_lib)
endif()

# Light Show 50 Drone (Kim cương / Ngôi sao / Con rồng 3D + HITL)
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/experiments/08_hitl_swarm50_bridge.cpp")
    add_executable(08_hitl_swarm50_bridge experiments/08_hitl_swarm50_bridge.cpp)
    target_link_libraries(08_hitl_swarm50_bridge PRIVATE drone_lib)
endif()
