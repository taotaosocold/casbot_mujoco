cmake_minimum_required(VERSION 3.16)
project(casbot_mujoco)

if (CMAKE_BUILD_TYPE MATCHES "Debug")
  message("Debug mode")
  set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -std=c++17 -g -O0 -fPIC")
else()
  message("Release mode")
  set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -std=c++17 -O3 -DNDEBUG -fPIC")
endif()

# MuJoCo 3.4.0 paths
set(MUJOCO_ROOT "${PROJECT_SOURCE_DIR}/simulate/mujoco")

include_directories(
  ${MUJOCO_ROOT}/include
  ${MUJOCO_ROOT}/simulate
  ${PROJECT_SOURCE_DIR}/simulate/src
)
link_directories(${MUJOCO_ROOT}/lib)

# ROS2 Humble
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)

# Build local x86_64 crb_ros_msg (from hl_motion IDL, ARM libs can't link on x86)
add_subdirectory(crb_ros_msg)

# System dependencies
find_package(Boost REQUIRED COMPONENTS program_options)
find_package(yaml-cpp REQUIRED)

# glfw3 — use system package
find_package(PkgConfig)
pkg_check_modules(GLFW REQUIRED glfw3)

# MuJoCo simulate sources — compiled into a shared library for symbol isolation
file(GLOB MUJOCO_SIM_SRC
  ${MUJOCO_ROOT}/simulate/glfw_*.cc
  ${MUJOCO_ROOT}/simulate/platform_*.cc
  ${MUJOCO_ROOT}/simulate/simulate.cc
)

add_library(mujoco_sim SHARED ${MUJOCO_SIM_SRC})
target_include_directories(mujoco_sim PRIVATE
  ${MUJOCO_ROOT}/include
  ${MUJOCO_ROOT}/simulate
)
target_link_libraries(mujoco_sim PRIVATE mujoco ${GLFW_LIBRARIES})

# ---- Simulator binary (physics + render, NO ROS2) ----
file(GLOB SIM_SRC
  ${PROJECT_SOURCE_DIR}/simulate/src/joystick/joystick.cc
  ${PROJECT_SOURCE_DIR}/simulate/src/lodepng.cpp
  ${PROJECT_SOURCE_DIR}/simulate/src/main.cc
)

add_executable(casbot_mujoco ${SIM_SRC})
target_include_directories(casbot_mujoco PRIVATE ${PROJECT_SOURCE_DIR}/simulate/src)
target_link_libraries(casbot_mujoco
  mujoco_sim
  mujoco
  ${GLFW_LIBRARIES}
  yaml-cpp
  Boost::program_options
  pthread
)

# ---- ROS2 Bridge binary (separate process, no mujoco simulate sources) ----
add_executable(casbot_bridge
  ${PROJECT_SOURCE_DIR}/simulate/src/standalone_bridge.cpp
  ${PROJECT_SOURCE_DIR}/simulate/src/joystick/joystick.cc
)
target_include_directories(casbot_bridge PRIVATE
  ${PROJECT_SOURCE_DIR}/simulate/src
  ${MUJOCO_ROOT}/include
)
ament_target_dependencies(casbot_bridge
  rclcpp
  sensor_msgs
  geometry_msgs
  std_msgs
)
target_link_libraries(casbot_bridge
  crb_ros_msg__rosidl_typesupport_cpp
  mujoco
  pthread
)

# Copy config.yaml to build directory
configure_file(
  ${PROJECT_SOURCE_DIR}/simulate/config.yaml
  ${CMAKE_BINARY_DIR}/config.yaml
  COPYONLY
)

# Fix RPATH for both binaries
add_custom_command(TARGET casbot_mujoco POST_BUILD
    COMMAND patchelf --set-rpath
    "${CMAKE_BINARY_DIR}:${MUJOCO_ROOT}/lib:/usr/lib/x86_64-linux-gnu"
    $<TARGET_FILE:casbot_mujoco>
    COMMENT "Fixing RPATH for casbot_mujoco"
)

add_custom_command(TARGET casbot_bridge POST_BUILD
    COMMAND patchelf --force-rpath --set-rpath
    "${MUJOCO_ROOT}/lib:/opt/ros/humble/lib:${CMAKE_BINARY_DIR}/crb_ros_msg:/usr/lib/x86_64-linux-gnu"
    $<TARGET_FILE:casbot_bridge>
    COMMENT "Fixing RPATH for casbot_bridge"
)

ament_package()
