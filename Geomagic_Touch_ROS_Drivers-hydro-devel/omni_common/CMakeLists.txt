cmake_minimum_required(VERSION 3.8)
project(omni_common)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(omni_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(Bullet REQUIRED)

include_directories(${BULLET_INCLUDE_DIRS})

# Find OpenHaptics
find_path(OPENHAPTICS_INCLUDE_DIR NAMES HD/hd.h HL/hl.h HDU/hdu.h)

if(NOT OPENHAPTICS_INCLUDE_DIR)
  set(OPENHAPTICS_MESSAGE "OPENHAPTICS was not found. If you do not have it you will not be able to use the Phantom Omni.")
  message(STATUS "${OPENHAPTICS_MESSAGE}")
  return()
endif()

include_directories(${OPENHAPTICS_INCLUDE_DIR})

# Build omni_state executable
add_executable(omni_state src/omni_state.cpp)
ament_target_dependencies(omni_state
  rclcpp
  geometry_msgs
  omni_msgs
  sensor_msgs
  std_msgs
  tf2_ros
)
target_link_libraries(omni_state HD HDU rt ncurses ${BULLET_LIBRARIES})

# Install executables
install(TARGETS
  omni_state
  DESTINATION lib/${PROJECT_NAME}
)

# Install launch files
install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()

