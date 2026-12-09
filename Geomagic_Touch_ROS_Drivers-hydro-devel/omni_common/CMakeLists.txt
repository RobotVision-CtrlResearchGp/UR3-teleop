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
find_path(OPENHAPTICS_INCLUDE_DIR NAMES HD/hd.h
  HINTS /opt/OpenHaptics/include)
find_library(OPENHAPTICS_HD_LIBRARY NAMES HD
  HINTS /opt/OpenHaptics/lib /opt/OpenHaptics/lib64)
find_library(OPENHAPTICS_HDU_LIBRARY NAMES HDU
  HINTS /opt/OpenHaptics/lib /opt/OpenHaptics/lib64)

if(NOT OPENHAPTICS_INCLUDE_DIR OR NOT OPENHAPTICS_HD_LIBRARY OR NOT OPENHAPTICS_HDU_LIBRARY)
  message(FATAL_ERROR "OpenHaptics HD/HDU SDK missing. Install the vendor SDK before building omni_common.")
endif()

include_directories(${OPENHAPTICS_INCLUDE_DIR})

# Local SDK installation may supply only the ncurses ABI 5 runtime.
find_library(OPENHAPTICS_NCURSES_LIBRARY NAMES ncurses libncurses.so.5
  HINTS "$ENV{OPENHAPTICS_ROOT}/compat/lib/x86_64-linux-gnu"
  REQUIRED)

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
target_link_libraries(omni_state ${OPENHAPTICS_HD_LIBRARY} ${OPENHAPTICS_HDU_LIBRARY} rt ${OPENHAPTICS_NCURSES_LIBRARY} ${BULLET_LIBRARIES})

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

