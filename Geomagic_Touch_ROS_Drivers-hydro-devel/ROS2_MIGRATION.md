# ROS2 Humble Migration Guide

This repository has been successfully ported to **ROS2 Humble**. This document describes the changes made and how to build and use the ROS2 version.

## What Was Changed

### Package Structure
All three packages have been migrated:
- `omni_msgs` - Message definitions (ROS2 format)
- `omni_description` - Robot description files
- `omni_common` - Main driver node

### Key Changes from ROS1

1. **Build System**
   - Migrated from `catkin` to `ament_cmake`
   - Updated `package.xml` to format 3
   - Modernized `CMakeLists.txt` files

2. **Message Generation**
   - Changed from `message_generation`/`message_runtime` to `rosidl_default_generators`/`rosidl_default_runtime`

3. **C++ Code (omni_state.cpp)**
   - Changed `ros/ros.h` to `rclcpp/rclcpp.hpp`
   - Converted to ROS2 node class inheriting from `rclcpp::Node`
   - Updated publishers/subscribers to use ROS2 API
   - Changed `ros::Time::now()` to `this->now()`
   - Updated logging macros (`ROS_INFO` → `RCLCPP_INFO`)
   - Changed message types from `ConstPtr` to `SharedPtr`
   - Updated parameter handling to use `declare_parameter()` and `get_parameter()`
   - Changed `tf` dependency to `tf2_ros`

4. **Launch Files**
   - Converted XML launch files to Python launch files
   - Created `omni_state.launch.py` and `dual_phantom.launch.py`

## Building

### Prerequisites
Ensure you have ROS2 Humble installed and OpenHaptics SDK set up as described in the main README.

### Build Steps

```bash
# Create a ROS2 workspace if you don't have one
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src

# Copy or symlink the packages
ln -s /path/to/Geomagic_Touch_ROS_Drivers-hydro-devel/omni_msgs .
ln -s /path/to/Geomagic_Touch_ROS_Drivers-hydro-devel/omni_description .
ln -s /path/to/Geomagic_Touch_ROS_Drivers-hydro-devel/omni_common .

# Build the workspace
cd ~/ros2_ws
colcon build --symlink-install

# Source the workspace
source install/setup.bash
```

## Running

### Single Device

```bash
# Launch with default parameters
ros2 launch omni_common omni_state.launch.py

# Launch with custom parameters
ros2 launch omni_common omni_state.launch.py \
  device_name:="My Device" \
  omni_name:="left_phantom" \
  publish_rate:=500 \
  units:=cm \
  reference_frame:=/world
```

### Multiple Devices

```bash
# Launch dual device setup (requires devices named "Left Device" and "Right Device")
ros2 launch omni_common dual_phantom.launch.py

# With custom parameters
ros2 launch omni_common dual_phantom.launch.py \
  publish_rate:=500 \
  units:=mm \
  reference_frame:=/map
```

## Topics

The driver publishes to the following topics (namespace depends on `omni_name` parameter):

- `/<omni_name>/button` - Button events
- `/<omni_name>/state` - Complete device state
- `/<omni_name>/pose` - Position and orientation
- `/<omni_name>/joint_states` - Joint angles

The driver subscribes to:
- `/<omni_name>/force_feedback` - Force feedback commands

## Differences from ROS1 Version

### API Changes
- All message includes now use `.hpp` extension instead of `.h`
- Message types use `::msg::` namespace (e.g., `omni_msgs::msg::OmniState`)
- Callback signatures use `SharedPtr` instead of `ConstPtr`

### Launch File Changes
- Launch files are now Python scripts (`.launch.py`) instead of XML
- Parameters are passed differently (see examples above)

### Parameter Server
- Parameters must be declared before use with `declare_parameter()`
- No global parameter server; parameters are node-local

## Testing

After launching, verify the topics are publishing:

```bash
# List topics
ros2 topic list

# Echo state topic
ros2 topic echo /phantom/state

# Check publishing rate
ros2 topic hz /phantom/state
```

## Known Limitations

1. The `omni.cpp` node has not been ported (only `omni_state` is available)
2. Old XML launch files are still present but won't work with ROS2

## Troubleshooting

### Build Errors

If you get OpenHaptics include errors:
```bash
# Make sure OpenHaptics is installed and findable
export CPATH=/opt/OpenHaptics/Developer/include:$CPATH
```

### Runtime Errors

If the device is not found:
1. Check device permissions: `sudo chmod 777 /dev/ttyACM0`
2. Run the Geomagic Touch setup: `Touch_Setup` (Ubuntu 18.04+) or `Geomagic_Touch_Setup` (Ubuntu 14.04)
3. Verify the device name matches what you configured

## Contributing

If you find issues with the ROS2 port, please report them with:
- ROS2 distribution version
- Error messages
- Steps to reproduce
