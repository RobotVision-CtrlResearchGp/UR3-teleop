# Haptic Teleoperation System

A unified teleoperation and recording system for UR robots with haptic device control and optional RealSense camera support.

## Overview

This system provides:
- Real-time teleoperation of UR robots using a haptic device (Phantom Omni)
- Synchronized data recording (joint states, actions, poses, camera images)
- Keyboard-based episode management
- Support for 0-4 RealSense cameras
- Non-blocking data saving for smooth control

## System Requirements

- Ubuntu 20.04/22.04 (or compatible Linux distribution)
- Python 3.10+
- ROS2 (Humble or later recommended)
- UR robot with network connection
- Phantom Omni haptic device (optional)
- Intel RealSense D435 cameras (optional)

## Installation

### 1. Install ROS2

Follow the official ROS2 installation guide for your distribution:
```bash
# For Ubuntu 22.04 (ROS2 Humble)
sudo apt update
sudo apt install software-properties-common
sudo add-apt-repository universe
sudo apt update && sudo apt install curl -y
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null
sudo apt update
sudo apt install ros-humble-desktop
```

Source ROS2 in your `.bashrc`:
```bash
echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

### 2. Install RealSense SDK (if using cameras)

```bash
# Add Intel RealSense repository
sudo apt-key adv --keyserver keyserver.ubuntu.com --recv-key F6E65AC044F831AC80A06380C8B3A55A6F3EFCDE
sudo add-apt-repository "deb https://librealsense.intel.com/Debian/apt-repo $(lsb_release -cs) main" -u

# Install RealSense libraries
sudo apt install librealsense2-dkms librealsense2-utils librealsense2-dev
```

Verify installation:
```bash
realsense-viewer
```

### 3. Create Python Environment

#### Option A: Using Conda (Recommended)

```bash
# Create new conda environment
conda create -n haptic_teleop python=3.10 -y
conda activate haptic_teleop

# Install dependencies
cd /home/yjk/Documents/Projects/Python-Projects/teleop_haptic
pip install -r requirements.txt

# Install ROS2 Python packages
pip install rclpy sensor-msgs
```

#### Option B: Using venv

```bash
# Create virtual environment
cd /home/yjk/Documents/Projects/Python-Projects/teleop_haptic
python3 -m venv venv
source venv/bin/activate

# Install dependencies
pip install -r requirements.txt
pip install rclpy sensor-msgs
```

### 4. Verify Installation

```bash
python -c "import numpy; import cv2; import pyrealsense2 as rs; print('All packages installed successfully!')"
```

### 5. download driver and dependency of haptic 
in this web https://support.3dsystems.com/s/article/OpenHaptics-for-Linux-Developer-Edition-v34?language=en_US
download OpenHaptics and Haptic device driver


## Project Structure

```
teleop_haptic/
├── UR_Robot.py              # UR robot control class
├── teleop_unified.py        # Main teleoperation node
├── requirements.txt         # Python dependencies
├── README_haptic.md         # This file
└── real/                    # Camera and gripper modules
    ├── realsenseD435.py     # RealSense camera wrapper
    └── robotiq_gripper.py   # Robotiq gripper control
```

## Configuration

### Robot Network Setup

1. Connect UR robot to your network
2. Note the robot's IP address (default in code: `192.168.1.120`)
3. Update IP in `teleop_unified.py` line 121 if needed:
   ```python
   tcp_host_ip = '192.168.1.120'  # Change to your robot's IP
   ```

### Camera Setup

The system supports 0-4 RealSense cameras. Connect cameras via USB 3.0 before starting.

Check connected cameras:
```bash
rs-enumerate-devices
```

## Quick Start Guide

### Running the System

**First Terminal - Start Haptic Device Driver:**
```bash
# Activate environment
conda activate haptic_teleop  # or: conda activate temp3

# Set device permissions
sudo chmod 777 /dev/ttyACM0

# Navigate to haptic driver directory
cd Geomagic_Touch_ROS_Drivers-hydro-devel

# Launch haptic device driver
source install/setup.bash && ros2 launch omni_common omni_state.launch.py
```

**Second Terminal - Start Teleoperation:**
```bash
# Activate environment
conda activate haptic_teleop  # or: conda activate temp3

# Set device permissions (may need to modify device path)
sudo chmod 666 /dev/ttyACM0

# Navigate to project directory
cd /home/yjk/Documents/Projects/Python-Projects/teleop_haptic

# Run teleoperation (choose one):
python teleop_unified.py --cameras 2

# OR if you encounter library issues:
LD_PRELOAD=/usr/lib/x86_64-linux-gnu/libstdc++.so.6 python teleop_unified.py --cameras 2
```

### Command Line Options

```bash
# Run without cameras
python teleop_unified.py --cameras 0

# Run with 1 camera
python teleop_unified.py --cameras 1

# Run with 2 cameras (default)
python teleop_unified.py --cameras 2

# Run with 4 cameras
python teleop_unified.py --cameras 4

# Specify custom save path
python teleop_unified.py --cameras 2 --save-path /path/to/your/data

# Example: Save to home directory
python teleop_unified.py --cameras 2 --save-path ~/robot_data

# Example: Save to external drive
python teleop_unified.py --cameras 2 --save-path /media/external_drive/experiments
```

**Available Arguments:**
- `--cameras N` - Number of cameras to use (0-4, default: 2)
- `--save-path PATH` - Custom directory for saving data (default: `/mnt/home/Documents/synthesize_dataset/`)

## Usage

### Keyboard Controls

Once running, use these keys to control recording:

- **`s`** - **Stop** recording & teleoperation, return robot to home position
- **`f`** - **Forget** episode (discard all data) & return to home
- **`n`** - **New** episode (creates new folder, increments episode number)
- **`r`** - **Resume** recording in current episode
- **`q`** - **Quit** program

### Haptic Device Controls

- **Move device** - Control robot end-effector
- **Grey button** - Close gripper incrementally
- **White button** - Open gripper incrementally
- **Both buttons** - Toggle recording on/off

## Data Collection Workflow

### How to Collect Episodes

1. **Start the system** - Recording begins automatically in episode 0

2. **Perform demonstration** - Move haptic device to control robot

3. **Save episode** - Press `s` to stop recording and return to home
   - Robot returns to home position
   - Gripper opens fully
   - Data is saved to disk

4. **Start next episode** - Press `n` to begin a new episode
   - Creates new episode folder (episode 1, 2, 3, etc.)
   - Robot is ready for next demonstration

5. **Forget bad episode** - Press `f` if you make a mistake
   - Discards all data from current episode
   - Deletes episode folder
   - Returns robot to home
   - Episode number does NOT increment

6. **Resume recording** - Press `r` to continue in current episode
   - Useful if you paused accidentally
   - Continues from last frame number

7. **Quit** - Press `q` when done collecting data

### Example Session

```
Episode 0: Successful pick and place → Press 's' to save
Episode 1: Started new episode → Press 'n'
Episode 1: Made a mistake → Press 'f' to forget
Episode 1: Try again (still episode 1) → Press 'n'
Episode 1: Successful → Press 's' to save
Episode 2: Start next task → Press 'n'
...
Done collecting → Press 'q' to quit
```

## Data Directory Structure

Data is saved to `/mnt/home/Documents/synthesize_dataset/YYYY-MM-DD_HH-MM-SS/`:

```
YYYY-MM-DD_HH-MM-SS/
├── 0/                      # Episode 0
│   ├── joint_states/       # Current joint angles [6 joints + gripper]
│   │   ├── 0.npy
│   │   ├── 1.npy
│   │   └── ...
│   ├── actions/            # Target joint angles [6 joints + gripper]
│   │   ├── 0.npy
│   │   └── ...
│   ├── pose_states/        # Current end-effector pose [x,y,z,rx,ry,rz,gripper]
│   │   ├── 0.npy
│   │   └── ...
│   ├── pose_actions/       # Target end-effector pose [x,y,z,rx,ry,rz,gripper]
│   │   ├── 0.npy
│   │   └── ...
│   ├── camera_0/           # Camera 0 images (if enabled)
│   │   ├── 0.png
│   │   └── ...
│   └── camera_1/           # Camera 1 images (if enabled)
│       ├── 0.png
│       └── ...
├── 1/                      # Episode 1
│   └── ...
└── 2/                      # Episode 2
    └── ...
```

### Data Format

- **Joint states/actions**: NumPy arrays of shape (7,) - 6 joint angles (radians) + gripper position (0-255)
- **Pose states/actions**: NumPy arrays of shape (7,) - [x, y, z, rx, ry, rz, gripper]
  - x, y, z: Position in meters
  - rx, ry, rz: Rotation vector (axis-angle) in radians
  - gripper: Position (0-255, 0=open, 255=closed)
- **Images**: PNG format, 640x480 resolution

### Loading Data Example

```python
import numpy as np
from PIL import Image

# Load joint state
joints = np.load('0/joint_states/0.npy')  # Shape: (7,)
joint_angles = joints[:6]  # 6 joint angles
gripper_pos = joints[6]    # Gripper position

# Load pose
pose = np.load('0/pose_states/0.npy')  # Shape: (7,)
position = pose[:3]     # [x, y, z] in meters
rotation = pose[3:6]    # [rx, ry, rz] rotation vector
gripper = pose[6]       # Gripper position

# Load image
img = Image.open('0/camera_0/0.png')
img_array = np.array(img)  # Shape: (480, 640, 3)
```

## Troubleshooting

### Robot Connection Issues

```bash
# Test robot connectivity
ping 192.168.1.120

# Check if port 30003 is accessible
nc -zv 192.168.1.120 30003
```

### Camera Issues

```bash
# List connected RealSense devices
rs-enumerate-devices

# Test camera with viewer
realsense-viewer

# Check USB connection (should be USB 3.0)
lsusb -t
```

### Haptic Device Issues

```bash
# Check device connection
ls -l /dev/ttyACM*

# If device not found, try:
sudo dmesg | grep tty

# Set correct permissions
sudo chmod 777 /dev/ttyACM0  # or /dev/ttyACM1, etc.
```

### ROS2 Issues

```bash
# Check ROS2 installation
ros2 --version

# List available topics
ros2 topic list

# Check haptic device topics
ros2 topic echo /phantom/phantom/joint_states
ros2 topic echo /phantom/phantom/button
```

### Python Import Errors

```bash
# Verify all packages are installed
pip list | grep -E "numpy|opencv|pyrealsense2|rclpy"

# Reinstall if needed
pip install --force-reinstall -r requirements.txt
```

### Library Loading Issues

If you see errors like "version `GLIBCXX_3.4.30' not found", use:
```bash
LD_PRELOAD=/usr/lib/x86_64-linux-gnu/libstdc++.so.6 python teleop_unified.py
```

### Terminal Not Responding After Quit

If the terminal becomes unresponsive after quitting:
```bash
# In another terminal, reset the terminal settings
reset
```

Or press `Ctrl+C` multiple times, then type:
```bash
stty sane
```

## Advanced Configuration

### Modify Home Position

Edit `teleop_unified.py` lines 133-134:
```python
home_position_deg = [83.09, -94.33, 77.51, -76.3, -90, 173]  # Degrees
```

### Change Data Save Location

Edit `teleop_unified.py` line 213:
```python
self.root_data_dir = f"/your/custom/path/{now}"
```

### Adjust Robot Speed

Edit `UR_Robot.py` lines 27-35:
```python
self.joint_acc = 1.4   # Joint acceleration
self.joint_vel = 1.05  # Joint velocity
self.tool_acc = 0.5    # Tool acceleration
self.tool_vel = 0.2    # Tool velocity
```

### Camera Resolution

Edit `teleop_unified.py` lines 181-182:
```python
config.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)
config.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)
```

### Haptic Device Mapping

Edit `teleop_unified.py` lines 405-412 to change how haptic joints map to robot joints:
```python
target_joints = [
    msg.position[0] + 1.57,
    -1.0 * msg.position[1],
    1.57 - msg.position[2],
    msg.position[4] + 0.9,
    msg.position[3] - 4.71,
    -1.0 * msg.position[5]
]
```

## Tips for Good Data Collection

- **Start from home**: Always begin each episode from the home position
- **Use forget liberally**: Press `f` immediately if you make any mistake
- **Keep episodes focused**: One episode = one task/demonstration
- **Monitor terminal**: Watch frame counts and queue status
- **Good lighting**: Ensure adequate lighting for camera data
- **Check cameras**: Verify all cameras are connected before starting
- **Smooth movements**: Move haptic device smoothly for better data quality
- **Test first**: Do a test run without cameras to verify robot behavior

## Safety Notes

⚠️ **Important Safety Information**:

1. **Emergency Stop**: Keep the robot's emergency stop button accessible at all times
2. **Workspace**: Ensure the robot workspace is clear of obstacles and people
3. **Speed Limits**: Default speeds are conservative; increase only after testing
4. **Home Position**: Verify home position is safe before first run
5. **Monitoring**: Always monitor the robot during teleoperation
6. **Network**: Use a dedicated network for robot communication to avoid latency
7. **Gripper**: Be careful with gripper force settings to avoid damaging objects

## Performance Notes

- **Control Loop**: Blocking move_j ensures precise control but limits speed
- **Save Queue**: Non-blocking saves prevent control lag during recording
- **Frame Rate**: Typical rate is 5-10 Hz depending on robot movement
- **Camera Impact**: More cameras reduce frame rate slightly
- **Queue Monitoring**: Watch queue size in logs; large queues indicate slow saving

## Common Issues and Solutions

| Issue | Solution |
|-------|----------|
| Robot not moving | Check IP address and network connection |
| Cameras not detected | Verify USB 3.0 connection, run `rs-enumerate-devices` |
| Haptic device not responding | Check `/dev/ttyACM*` permissions and device connection |
| Terminal frozen after quit | Run `reset` or `stty sane` in another terminal |
| Import errors | Activate correct conda environment |
| Slow frame rate | Reduce number of cameras or check save queue size |

## License

[Add your license information here]

## Contact

[Add your contact information here]

## Acknowledgments

- UR Robot SDK
- Intel RealSense SDK
- ROS2 Community
- Robotiq Gripper SDK
- Geomagic Touch (Phantom Omni) Drivers
