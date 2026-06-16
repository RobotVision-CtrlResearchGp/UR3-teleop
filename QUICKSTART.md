# Quick Reference Guide

## Quick Setup (New Environment)

```bash
cd teleop_haptic
./setup.sh
```

## Quick Start (Existing Environment)

**Terminal 1 - Haptic Driver:**
```bash
conda activate temp3
sudo chmod 777 /dev/ttyACM0
cd Geomagic_Touch_ROS_Drivers-hydro-devel
source install/setup.bash && ros2 launch omni_common omni_state.launch.py
```

**Terminal 2 - Teleoperation:**
```bash
conda activate temp3
cd /home/yjk/Documents/Projects/Python-Projects/teleop_haptic
LD_PRELOAD=/usr/lib/x86_64-linux-gnu/libstdc++.so.6 python teleop_unified.py --cameras 2
```

## Keyboard Shortcuts

| Key | Action |
|-----|--------|
| `s` | **Stop** - Save episode & return home |
| `n` | **New** - Start new episode |
| `f` | **Forget** - Discard current episode |
| `r` | **Resume** - Continue recording |
| `q` | **Quit** - Exit program |

## Command Line Options

```bash
# Camera options
--cameras 0  # No cameras
--cameras 1  # Single camera
--cameras 2  # Two cameras (default)
--cameras 4  # Four cameras

# Save path options
--save-path /path/to/data  # Custom save directory
--save-path ~/robot_data   # Save to home directory
--save-path /media/usb     # Save to external drive

# Examples
python teleop_unified.py --cameras 2 --save-path ~/my_experiments
python teleop_unified.py --cameras 0 --save-path /data/robot_demos
```

## Common Commands

### Check Robot Connection
```bash
ping 192.168.1.120
nc -zv 192.168.1.120 30003
```

### Check Cameras
```bash
rs-enumerate-devices
realsense-viewer
```

### Check Haptic Device
```bash
ls -l /dev/ttyACM*
ros2 topic list | grep phantom
ros2 topic echo /phantom/phantom/joint_states
```

### Fix Terminal After Quit
```bash
reset
# or
stty sane
```

## Data Location

```
/mnt/home/Documents/synthesize_dataset/YYYY-MM-DD_HH-MM-SS/
├── 0/  # Episode 0
├── 1/  # Episode 1
└── 2/  # Episode 2
```

## Episode Workflow

1. **Start** → System begins recording in episode 0
2. **Demonstrate** → Move haptic device to control robot
3. **Stop** → Press `s` to save and return home
4. **Next** → Press `n` to start episode 1
5. **Mistake?** → Press `f` to discard and try again
6. **Done** → Press `q` to quit

## Troubleshooting Quick Fixes

| Problem | Solution |
|---------|----------|
| Robot not responding | Check IP: `ping 192.168.1.120` |
| Camera not found | Check USB 3.0: `rs-enumerate-devices` |
| Haptic not working | Fix permissions: `sudo chmod 777 /dev/ttyACM0` |
| Import errors | Activate env: `conda activate haptic_teleop` |
| Terminal frozen | Run in new terminal: `reset` |
| Library error | Use: `LD_PRELOAD=/usr/lib/x86_64-linux-gnu/libstdc++.so.6 python teleop_unified.py` |

## File Structure

```
teleop_haptic/
├── UR_Robot.py           # Robot control
├── teleop_unified.py     # Main program
├── requirements.txt      # Dependencies
├── environment.yml       # Conda environment
├── setup.sh             # Setup script
├── README_haptic.md     # Full documentation
├── QUICKSTART.md        # This file
└── real/                # Hardware modules
    ├── realsenseD435.py
    └── robotiq_gripper.py
```

## Data Format

### Joint States/Actions (7 values)
- 6 joint angles (radians) + gripper position (0-255)

### Pose States/Actions (7 values)
- [x, y, z, rx, ry, rz, gripper]
- Position in meters, rotation as axis-angle in radians

### Images
- PNG format, 640x480 resolution

## Loading Data Example

```python
import numpy as np
from PIL import Image

# Load data
joints = np.load('0/joint_states/0.npy')
pose = np.load('0/pose_states/0.npy')
img = Image.open('0/camera_0/0.png')

# Extract components
joint_angles = joints[:6]
gripper = joints[6]
position = pose[:3]  # [x, y, z]
rotation = pose[3:6]  # [rx, ry, rz]
```

## Safety Reminders

⚠️ **Always:**
- Keep emergency stop accessible
- Clear workspace before starting
- Monitor robot during operation
- Start from home position
- Test without cameras first

## Performance Tips

- Typical frame rate: 5-10 Hz
- More cameras = slightly slower
- Watch queue size in terminal
- Smooth haptic movements = better data
- Use `f` immediately on mistakes

## Getting Help

- Full docs: `README_haptic.md`
- Check logs in terminal for errors
- Verify all connections before starting
- Test components individually first

---

**For detailed information, see README_haptic.md**
