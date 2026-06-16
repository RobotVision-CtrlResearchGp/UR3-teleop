#!/usr/bin/env python3
"""
Unified Teleoperation and Recording Node
Combines teleoperation control with synchronized data recording
Supports configurable number of cameras (0, 1, or 2)
Keyboard control for episode management
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState, Joy
import numpy as np
import time
import os
from datetime import datetime
import threading
import queue
import argparse
from UR_Robot import UR_Robot
import sys
import select
import termios
import tty
# import signal
# import atexit
# import shutil

# Camera imports - optional
CAMERA_AVAILABLE = True
try:
    import pyrealsense2 as rs
    import cv2
    from PIL import Image   
except ImportError:
    CAMERA_AVAILABLE = False
    print("Warning: pyrealsense2 not available, running without camera support")

class TeleopAndRecordNode(Node):
    """Single node handling teleoperation and data recording"""

    def __init__(self, num_cameras=2, save_path=None, control_mode='movej',
                 control_rate=10.0, servoj_lookahead=0.2, servoj_gain=150,
                 command_smoothing=0.25):
        super().__init__('teleop_and_record_node')

        self.num_cameras = num_cameras
        self.save_path = save_path
        self.control_mode = control_mode
        self.control_rate = control_rate
        self.command_period = 1.0 / control_rate
        self.servoj_lookahead = servoj_lookahead
        self.servoj_gain = servoj_gain
        self.command_smoothing = command_smoothing
        self.smoothed_target_joints = None

        # Setup data directories
        self.setup_data_collection()

        # Initialize cameras based on argument
        if self.num_cameras > 0 and CAMERA_AVAILABLE:
            self.setup_cameras()
            self.get_logger().info(f'Camera setup complete. cameras_available={self.cameras_available}')
        else:
            self.cameras_available = False
            if self.num_cameras > 0 and not CAMERA_AVAILABLE:
                self.get_logger().warn('Cameras requested but pyrealsense2 not available')
            else:
                self.get_logger().info('Running without cameras')

        # Initialize robot
        self.setup_robot()
        # Drain state socket before starting callbacks
        # Data accumulated during setup would fill the TCP buffer and
        # cause the robot to stop streaming
        self.robot.state_socket.setblocking(False)
        try:
            while True:
                self.robot.state_socket.recv(4096)
        except BlockingIOError:
            pass
        self.robot.state_socket.setblocking(True)
        self.robot._state_buffer = b''
        self.get_logger().info('✓ State socket drained before starting callbacks')

        # ROS subscriptions
        self.phantom_sub = self.create_subscription(
            JointState,
            '/phantom/phantom/joint_states',
            self.phantom_callback,
            2
        )

        self.button_sub = self.create_subscription(
            Joy,
            '/phantom/phantom/button',
            self.button_callback,
            2
        )

        # State variables
        self.is_recording = True
        self.is_teleop_active = True
        self.latest_joints = None
        self.latest_action = None
        self.frame_count = 0
        self.grey_button_held = False
        self.white_button_held = False
        self.both_buttons_prev = False
        self.last_gripper_step_time = 0.0
        self.gripper_step_interval = 0.12
        self.gripper_step_size = 8
        self.gripper_speed = 200
        self.gripper_force = 50

        # Save queue and thread for non-blocking saves
        self.save_queue = queue.Queue()
        self.save_thread_running = True
        self.save_thread = threading.Thread(target=self.save_worker, daemon=True)
        self.save_thread.start()

        # Terminal settings will be saved in keyboard_monitor before changing them
        self.old_settings = None

        # Keyboard monitoring thread - start after a delay to avoid interfering with startup
        self.keyboard_thread_running = True
        self.keyboard_thread = None

        # Use a simple timer to delay keyboard monitor start
        self.keyboard_start_timer = threading.Timer(2.0, self.start_keyboard_monitor)
        self.keyboard_start_timer.daemon = True
        self.keyboard_start_timer.start()

        # Optional: Timer for fixed-rate camera capture
        # self.create_timer(0.1, self.capture_timer_callback)  # 10Hz
        self.create_timer(self.gripper_step_interval, self.gripper_hold_timer_callback)

        self.get_logger().info('=' * 60)
        self.get_logger().info('Unified Teleoperation and Recording Node Started')
        self.get_logger().info(f'Cameras: {self.num_cameras} | Recording: ON | Teleoperation: ON')
        self.get_logger().info(f'Robot control: {self.control_mode} at {self.control_rate:.1f} Hz')
        self.get_logger().info(f'Data directory: {self.root_data_dir}')
        self.get_logger().info('-' * 60)
        self.get_logger().info('Keyboard Controls:')
        self.get_logger().info('  s: Stop recording & return to home position')
        self.get_logger().info('  f: Forget episode (discard data) & return home')
        self.get_logger().info('  n: Start new episode (creates new folder)')
        self.get_logger().info('  r: Resume recording in current episode')
        self.get_logger().info('  q: Quit program')
        self.get_logger().info('=' * 60)

    def setup_robot(self):
        """Initialize UR robot connection and move to home position"""
        tcp_host_ip = '192.168.1.120'
        tcp_port = 30004
        ws = np.asarray([[0.2, 0.4], [0.3, 0.45], [0.1, 0.15]])

        self.get_logger().info(f'Connecting to robot at {tcp_host_ip}:{tcp_port}...')
        try:
            self.robot = UR_Robot(tcp_host_ip, tcp_port, ws,
                                  is_use_robotiq85=True, is_use_camera=False)
            self.get_logger().info('✓ Robot connected successfully')

            # Move to home position on startup
            self.get_logger().info('Moving robot to home position...')
            home_position_deg = [83.09, -94.33, 77.51, -76.3, -90, 173]
            home_position_rad = [np.deg2rad(angle) for angle in home_position_deg]

            try:
                # Move robot to home position
                self.robot.move_j(home_position_rad)

                # Open gripper fully (position 0 = fully open)
                if hasattr(self.robot, 'gripper'):
                    self.robot.gripper.move(0, 200, 50)  # Fully open with moderate speed
                    self.get_logger().info('✓ Gripper opened fully')

                self.get_logger().info('✓ Robot at home position with gripper open')
            except Exception as e:
                self.get_logger().error(f'Failed to move to home position: {e}')

        except Exception as e:
            self.get_logger().error(f'Failed to connect to robot: {e}')
            raise

    def setup_cameras(self):
        """Initialize RealSense cameras based on num_cameras setting"""
        self.get_logger().info(f'Setting up {self.num_cameras} camera(s)...')
        self.cameras_available = False
        self.pipelines = []
        self.aligns = []
        self.camera_names = []

        try:
            # Get connected devices
            ctx = rs.context()
            devices = ctx.query_devices()
            available_cameras = len(devices)

            if available_cameras < self.num_cameras:
                self.get_logger().warn(f'Requested {self.num_cameras} cameras but only {available_cameras} available')
                self.num_cameras = available_cameras

            if self.num_cameras == 0:
                self.get_logger().info('No cameras configured')
                return

            # Setup each camera
            for i in range(self.num_cameras):
                pipeline = rs.pipeline()
                config = rs.config()

                # Configure streams
                config.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)
                config.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)

                # Enable specific device
                serial = devices[i].get_info(rs.camera_info.serial_number)
                config.enable_device(serial)
                self.get_logger().info(f'Camera {i+1} serial: {serial}')

                # Start pipeline
                pipeline.start(config)

                # Create align object
                align_to = rs.stream.color
                align = rs.align(align_to)

                # Store pipeline and align
                self.pipelines.append(pipeline)
                self.aligns.append(align)

                # Camera names for saving - simple numbering
                self.camera_names.append(f'camera_{i}')

            self.cameras_available = True
            time.sleep(1.0)  # Let cameras initialize
            self.get_logger().info(f'✓ {self.num_cameras} camera(s) initialized successfully')

        except Exception as e:
            self.get_logger().error(f'Camera initialization failed: {e}')
            self.cameras_available = False

    def setup_data_collection(self):
        """Setup data directories"""
        now = datetime.now().strftime("%Y-%m-%d_%H-%M-%S")

        # Use custom save path if provided, otherwise use default
        if self.save_path:
            self.root_data_dir = os.path.join(self.save_path, now)
        else:
            self.root_data_dir = f"~/Documents/synthesize_dataset/{now}"

        os.makedirs(self.root_data_dir, exist_ok=True)

        self.current_iteration = 0
        self.create_iteration_directories()

    def create_iteration_directories(self):
        """Create directories for current iteration"""
        iter_dir = os.path.join(self.root_data_dir, str(self.current_iteration))
        os.makedirs(iter_dir, exist_ok=True)
        os.makedirs(os.path.join(iter_dir, 'joint_states'), exist_ok=True)
        os.makedirs(os.path.join(iter_dir, 'actions'), exist_ok=True)
        os.makedirs(os.path.join(iter_dir, 'pose_states'), exist_ok=True)  # For current pose
        os.makedirs(os.path.join(iter_dir, 'pose_actions'), exist_ok=True)  # For target pose

        # Create image directories based on camera configuration
        if self.num_cameras > 0:
            for i in range(self.num_cameras):
                camera_dir = os.path.join(iter_dir, f'camera_{i}')
                os.makedirs(camera_dir, exist_ok=True)
                self.get_logger().info(f'Created directory: {camera_dir}')

    def start_keyboard_monitor(self):
        """Start keyboard monitoring thread after initial setup is complete"""
        if self.keyboard_thread is None:
            self.get_logger().info('=' * 60)
            self.get_logger().info('KEYBOARD MONITOR ACTIVATED')
            self.get_logger().info('Press keys to control recording:')
            self.get_logger().info('  s = Stop  |  f = Forget  |  n = New  |  r = Resume  |  q = Quit')
            self.get_logger().info('=' * 60)

            self.keyboard_thread = threading.Thread(target=self.keyboard_monitor, daemon=True)
            self.keyboard_thread.start()

    def keyboard_monitor(self):
        """Monitor keyboard input for episode control"""
        try:
            # Save terminal settings BEFORE changing them
            self.old_settings = termios.tcgetattr(sys.stdin)
            self.get_logger().info('Saved original terminal settings')

            # Set terminal to raw mode for immediate key reading
            tty.setraw(sys.stdin.fileno())

            while self.keyboard_thread_running:
                # Check if there's input available
                if select.select([sys.stdin], [], [], 0.1)[0]:
                    key = sys.stdin.read(1).lower()

                    if key == 's':
                        # Stop both recording and teleoperation
                        self.is_recording = False
                        self.is_teleop_active = False  # Stop robot control

                        self.get_logger().info('=' * 50)
                        self.get_logger().info(f'STOPPED - Episode {self.current_iteration}')
                        self.get_logger().info(f'Recording: OFF | Teleoperation: OFF')
                        self.get_logger().info(f'Frames saved: {self.frame_count}')
                        self.get_logger().info('Returning robot to home position...')

                        # Home position in degrees: (83.09, -94.33, 77.51, -76.3, -90, 173)
                        # Convert to radians
                        home_position_deg = [83.09, -94.33, 77.51, -76.3, -90, 173]
                        home_position_rad = [np.deg2rad(angle) for angle in home_position_deg]

                        try:
                            # Move robot to home position
                            self.robot.move_j_fast(home_position_rad)
                            self.get_logger().info('✓ Robot returned to home position')

                            # Open gripper fully (position 0 = fully open)
                            if hasattr(self.robot, 'gripper'):
                                self.robot.gripper.move(0, 200, 50)  # Fully open with moderate speed
                                self.get_logger().info('✓ Gripper opened fully')

                        except Exception as e:
                            self.get_logger().error(f'Failed to return to home position: {e}')

                        self.get_logger().info('Press "n" for new episode or "r" to resume')
                        self.get_logger().info('=' * 50)
                        self.robot.state_socket.close()

                    elif key == 'n':
                        # Start new episode
                        if not self.is_recording:
                            self.current_iteration += 1
                            self.frame_count = 0
                            self.create_iteration_directories()
                            self.robot.reconnect_state_socket()
                            self.is_recording = True
                            self.is_teleop_active = True  # Restart teleoperation
                            self.get_logger().info('=' * 50)
                            self.get_logger().info(f'NEW EPISODE STARTED - Episode {self.current_iteration}')
                            self.get_logger().info(f'Recording: ON | Teleoperation: ON')
                            self.get_logger().info(f'Saving to: {os.path.join(self.root_data_dir, str(self.current_iteration))}')
                            self.get_logger().info('=' * 50)
                        else:
                            self.get_logger().info('Already recording! Press "s" to stop first')

                    elif key == 'r':
                        # Resume recording
                        if not self.is_recording:
                            self.is_recording = True
                            self.is_teleop_active = True  # Restart teleoperation
                            self.get_logger().info('=' * 50)
                            self.get_logger().info(f'RESUMED - Episode {self.current_iteration}')
                            self.get_logger().info(f'Recording: ON | Teleoperation: ON')
                            self.get_logger().info(f'Continuing from frame {self.frame_count}')
                            self.get_logger().info('=' * 50)
                        else:
                            self.get_logger().info('Already recording!')

                    elif key == 'f':
                        # Forget/discard current episode
                        if self.is_recording:
                            self.current_iteration -= 1
                            # Stop both recording and teleoperation
                            self.is_recording = False
                            self.is_teleop_active = False  # Stop robot control

                            self.get_logger().info('=' * 50)
                            self.get_logger().info(f'DISCARDING EPISODE {self.current_iteration}')
                            self.get_logger().info(f'Recording: OFF | Teleoperation: OFF')

                            # Clear the save queue to discard pending data
                            queue_size = self.save_queue.qsize()
                            while not self.save_queue.empty():
                                try:
                                    self.save_queue.get_nowait()
                                except queue.Empty:
                                    break
                            self.get_logger().info(f'Cleared {queue_size} pending saves from queue')

                            # Delete already saved files for this episode
                            import shutil
                            episode_dir = os.path.join(self.root_data_dir, str(self.current_iteration))
                            if os.path.exists(episode_dir):
                                try:
                                    shutil.rmtree(episode_dir)
                                    self.get_logger().info(f'✓ Deleted episode directory: {episode_dir}')
                                except Exception as e:
                                    self.get_logger().error(f'Failed to delete episode directory: {e}')

                            # Reset frame count
                            self.frame_count = 0

                            self.get_logger().info('Returning robot to home position...')

                            # Home position in degrees: (83.09, -94.33, 77.51, -76.3, -90, 173)
                            # Convert to radians
                            home_position_deg = [83.09, -94.33, 77.51, -76.3, -90, 173]
                            home_position_rad = [np.deg2rad(angle) for angle in home_position_deg]

                            try:
                                # Move robot to home position
                                self.robot.move_j(home_position_rad)
                                self.get_logger().info('✓ Robot returned to home position')

                                # Open gripper fully (position 0 = fully open)
                                if hasattr(self.robot, 'gripper'):
                                    self.robot.gripper.move(0, 200, 50)  # Fully open with moderate speed
                                    self.get_logger().info('✓ Gripper opened fully')

                            except Exception as e:
                                self.get_logger().error(f'Failed to return to home position: {e}')

                            self.get_logger().info('Episode discarded. Press "n" to start fresh')
                            self.get_logger().info('=' * 50)
                        else:
                            self.get_logger().info('Not recording - nothing to forget')

                    elif key == 'q':
                        # Quit
                        self.get_logger().info('Quit command received')
                        self.keyboard_thread_running = False
                        rclpy.shutdown()
                        break

        except Exception as e:
            self.get_logger().error(f'Keyboard monitor error: {e}')
        finally:
            # Always restore terminal settings
            if self.old_settings:
                try:
                    termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.old_settings)
                    self.get_logger().info('Terminal settings restored in keyboard_monitor')
                except Exception as e:
                    self.get_logger().error(f'Failed to restore terminal in keyboard_monitor: {e}')

    def phantom_callback(self, msg):

        now = time.time()
        if hasattr(self, '_last_cb_time') and now - self._last_cb_time < self.command_period:
            return
        self._last_cb_time = now

        """Handle haptic device input and trigger saving"""
        if not self.is_teleop_active or len(msg.position) < 6:
            return

        # Transform haptic to robot joints
        target_joints = [
            msg.position[0] + 1.5708,
            -1.0 * msg.position[1],
            1.5708 - msg.position[2],
            msg.position[4] + 1,
            msg.position[3] - 4.7124,
            -1.0 * msg.position[5]
        ]
        if self.smoothed_target_joints is None:
            self.smoothed_target_joints = target_joints
        else:
            alpha = self.command_smoothing
            self.smoothed_target_joints = [
                (alpha * target) + ((1.0 - alpha) * previous)
                for target, previous in zip(target_joints, self.smoothed_target_joints)
            ]
        command_joints = self.smoothed_target_joints

        # Get current state BEFORE movement
        current_state = self.robot.get_state()
        current_joints = self.robot.parse_tcp_state_data(current_state, 'joint_data')

        # Get current pose (translation and rotation)
        current_pose = self.robot.parse_tcp_state_data(current_state, 'cartesian_info')

        # Move robot
        if self.control_mode == 'servoj':
            self.robot.servo_j(
                command_joints,
                t=self.command_period,
                lookahead_time=self.servoj_lookahead,
                gain=self.servoj_gain
            )
        else:
            self.robot.move_j_fast(command_joints)

        current_state = self.robot.get_state()
        target_pose=self.robot.parse_tcp_state_data(current_state, 'cartesian_info')
        # Log occasionally
        if not hasattr(self, 'move_count'):
            self.move_count = 0
        self.move_count += 1

        if self.move_count % 10 == 0:
            self.get_logger().info(f'{self.control_mode} command {self.move_count}')

        # Queue data for saving (non-blocking)
        if self.is_recording:
            save_data = {
                'iteration': self.current_iteration,
                'frame': self.frame_count,
                'joints': current_joints,
                'action': command_joints,
                'pose_state': current_pose,  # Current end-effector pose [x,y,z,rx,ry,rz]
                'pose_action': target_pose,  # Target end-effector pose [x,y,z,rx,ry,rz]
                'gripper': self.robot.gripper.get_current_position() if hasattr(self.robot, 'gripper') else 0,
                'timestamp': time.time()
            }

            # Capture camera images if available
            if self.cameras_available:
                save_data['images'] = self.capture_camera_images()
                # Debug logging for first few frames
                if self.frame_count < 3:
                    num_images = len(save_data.get('images', {}))
                    self.get_logger().info(f'Frame {self.frame_count}: Captured {num_images} camera images')

            # Queue for saving
            self.save_queue.put(save_data)

            self.frame_count += 1
            # No automatic episode switching - controlled by keyboard now

    def capture_camera_images(self):
        """Capture images from all configured cameras"""
        if not self.cameras_available or self.num_cameras == 0:
            return {}

        images = {}

        try:
            for pipeline, align, name in zip(self.pipelines, self.aligns, self.camera_names):
                frames = pipeline.wait_for_frames()
                aligned = align.process(frames)
                color = aligned.get_color_frame()

                if color:
                    images[name] = np.asanyarray(color.get_data())
                    # Debug: Log successful capture
                    if not hasattr(self, '_first_capture_logged'):
                        self.get_logger().info(f'✓ First image captured from {name}')
                        self._first_capture_logged = True
                else:
                    self.get_logger().warn(f'No color frame from {name}')

        except Exception as e:
            self.get_logger().error(f'Camera capture error: {e}')

        return images

    def save_worker(self):
        """Worker thread for saving data without blocking control"""
        self.get_logger().info('Save worker thread started')

        while self.save_thread_running:
            try:
                # Get data from queue (blocks until available)
                data = self.save_queue.get(timeout=1.0)

                iter_dir = os.path.join(self.root_data_dir, str(data['iteration']))
                frame = data['frame']

                # Save joint states
                if data.get('joints') is not None:
                    joint_file = os.path.join(iter_dir, 'joint_states', f'{frame}.npy')
                    np.save(joint_file, np.append(data['joints'], data['gripper']))

                # Save actions
                if data.get('action') is not None:
                    action_file = os.path.join(iter_dir, 'actions', f'{frame}.npy')
                    np.save(action_file, np.append(data['action'], data['gripper']))

                # Save pose states (current end-effector pose)
                if data.get('pose_state') is not None:
                    pose_state_file = os.path.join(iter_dir, 'pose_states', f'{frame}.npy')
                    # Format: [x, y, z, rx, ry, rz, gripper]
                    # xyz in meters, rxryrz as rotation vector in radians
                    np.save(pose_state_file, np.append(data['pose_state'], data['gripper']))

                # Save pose actions (target end-effector pose)
                if data.get('pose_action') is not None:
                    pose_action_file = os.path.join(iter_dir, 'pose_actions', f'{frame}.npy')
                    # Format: [x, y, z, rx, ry, rz, gripper]
                    # xyz in meters, rxryrz as rotation vector in radians
                    np.save(pose_action_file, np.append(data['pose_action'], data['gripper']))

                # Save images
                if 'images' in data and CAMERA_AVAILABLE:
                    for camera_name, image in data['images'].items():
                        if image is not None:
                            try:
                                img = Image.fromarray(cv2.cvtColor(image, cv2.COLOR_BGR2RGB))
                                img_path = os.path.join(iter_dir, camera_name, f'{frame}.png')
                                img.save(img_path)
                                # Log first image save to confirm it's working
                                if frame == 0:
                                    self.get_logger().info(f'✓ First image saved to: {img_path}')
                            except Exception as e:
                                self.get_logger().error(f'Failed to save image {camera_name}/frame_{frame}: {e}')

                # Log progress
                if frame % 10 == 0:
                    queue_size = self.save_queue.qsize()
                    self.get_logger().info(f'Saved frame {frame} (queue: {queue_size})')

            except queue.Empty:
                continue
            except Exception as e:
                self.get_logger().error(f'Save worker error: {e}')

    def button_callback(self, msg):
        """Handle button presses for gripper and recording control"""
        if len(msg.buttons) < 2:
            return

        grey_button = bool(msg.buttons[0])
        white_button = bool(msg.buttons[1])
        both_buttons = grey_button and white_button

        self.grey_button_held = grey_button
        self.white_button_held = white_button

        # Both buttons: Toggle recording
        if both_buttons and not self.both_buttons_prev:
            self.is_recording = not self.is_recording
            state = "ON" if self.is_recording else "OFF"
            self.get_logger().info(f'Recording: {state}')

        self.both_buttons_prev = both_buttons

        if not both_buttons:
            self.step_gripper_from_buttons(force_step=True)

    def gripper_hold_timer_callback(self):
        """Continuously move the gripper while one haptic button is held."""
        self.step_gripper_from_buttons(force_step=False)

    def step_gripper_from_buttons(self, force_step=False):
        if not hasattr(self.robot, 'gripper'):
            return
        if self.grey_button_held == self.white_button_held:
            return

        now = time.time()
        if not force_step and now - self.last_gripper_step_time < self.gripper_step_interval:
            return
        self.last_gripper_step_time = now

        pos = self.robot.gripper.get_current_position()
        if self.grey_button_held:
            new_pos = min(pos + self.gripper_step_size, 255)
        else:
            new_pos = max(pos - self.gripper_step_size, 0)

        if new_pos != pos:
            self.robot.gripper.move(new_pos, self.gripper_speed, self.gripper_force)

    def destroy_node(self):
        """Cleanup on shutdown"""
        self.get_logger().info('Starting node cleanup...')

        # Cancel keyboard start timer if it's still pending
        if hasattr(self, 'keyboard_start_timer'):
            self.keyboard_start_timer.cancel()

        # Stop threads
        self.save_thread_running = False
        self.keyboard_thread_running = False

        # Wait for threads to finish
        if hasattr(self, 'save_thread'):
            self.save_thread.join(timeout=2.0)
        if hasattr(self, 'keyboard_thread'):
            self.keyboard_thread.join(timeout=2.0)

        # Restore terminal settings (double-check)
        if hasattr(self, 'old_settings') and self.old_settings:
            try:
                termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.old_settings)
                self.get_logger().info('Terminal settings restored in destroy_node')
            except Exception as e:
                self.get_logger().error(f'Failed to restore terminal in destroy_node: {e}')

        # Wait for queue to empty
        while not self.save_queue.empty():
            time.sleep(0.1)

        # Stop cameras if available
        if self.cameras_available and self.num_cameras > 0:
            for pipeline in self.pipelines:
                pipeline.stop()
            self.get_logger().info(f'Stopped {self.num_cameras} camera(s)')

        self.get_logger().info('Node shutdown complete')
        super().destroy_node()

def main(args=None):
    # Parse command line arguments
    parser = argparse.ArgumentParser(description='Unified Teleoperation and Recording Node')
    parser.add_argument('--cameras', type=int, default=2, choices=[0, 1, 2, 3, 4],
                        help='Number of cameras to use (0-4, default: 2)')
    parser.add_argument('--save-path', type=str, default=None,
                        help='Custom save path for data (default: /mnt/home/Documents/synthesize_dataset/)')
    parser.add_argument('--control-mode', choices=['movej', 'servoj'], default='movej',
                        help='Robot command used for live teleoperation (default: movej)')
    parser.add_argument('--control-rate', type=float, default=10.0,
                        help='Live teleoperation command rate in Hz (default: 10)')
    parser.add_argument('--servoj-lookahead', type=float, default=0.2,
                        help='UR servoj lookahead_time parameter (default: 0.2)')
    parser.add_argument('--servoj-gain', type=int, default=150,
                        help='UR servoj gain parameter (default: 150)')
    parser.add_argument('--command-smoothing', type=float, default=0.25,
                        help='Joint command smoothing alpha from 0-1; lower is smoother (default: 0.25)')
    parsed_args = parser.parse_args()
    if parsed_args.control_rate <= 0:
        parser.error('--control-rate must be greater than 0')
    if not 0.0 < parsed_args.command_smoothing <= 1.0:
        parser.error('--command-smoothing must be greater than 0 and less than or equal to 1')

    rclpy.init(args=args)

    node = TeleopAndRecordNode(
        num_cameras=parsed_args.cameras,
        save_path=parsed_args.save_path,
        control_mode=parsed_args.control_mode,
        control_rate=parsed_args.control_rate,
        servoj_lookahead=parsed_args.servoj_lookahead,
        servoj_gain=parsed_args.servoj_gain,
        command_smoothing=parsed_args.command_smoothing
    )

    print("\n" + "="*60)
    print("UNIFIED TELEOPERATION AND RECORDING")
    print("="*60)
    print(f"Configuration:")
    print(f"  • Cameras: {parsed_args.cameras}")
    print(f"  • Robot: UR3 at 192.168.1.120")
    print(f"  • Control mode: {parsed_args.control_mode} at {parsed_args.control_rate:.1f} Hz")
    print(f"  • Command smoothing: {parsed_args.command_smoothing}")
    if parsed_args.control_mode == 'servoj':
        print(f"  • servoj: lookahead={parsed_args.servoj_lookahead}, gain={parsed_args.servoj_gain}")
    print(f"  • Data saving: Enabled")
    if parsed_args.save_path:
        print(f"  • Save path: {parsed_args.save_path}")
    else:
        print(f"  • Save path: /mnt/home/Documents/synthesize_dataset/ (default)")
    print("\nArchitecture:")
    print("  • Single node for all operations")
    print("  • Configurable movej/servoj live teleoperation")
    print("  • Non-blocking saves via queue")
    print("  • Synchronized data collection")
    print("\nKeyboard Controls:")
    print("  • s: Stop recording & teleoperation, return to home")
    print("  • f: Forget episode (discard data) & return home")
    print("  • n: Start new episode (creates new folder)")
    print("  • r: Resume recording in current episode")
    print("  • q: Quit program")
    print("\nHaptic Controls:")
    print("  • Move device: Control robot")
    print("  • Grey button: Close gripper")
    print("  • White button: Open gripper")
    print("  • Both buttons: Toggle recording")
    print("="*60 + "\n")

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        print("\nShutting down...")
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
