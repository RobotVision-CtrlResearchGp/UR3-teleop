#!/usr/bin/env python3
"""
Unified Teleoperation and Recording Node
Combines teleoperation control with synchronized data recording
Supports mixed RealSense and Orbbec RGB-D cameras
Keyboard control for episode management
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState, Joy
from std_msgs.msg import String
import numpy as np
import time
import os
from datetime import datetime
import threading
import queue
import argparse
import csv
import json
from UR_Robot import UR_Robot
from real.camera_adapters import discover_cameras, make_camera
from real.data_paths import resolve_data_root
from real.guarded_teach import GuardedTeach
import sys
import select
import termios
import tty
# import signal
# import atexit
# import shutil

import cv2
from PIL import Image

class TeleopAndRecordNode(GuardedTeach, Node):
    """Single node handling teleoperation and data recording"""

    def __init__(self, num_cameras=2, save_path=None, control_mode='movej',
                 control_rate=10.0, servoj_lookahead=0.2, servoj_gain=150,
                 command_smoothing=0.25, save_commands=False,
                 camera_specs=None, save_depth=True,
                 gripper_control_mode='continuous', camera_preview=False,
                 gripper_backend='native', gripper_serial_port=None,
                 gripper_slave_id=9, gripper_baudrate=115200,
                 gripper_open_position=0, gripper_closed_position=255,
                 activate_gripper=False, gripper_speed=30, gripper_force=20, guarded_teach=False,
                 no_recording=False, touch_scale=1., gripper_enabled=True, touch_input_limit='pause',
                 teach_joint_range=None):
        super().__init__('teleop_and_record_node')
        self.guarded_teach = guarded_teach
        self.recording_enabled = not no_recording
        self.teach_touch_scale = touch_scale
        self.teach_input_limit = touch_input_limit
        self.teach_joint_range = (None if touch_input_limit == 'none' else
                                  [.15]*6 if teach_joint_range is None else list(teach_joint_range))
        self.gripper_enabled = gripper_enabled
        self.teach_lock = threading.RLock()
        self.teach_guard = self.teach_feedback = None

        self.camera_specs = (
            camera_specs if camera_specs is not None
            else [('realsense', None) for _ in range(num_cameras)]
        )
        self.num_cameras = len(self.camera_specs)
        self.save_depth = save_depth
        self.gripper_control_mode = gripper_control_mode
        self.gripper_options = dict(
            gripper_backend=gripper_backend, gripper_serial_port=gripper_serial_port,
            gripper_slave_id=gripper_slave_id, gripper_baudrate=gripper_baudrate,
            gripper_open_position=gripper_open_position,
            gripper_closed_position=gripper_closed_position,
            activate_gripper=activate_gripper)
        self.gripper_speed = gripper_speed
        self.gripper_force = gripper_force
        self.camera_preview_requested = camera_preview
        self.camera_preview_active = False
        self.camera_preview_timer = None
        self.preview_window_name = 'Teleop Camera Preview (Esc to close)'
        self.save_path = str(resolve_data_root(save_path))
        self.control_mode = control_mode
        self.control_rate = control_rate
        self.command_period = 1.0 / control_rate
        self.servoj_lookahead = servoj_lookahead
        self.servoj_gain = servoj_gain
        self.command_smoothing = command_smoothing
        self.smoothed_target_joints = None

        # Shared home joint configuration (degrees), converted once for robot commands.
        # self.home_position_deg = [83.09, -94.33, 77.51, -76.3, -90, 173]
        self.home_position_deg = [91.5930, -100.7203, 80.8329, -61.7706, -96.0506, -362.5276]
        self.home_position_rad = [np.deg2rad(angle) for angle in self.home_position_deg]
        self.command_log_file = None

        # Setup data directories
        self.setup_data_collection()

        # Initialize requested RealSense and/or Orbbec cameras.
        if self.num_cameras > 0:
            self.setup_cameras()
            self.get_logger().info(f'Camera setup complete. cameras_available={self.cameras_available}')
        else:
            self.cameras_available = False
            self.cameras = []
            self.get_logger().info('Running without cameras')

        # Initialize robot
        try:
            self.setup_robot()
        except BaseException:
            for camera in self.cameras:
                camera.stop()
            raise
        # ROS subscriptions
        self.phantom_sub = self.create_subscription(
            JointState,
            '/phantom/phantom/joint_states',
            self.phantom_callback,
            qos_profile_sensor_data
        )

        self.button_sub = self.create_subscription(
            Joy,
            '/phantom/phantom/button',
            self.button_callback,
            2
        )

        # State variables
        self.is_recording = not self.guarded_teach
        self.is_teleop_active = not self.guarded_teach
        self.latest_joints = None
        self.latest_action = None
        self.frame_count = 0
        self.grey_button_held = False
        self.white_button_held = False
        self.grey_button_prev = False
        self.white_button_prev = False
        self.both_buttons_prev = False
        self.last_gripper_step_time = 0.0
        self.gripper_step_interval = 0.12
        self.gripper_step_size = 8

        if self.guarded_teach:
            self.teach_actual_sub = self.create_subscription(
                JointState, '/ur3/actual_joint_states', self.teach_actual, qos_profile_sensor_data)
            self.create_timer(.05, self.teach_watchdog)
            if self.gripper_enabled and gripper_backend == 'usb_modbus':
                self.gripper_feedback_type = String
                self.gripper_feedback_pub = self.create_publisher(String, '/ur3/gripper_feedback', 1)
                self.create_timer(.1, self.teach_gripper_poll)
            readiness = 'robot and gripper' if self.gripper_enabled else 'robot (no gripper installed)'
            self.teach_status('PAUSED', f'operator must initialize {readiness} and press r; no automatic motion')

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
        if self.camera_preview_requested:
            if self.cameras_available:
                self.camera_preview_active = True
                self.camera_preview_timer = self.create_timer(
                    1.0 / 15.0, self.camera_preview_callback
                )
            else:
                self.get_logger().warn('Camera preview requested but no camera is available')

        self.get_logger().info('=' * 60)
        self.get_logger().info('Unified Teleoperation and Recording Node Started')
        self.get_logger().info(f'Cameras: {self.num_cameras} | Recording: {self.is_recording} | Teleoperation: {self.is_teleop_active}')
        self.get_logger().info(f'Robot control: {self.control_mode} at {self.control_rate:.1f} Hz')
        self.get_logger().info(f'Gripper control: {self.gripper_control_mode}' if self.gripper_enabled else 'Gripper disabled: arm-only operation')
        self.get_logger().info(f'Camera preview: {self.camera_preview_active}')
        self.get_logger().info(f'Data directory: {self.root_data_dir}')
        self.get_logger().info('-' * 60)
        self.get_logger().info('Keyboard Controls:')
        self.get_logger().info('  GUARDED: r/n=start following, s/f/q=pause, Ctrl+C=exit' if self.guarded_teach else '  s: Stop recording & return to home position')
        self.get_logger().info('  f: Pause only; preserve data' if self.guarded_teach else '  f: Forget episode (discard data) & return home')
        self.get_logger().info('  n: Start new episode (creates new folder)')
        self.get_logger().info('  r: Start following from current neutral' if self.guarded_teach else '  r: Resume recording in current episode')
        self.get_logger().info('  q: Pause; Ctrl+C: Exit program' if self.guarded_teach else '  q: Quit program')
        if save_commands:
            self.setup_command_logging()
        self.get_logger().info('=' * 60)

    def setup_command_logging(self):
        """Create one command log per run; joint values in URScript are radians."""
        directory = os.path.join(self.save_path, 'cmds')
        os.makedirs(directory, exist_ok=True)
        path = os.path.join(directory, datetime.now().strftime('%Y-%m-%d_%H-%M-%S_%f') + '.csv')
        self.command_log_file = open(path, 'x', newline='', buffering=1)
        self.command_log_writer = csv.writer(self.command_log_file)
        self.command_log_writer.writerow(['timestamp_unix_s', 'control_mode', 'urscript'])
        self.get_logger().info(f'Command log: {path}')

    def setup_robot(self):
        """Initialize UR robot connection and move to home position"""
        tcp_host_ip = os.environ.get('UR3_ROBOT_IP', '192.168.1.120')
        tcp_port = 30003
        ws = np.asarray([[0.2, 0.4], [0.3, 0.45], [0.1, 0.15]])

        self.get_logger().info(
            f'Connecting to robot at {tcp_host_ip} (commands: 30002, state: 30003)...')
        try:
            self.robot = UR_Robot(tcp_host_ip, tcp_port, ws,
                                  is_use_robotiq85=self.gripper_enabled, is_use_camera=False,
                                  allow_inactive_gripper=self.guarded_teach, **self.gripper_options)
            self.get_logger().info('✓ Robot connected successfully')
            if self.guarded_teach:
                self.get_logger().warning('Guarded teaching: connected only; no Home, gripper activation or opening')
                # This mode consumes fresh mirror feedback, not the legacy state socket.
                if getattr(self.robot, 'state_socket', None) is not None:
                    self.robot.state_socket.close()
                return

            # Move to home position on startup
            self.get_logger().info('Moving robot to home position...')

            try:
                # Move robot to home position
                self.robot.move_j(self.home_position_rad)

                # Open gripper fully (position 0 = fully open)
                if hasattr(self.robot, 'gripper'):
                    self.robot.gripper.move(0, self.gripper_speed, self.gripper_force)
                    self.get_logger().info('✓ Gripper opened fully')

                self.get_logger().info('✓ Robot at home position with gripper open')
            except Exception as e:
                self.get_logger().error(f'Failed to move to home position: {e}')
                self.robot.disconnect()
                raise

        except Exception as e:
            self.get_logger().error(f'Robot setup failed: {e}')
            raise

    def setup_cameras(self):
        """Initialize requested cameras and start their capture workers."""
        self.get_logger().info(f'Setting up {self.num_cameras} camera(s)...')
        self.cameras_available = False
        self.cameras = []
        available_by_type = {}
        claimed_serials = set()

        for index, (camera_type, requested_serial) in enumerate(self.camera_specs):
            name = f'camera_{index}'
            try:
                if camera_type not in available_by_type:
                    available_by_type[camera_type] = discover_cameras(camera_type)
                available = available_by_type[camera_type]

                if requested_serial is not None:
                    matching = [item for item in available if item['serial'] == requested_serial]
                    if not matching:
                        raise RuntimeError(
                            f'{camera_type} serial {requested_serial} is not connected'
                        )
                    serial = requested_serial
                else:
                    unclaimed = [
                        item for item in available
                        if (camera_type, item['serial']) not in claimed_serials
                    ]
                    if not unclaimed:
                        raise RuntimeError(f'no unclaimed {camera_type} camera is available')
                    serial = unclaimed[0]['serial']

                identity = (camera_type, serial)
                if identity in claimed_serials:
                    raise RuntimeError(f'{camera_type} serial {serial} was requested twice')

                camera = make_camera(camera_type, name, serial, self.save_depth)
                camera.start(
                    retry_callback=lambda attempt, total, error, camera_name=name: (
                        self.get_logger().warn(
                            f'{camera_name}: startup attempt {attempt}/{total} failed: '
                            f'{error}; releasing the device and retrying'
                        )
                    )
                )
                claimed_serials.add(identity)
                self.cameras.append(camera)
                if camera.startup_attempts_used > 1:
                    self.get_logger().info(
                        f'✓ {name}: recovered on startup attempt '
                        f'{camera.startup_attempts_used}'
                    )
                self.get_logger().info(
                    f'✓ {name}: {camera_type} {camera.model} serial={serial}'
                )
            except Exception as e:
                self.get_logger().error(f'Failed to initialize {name} ({camera_type}): {e}')

        self.cameras_available = bool(self.cameras)
        self.get_logger().info(
            f'{len(self.cameras)}/{self.num_cameras} requested camera(s) initialized'
        )

        metadata_path = os.path.join(self.root_data_dir, 'cameras.json')
        metadata = {
            'save_depth': self.save_depth,
            'depth_unit': 'millimeter',
            'requested': [
                {'type': camera_type, 'serial': serial}
                for camera_type, serial in self.camera_specs
            ],
            'active': [camera.metadata() for camera in self.cameras],
        }
        with open(metadata_path, 'w', encoding='utf-8') as metadata_file:
            json.dump(metadata, metadata_file, indent=2)

    def setup_data_collection(self):
        """Setup data directories"""
        now = datetime.now().strftime("%Y-%m-%d_%H-%M-%S")

        # Use the same resolved root as the launchers, CLI help and command log.
        self.root_data_dir = os.path.join(self.save_path, now)

        os.makedirs(self.root_data_dir, exist_ok=True)

        self.current_iteration = 0
        self.create_iteration_directories()
        metadata = dict(
            guarded_teach=self.guarded_teach, recording_enabled=self.recording_enabled,
            control_mode=self.control_mode, control_rate_hz=self.control_rate,
            touch_scale=self.teach_touch_scale, joint_range_rad=self.teach_joint_range,
            touch_input_limit=self.teach_input_limit,
            joint_mapping=('continuous relative joints' if self.teach_input_limit == 'none'
                           else 'wrapped relative joints'),
            gripper_present=self.gripper_enabled, gripper=dict(self.gripper_options,
                speed=self.gripper_speed, force=self.gripper_force,
                position_units='raw_encoder_0_255'),
            usb_poll_interval_s=.1, ros_domain_id=os.environ.get('ROS_DOMAIN_ID'))
        with open(os.path.join(self.root_data_dir, 'session_config.json'), 'x') as stream:
            json.dump(metadata, stream, indent=2)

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
                if self.save_depth:
                    depth_dir = os.path.join(iter_dir, f'camera_{i}_depth')
                    os.makedirs(depth_dir, exist_ok=True)
                    self.get_logger().info(f'Created directory: {depth_dir}')

    def start_keyboard_monitor(self):
        """Start keyboard monitoring thread after initial setup is complete"""
        if self.keyboard_thread is None:
            self.get_logger().info('=' * 60)
            self.get_logger().info('KEYBOARD MONITOR ACTIVATED')
            if self.guarded_teach:
                self.get_logger().info('Click this terminal, then press one key (no Enter):')
                self.get_logger().info('  r = Start following | s/f/q = Pause | n = New trial | Ctrl+C = Exit')
                self.get_logger().info(f'Dataset recording: {self.recording_enabled}; Touch scale: {self.teach_touch_scale:g}')
                self.get_logger().info('Relative joint range: disabled; continuous joint mapping' if self.teach_joint_range is None else
                                       f'Robot joint ranges (+/- deg): {[round(float(np.rad2deg(v)), 2) for v in self.teach_joint_range]}')
            else:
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

            # Discard input queued before the monitor is ready.
            termios.tcflush(sys.stdin, termios.TCIFLUSH)
            # Set terminal to raw mode for immediate key reading
            tty.setraw(sys.stdin.fileno())
            # Keep immediate key input while preserving readable log newlines.
            terminal_attributes = termios.tcgetattr(sys.stdin)
            terminal_attributes[1] |= termios.OPOST | termios.ONLCR
            termios.tcsetattr(sys.stdin, termios.TCSANOW, terminal_attributes)

            while self.keyboard_thread_running:
                # Check if there's input available
                if select.select([sys.stdin], [], [], 0.1)[0]:
                    key = sys.stdin.read(1).lower()
                    if self.guarded_teach:
                        self.teach_key(key)
                        if not self.keyboard_thread_running:
                            break
                        continue

                    if key == 's':
                        # Stop both recording and teleoperation
                        self.is_recording = False
                        self.is_teleop_active = False  # Stop robot control

                        self.get_logger().info('=' * 50)
                        self.get_logger().info(f'STOPPED - Episode {self.current_iteration}')
                        self.get_logger().info(f'Recording: OFF | Teleoperation: OFF')
                        self.get_logger().info(f'Frames saved: {self.frame_count}')
                        self.get_logger().info('Returning robot to home position...')


                        try:
                            # Move robot to home position
                            self.robot.move_j_fast(self.home_position_rad)
                            self.get_logger().info('✓ Robot returned to home position')

                            # Open gripper fully (position 0 = fully open)
                            if hasattr(self.robot, 'gripper'):
                                self.robot.gripper.move(0, self.gripper_speed, self.gripper_force)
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


                            try:
                                # Move robot to home position
                                self.robot.move_j(self.home_position_rad)
                                self.get_logger().info('✓ Robot returned to home position')

                                # Open gripper fully (position 0 = fully open)
                                if hasattr(self.robot, 'gripper'):
                                    self.robot.gripper.move(0, self.gripper_speed, self.gripper_force)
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
        if self.guarded_teach:
            return self.teach_phantom(msg)

        now = time.time()
        if hasattr(self, '_last_cb_time') and now - self._last_cb_time < self.command_period:
            return
        self._last_cb_time = now

        """Handle haptic device input and trigger saving"""
        if not self.is_teleop_active or len(msg.position) < 6:
            return

        # Transform haptic to robot joints
        # target_joints = [
        #     msg.position[0] + 1.5708,
        #     -1.0 * msg.position[1],
        #     1.5708 - msg.position[2],
        #     msg.position[4] + 1,
        #     msg.position[3] - 4.7124,
        #     1.0 * msg.position[5]-3.1416
        # ]
        target_joints = [
            msg.position[0] + 1.5708,
            -1.0 * msg.position[1],
            1.5708 - msg.position[2],
            msg.position[4] + 0.8,
            msg.position[3] - 4.7124,
            1.0 * msg.position[5]-3.1416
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
        try:
            current_state = self.robot.get_state()
        except TimeoutError:
            self.smoothed_target_joints = None
            self.get_logger().warning(
                'Robot state timed out; skipping control update (check state port 30003).',
                throttle_duration_sec=2.0)
            return
        current_joints = self.robot.parse_tcp_state_data(current_state, 'joint_data')

        # Get current pose (translation and rotation)
        current_pose = self.robot.parse_tcp_state_data(current_state, 'cartesian_info')

        # Move robot
        if self.control_mode == 'servoj':
            sent_command = self.robot.servo_j(
                command_joints,
                t=self.command_period,
                lookahead_time=self.servoj_lookahead,
                gain=self.servoj_gain
            )
        else:
            sent_command = self.robot.move_j_fast(command_joints)

        # Record successful sends independently of dataset recording and camera reads.
        if self.command_log_file is not None:
            self.command_log_writer.writerow([
                time.time(), self.control_mode, sent_command.rstrip('\n')
            ])

        try:
            current_state = self.robot.get_state()
        except TimeoutError:
            self.get_logger().warning(
                'Robot feedback timed out after command; skipping dataset sample.',
                throttle_duration_sec=2.0)
            return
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
                images, depth_images = self.capture_camera_images()
                save_data['images'] = images
                if self.save_depth:
                    save_data['depth_images'] = depth_images
                # Debug logging for first few frames
                if self.frame_count < 3:
                    self.get_logger().info(
                        f'Frame {self.frame_count}: Captured {len(images)} color and '
                        f'{len(depth_images)} depth images'
                    )

            # Queue for saving
            self.save_queue.put(save_data)

            self.frame_count += 1
            # No automatic episode switching - controlled by keyboard now

    def capture_camera_images(self):
        """Read cached frames without blocking the robot control callback."""
        if not self.cameras_available or self.num_cameras == 0:
            return {}, {}

        images = {}
        depth_images = {}
        for camera in self.cameras:
            frames = camera.get_latest_frames()
            if frames is None:
                self.get_logger().warn(f'No cached frame from {camera.name}')
                continue
            images[camera.name] = frames['color']
            if self.save_depth and frames['depth'] is not None:
                depth_images[f'{camera.name}_depth'] = frames['depth']

        return images, depth_images

    @staticmethod
    def depth_preview_image(depth_image, max_depth_mm=3000):
        """Convert a uint16 millimeter depth image to a BGR colormap."""
        valid = depth_image > 0
        clipped = np.clip(depth_image, 0, max_depth_mm)
        normalized = (clipped.astype(np.float32) * (255.0 / max_depth_mm)).astype(np.uint8)
        colored = cv2.applyColorMap(255 - normalized, cv2.COLORMAP_TURBO)
        colored[~valid] = 0
        return colored

    def camera_preview_callback(self):
        """Display cached camera frames without opening another camera pipeline."""
        if not self.camera_preview_active:
            return

        rows = []
        for camera in self.cameras:
            frames = camera.get_latest_frames()
            if frames is None:
                continue

            color = frames['color']
            target_width = 640
            target_height = max(1, round(color.shape[0] * target_width / color.shape[1]))
            color_panel = cv2.resize(color, (target_width, target_height))
            color_panel = color_panel.copy()
            cv2.putText(
                color_panel,
                f'{camera.name} {camera.camera_type} color',
                (10, 25),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.65,
                (255, 255, 255),
                2,
                cv2.LINE_AA,
            )

            if self.save_depth:
                depth = frames['depth']
                if depth is None:
                    depth_panel = np.zeros_like(color_panel)
                else:
                    depth_panel = self.depth_preview_image(depth)
                    depth_panel = cv2.resize(
                        depth_panel,
                        (target_width, target_height),
                        interpolation=cv2.INTER_NEAREST,
                    )
                cv2.putText(
                    depth_panel,
                    f'{camera.name} depth (0-3000 mm)',
                    (10, 25),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.65,
                    (255, 255, 255),
                    2,
                    cv2.LINE_AA,
                )
                rows.append(np.hstack((color_panel, depth_panel)))
            else:
                rows.append(color_panel)

        if not rows:
            return

        preview = np.vstack(rows)
        try:
            cv2.imshow(self.preview_window_name, preview)
            key = cv2.waitKey(1) & 0xFF
            if key == 27:
                self.close_camera_preview()
            elif cv2.getWindowProperty(
                self.preview_window_name, cv2.WND_PROP_VISIBLE
            ) < 1:
                self.close_camera_preview()
        except cv2.error as exc:
            self.get_logger().error(f'Camera preview disabled: {exc}')
            self.close_camera_preview()

    def close_camera_preview(self):
        """Close only the preview; camera capture and recording keep running."""
        self.camera_preview_active = False
        if self.camera_preview_timer is not None:
            self.camera_preview_timer.cancel()
            self.camera_preview_timer = None
        try:
            cv2.destroyWindow(self.preview_window_name)
            cv2.waitKey(1)
        except cv2.error:
            pass

    def save_worker(self):
        """Worker thread for saving data without blocking control"""
        self.get_logger().info('Save worker thread started')

        while self.save_thread_running or not self.save_queue.empty():
            try:
                # Get data from queue (blocks until available)
                data = self.save_queue.get(timeout=1.0)

                iter_dir = os.path.join(self.root_data_dir, str(data['iteration']))
                frame = data['frame']

                if 'teach_metadata' in data:
                    sync_dir = os.path.join(iter_dir, 'sync')
                    os.makedirs(sync_dir, exist_ok=True)
                    with open(os.path.join(sync_dir, f'{frame}.json'), 'w') as stream:
                        json.dump(data['teach_metadata'], stream)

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
                if 'images' in data:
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

                # Save uint16 depth images. Pixel values are distances in millimeters.
                if 'depth_images' in data:
                    for camera_name, depth_image in data['depth_images'].items():
                        if depth_image is not None:
                            try:
                                depth_path = os.path.join(iter_dir, camera_name, f'{frame}.png')
                                Image.fromarray(depth_image).save(depth_path, compress_level=1)
                                if frame == 0:
                                    self.get_logger().info(f'✓ First depth image saved to: {depth_path}')
                            except Exception as e:
                                self.get_logger().error(
                                    f'Failed to save depth image {camera_name}/frame_{frame}: {e}'
                                )

                # Log progress
                if frame % 10 == 0:
                    queue_size = self.save_queue.qsize()
                    self.get_logger().info(f'Saved frame {frame} (queue: {queue_size})')

            except queue.Empty:
                continue
            except Exception as e:
                self.get_logger().error(f'Save worker error: {e}')

    def button_callback(self, msg):
        if self.guarded_teach:
            with self.teach_lock:
                if self.is_teleop_active:
                    try:
                        self._button_callback_impl(msg)
                    except Exception as exc:
                        self.teach_pause(f'Gripper button command failed: {exc}')
            return
        self._button_callback_impl(msg)

    def _button_callback_impl(self, msg):
        """Handle button presses for gripper and recording control"""
        if self.guarded_teach and not self.is_teleop_active:
            return
        if len(msg.buttons) < 2:
            return

        grey_button = bool(msg.buttons[0])
        white_button = bool(msg.buttons[1])
        both_buttons = grey_button and white_button
        grey_pressed = grey_button and not self.grey_button_prev
        white_pressed = white_button and not self.white_button_prev

        self.grey_button_held = grey_button
        self.white_button_held = white_button

        # Both buttons: Toggle recording
        if both_buttons and not self.both_buttons_prev and self.recording_enabled:
            self.is_recording = not self.is_recording
            state = "ON" if self.is_recording else "OFF"
            self.get_logger().info(f'Recording: {state}')

        if not both_buttons:
            if self.gripper_control_mode == 'continuous':
                self.step_gripper_from_buttons(force_step=True)
            else:
                self.set_binary_gripper(grey_pressed, white_pressed)

        self.grey_button_prev = grey_button
        self.white_button_prev = white_button
        self.both_buttons_prev = both_buttons

    def gripper_hold_timer_callback(self):
        """Continuously move the gripper while one haptic button is held."""
        if self.gripper_control_mode != 'continuous':
            return
        if self.guarded_teach:
            with self.teach_lock:
                if self.is_teleop_active:
                    try:
                        self.step_gripper_from_buttons(force_step=False)
                    except Exception as exc:
                        self.teach_pause(f'Gripper hold command failed: {exc}')
            return
        if self.gripper_control_mode == 'continuous':
            self.step_gripper_from_buttons(force_step=False)

    def set_binary_gripper(self, close_pressed, open_pressed):
        """Send one fully-open or fully-closed command on a button press."""
        if not hasattr(self.robot, 'gripper') or close_pressed == open_pressed:
            return
        target = 255 if close_pressed else 0
        action = 'closing' if close_pressed else 'opening'
        self.robot.gripper.move(target, self.gripper_speed, self.gripper_force)
        self.get_logger().info(f'Gripper {action} (binary mode)')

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
        if self.guarded_teach:
            self.teach_pause('process exiting')
        self.get_logger().info('Starting node cleanup...')
        self.close_camera_preview()
        if self.command_log_file is not None:
            self.command_log_file.close()
            self.command_log_file = None

        # Cancel keyboard start timer if it's still pending
        if hasattr(self, 'keyboard_start_timer'):
            self.keyboard_start_timer.cancel()

        # Stop threads
        self.save_thread_running = False
        self.keyboard_thread_running = False

        # Wait for threads to finish
        if getattr(self, 'save_thread', None) is not None:
            self.save_thread.join(timeout=2.0)
        if getattr(self, 'keyboard_thread', None) is not None:
            self.keyboard_thread.join(timeout=2.0)

        # Restore terminal settings (double-check)
        if hasattr(self, 'old_settings') and self.old_settings:
            try:
                termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.old_settings)
                self.get_logger().info('Terminal settings restored in destroy_node')
            except Exception as e:
                self.get_logger().error(f'Failed to restore terminal in destroy_node: {e}')

        # Release the USB port even if pending recording writes cannot finish.
        if hasattr(self, 'robot'):
            try:
                try:
                    if self.gripper_enabled and self.gripper_options['gripper_backend'] == 'usb_modbus':
                        self.robot.gripper.stop()
                finally:
                    self.robot.disconnect()
            except Exception as e:
                self.get_logger().error(f'Robot/gripper cleanup failed: {e}')

        # Wait for queue to empty
        while not self.save_queue.empty():
            time.sleep(0.1)

        # Stop cameras if available
        if self.cameras_available:
            for camera in self.cameras:
                camera.stop()
            self.get_logger().info(f'Stopped {len(self.cameras)} camera(s)')

        self.get_logger().info('Node shutdown complete')
        super().destroy_node()


def parse_bool(value):
    normalized = value.strip().lower()
    if normalized in {'true', '1', 'yes', 'on'}:
        return True
    if normalized in {'false', '0', 'no', 'off'}:
        return False
    raise argparse.ArgumentTypeError('expected true or false')


def parse_camera_spec(value):
    camera_type, separator, serial = value.strip().partition(':')
    camera_type = camera_type.lower()
    if camera_type not in {'realsense', 'orbbec'}:
        raise argparse.ArgumentTypeError(
            'camera must be realsense[:serial] or orbbec[:serial]'
        )
    if separator and not serial:
        raise argparse.ArgumentTypeError('camera serial cannot be empty')
    return camera_type, serial or None


def main(args=None):
    # Parse command line arguments
    parser = argparse.ArgumentParser(description='Unified Teleoperation and Recording Node')
    parser.add_argument('--cameras', type=int, default=2, choices=[0, 1, 2, 3, 4],
                        help='Legacy RealSense count used when --camera is omitted (default: 2)')
    parser.add_argument('--camera', action='append', type=parse_camera_spec, default=None,
                        metavar='TYPE[:SERIAL]',
                        help='Camera to use; repeat for mixed/multiple cameras')
    parser.add_argument('--save-depth', type=parse_bool, default=True, metavar='true|false',
                        help='Save uint16 depth PNGs in millimeters (default: true)')
    parser.add_argument('--camera-preview', type=parse_bool, default=False,
                        metavar='true|false',
                        help='Show live cached color/depth images (default: false)')
    parser.add_argument('--gripper-control-mode', choices=['continuous', 'binary'],
                        default='continuous',
                        help='continuous stepping or one-press fully open/closed (default: continuous)')
    parser.add_argument('--gripper-backend', choices=['native', 'usb_modbus'], default='native',
                        help='UR controller socket or PC USB/RS485 (default: native)')
    parser.add_argument('--gripper-serial-port', help='USB /dev/serial/by-id/... path')
    parser.add_argument('--gripper-slave-id', type=int, default=9)
    parser.add_argument('--gripper-baudrate', type=int, default=115200)
    parser.add_argument('--gripper-open-position', type=int, default=0)
    parser.add_argument('--gripper-closed-position', type=int, default=255)
    parser.add_argument('--gripper-speed', type=int, default=30, help='Raw speed 0-255 (default: 30)')
    parser.add_argument('--gripper-force', type=int, default=20, help='Raw force 0-255 (default: 20)')
    parser.add_argument('--activate-gripper', action='store_true',
                        help='Explicitly activate an inactive gripper; may move the fingers')
    parser.add_argument('--save-path', type=str, default=None,
                        help=f'Custom data root (default: {resolve_data_root()})')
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
    parser.add_argument('--guarded-teach', action='store_true',
                        help='Operator-started neutral teaching; no automatic Home/open; bounded first trial')
    parser.add_argument('--no-gripper', action='store_true',
                        help='Control the arm without connecting to a physical gripper')
    parser.add_argument('--no-recording', action='store_true',
                        help='Guarded control only: disable dataset recording and button recording toggle')
    parser.add_argument('--touch-scale', type=float, default=1.,
                        help='Guarded relative joint gain in (0,1]; 1 gives one-to-one joint displacement')
    parser.add_argument('--touch-input-limit', choices=['pause', 'clamp', 'none'], default='pause',
                        help='Relative joint range policy: pause, clamp, or none (continuous joints without a relative range)')
    parser.add_argument('--teach-joint-range-deg', type=float, nargs='+', default=None,
                        help='Relative robot range: one angle for all joints, or six angles in UR joint order; default 8.59 deg')
    parser.add_argument('--save-commands', action='store_true',
                        help='Save sent commands to <save-path>/cmds/<timestamp>.csv (default: off)')
    parsed_args = parser.parse_args()
    joint_range = None if parsed_args.touch_input_limit == 'none' else [.15]*6
    if parsed_args.teach_joint_range_deg is not None:
        if parsed_args.touch_input_limit == 'none':
            parser.error('--teach-joint-range-deg cannot be combined with --touch-input-limit none')
        angles = parsed_args.teach_joint_range_deg
        if len(angles) not in (1, 6) or not all(0 < value <= 180 for value in angles):
            parser.error('--teach-joint-range-deg needs one or six finite angles in (0,180]')
        joint_range = [float(np.deg2rad(value)) for value in (angles*6 if len(angles) == 1 else angles)]
        if not parsed_args.guarded_teach:
            parser.error('--teach-joint-range-deg requires --guarded-teach')
    if parsed_args.no_gripper and parsed_args.activate_gripper:
        parser.error('--no-gripper cannot be combined with --activate-gripper')
    if not 0 < parsed_args.touch_scale <= 1:
        parser.error('--touch-scale must be finite and in (0,1]')
    if not parsed_args.guarded_teach and (parsed_args.no_recording or parsed_args.touch_scale != 1 or parsed_args.touch_input_limit != 'pause'):
        parser.error('--no-recording/--touch-scale/--touch-input-limit require --guarded-teach')
    if parsed_args.guarded_teach and (parsed_args.control_mode != 'servoj' or parsed_args.control_rate != 10):
        parser.error('--guarded-teach requires --control-mode servoj --control-rate 10')
    if parsed_args.guarded_teach and parsed_args.activate_gripper:
        parser.error('Guarded teaching does not activate the gripper; inspect and activate it separately')
    if parsed_args.control_rate <= 0:
        parser.error('--control-rate must be greater than 0')
    if not 0.0 < parsed_args.command_smoothing <= 1.0:
        parser.error('--command-smoothing must be greater than 0 and less than or equal to 1')
    if parsed_args.gripper_backend == 'usb_modbus' and not parsed_args.gripper_serial_port:
        parser.error('--gripper-serial-port is required for usb_modbus')
    if not 0 <= parsed_args.gripper_open_position < parsed_args.gripper_closed_position <= 255:
        parser.error('gripper endpoints must satisfy 0 <= open < closed <= 255')
    if not all(0 <= v <= 255 for v in (parsed_args.gripper_speed, parsed_args.gripper_force)):
        parser.error('gripper speed and force must be in [0,255]')
    if not 1 <= parsed_args.gripper_slave_id <= 247 or parsed_args.gripper_baudrate <= 0:
        parser.error('invalid gripper slave ID or baudrate')

    rclpy.init(args=args)

    node = TeleopAndRecordNode(
        num_cameras=parsed_args.cameras,
        save_path=parsed_args.save_path,
        control_mode=parsed_args.control_mode,
        control_rate=parsed_args.control_rate,
        servoj_lookahead=parsed_args.servoj_lookahead,
        servoj_gain=parsed_args.servoj_gain,
        command_smoothing=parsed_args.command_smoothing,
        save_commands=parsed_args.save_commands,
        camera_specs=parsed_args.camera,
        save_depth=parsed_args.save_depth,
        gripper_control_mode=parsed_args.gripper_control_mode,
        camera_preview=parsed_args.camera_preview,
        gripper_backend=parsed_args.gripper_backend,
        gripper_serial_port=parsed_args.gripper_serial_port,
        gripper_slave_id=parsed_args.gripper_slave_id,
        gripper_baudrate=parsed_args.gripper_baudrate,
        gripper_open_position=parsed_args.gripper_open_position,
        gripper_closed_position=parsed_args.gripper_closed_position,
        activate_gripper=parsed_args.activate_gripper,
        gripper_speed=parsed_args.gripper_speed,
        gripper_force=parsed_args.gripper_force,
        guarded_teach=parsed_args.guarded_teach,
        no_recording=parsed_args.no_recording,
        touch_scale=parsed_args.touch_scale,
        gripper_enabled=not parsed_args.no_gripper,
        touch_input_limit=parsed_args.touch_input_limit,
        teach_joint_range=joint_range
    )

    print("\n" + "="*60)
    print("UNIFIED TELEOPERATION AND RECORDING")
    print("="*60)
    print(f"Configuration:")
    camera_configuration = (
        parsed_args.camera if parsed_args.camera is not None
        else [('realsense', None) for _ in range(parsed_args.cameras)]
    )
    camera_labels = [
        camera_type + (f':{serial}' if serial else '')
        for camera_type, serial in camera_configuration
    ]
    print(f"  • Cameras: {', '.join(camera_labels) if camera_labels else 'none'}")
    print(f"  • Save depth: {parsed_args.save_depth}")
    print(f"  • Camera preview: {parsed_args.camera_preview}")
    print(f"  • Robot: UR3 at {node.robot.tcp_host_ip}")
    print(f"  • Control mode: {parsed_args.control_mode} at {parsed_args.control_rate:.1f} Hz")
    print(f"  • Gripper: {'Disabled (arm only)' if parsed_args.no_gripper else parsed_args.gripper_backend}")
    print(f"  • Command smoothing: {parsed_args.command_smoothing}")
    if parsed_args.control_mode == 'servoj':
        print(f"  • servoj: lookahead={parsed_args.servoj_lookahead}, gain={parsed_args.servoj_gain}")
    print(f"  • Dataset recording: {'Disabled' if parsed_args.no_recording else 'Enabled'}")
    print(f"  • Save path: {node.save_path}")
    print("\nArchitecture:")
    print("  • Single node for all operations")
    print("  • Configurable movej/servoj live teleoperation")
    print("  • Non-blocking saves via queue")
    print("  • Synchronized data collection")
    print("\nKeyboard Controls:")
    if parsed_args.guarded_teach:
        print("  GUARDED: r=start, n=new+start, s/f/q=pause, Ctrl+C=exit; no automatic Home/deletion")
    else:
        print("  • s: Stop recording & teleoperation, return to home")
        print("  • f: Forget episode (discard data) & return home")
    print("  • n: Start new episode (creates new folder)")
    print("  • r: Start following from current neutral" if parsed_args.guarded_teach else "  • r: Resume recording in current episode")
    print("  • q: Pause; Ctrl+C: Exit program" if parsed_args.guarded_teach else "  • q: Quit program")
    print("\nHaptic Controls:")
    print("  • Move device: Control robot")
    if parsed_args.no_gripper:
        print("  • Gripper buttons disabled: physical gripper removed")
    elif parsed_args.gripper_control_mode == 'continuous':
        print("  • Hold grey button: Close gripper continuously")
        print("  • Hold white button: Open gripper continuously")
    else:
        print("  • Press grey button: Close gripper fully")
        print("  • Press white button: Open gripper fully")
    print("  • Both buttons: Toggle recording" if not parsed_args.no_recording else "  • Recording disabled for this control test")
    print("="*60 + "\n")

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        print("\nShutting down...")
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
