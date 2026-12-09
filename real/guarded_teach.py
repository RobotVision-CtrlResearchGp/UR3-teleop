"""Opt-in, operator-started first-trial teaching; no automatic homing/activation."""
import json
import math
import os
import socket
import time

from real.teach_guard import NeutralTeachGuard, finite_six
from sim.mapping import map_touch, UR_NAMES


class GuardedTeach:
    def teach_publish_gripper(self, state=None, error=None):
        """Publish measured USB feedback from its sole owner, never a target."""
        publisher = getattr(self, 'gripper_feedback_pub', None)
        if publisher is None:
            return
        payload = dict(schema=1, observed_unix=time.time(), valid=error is None,
                       source='usb_modbus', units='raw_encoder_0_255', error=error,
                       open_position=self.gripper_options['gripper_open_position'],
                       closed_position=self.gripper_options['gripper_closed_position'])
        payload['link'] = dict(getattr(self.robot.gripper, 'communication_stats', {}))
        payload['status_read_s'] = getattr(self.robot.gripper, 'last_status_read_s', None)
        if state is not None:
            payload.update(actual_position=state.actual_position,
                           requested_position=state.requested_position,
                           ready=state.ready, fault=state.fault, go_to=state.go_to)
        publisher.publish(self.gripper_feedback_type(data=json.dumps(payload)))

    def teach_gripper_poll(self):
        """Read USB status even while paused; never activate or replay a move."""
        with self.teach_lock:
            previous_error = getattr(self, 'usb_gripper_error', None)
            first_status = not hasattr(self, 'usb_gripper_status')
            previous_crc = getattr(self, 'usb_gripper_status', {}).get('link', {}).get('crc_errors', 0)
            state = None
            try:
                state = self.robot.gripper.read_status()
                self.usb_gripper_status = dict(
                    ready=state.ready, fault=state.fault,
                    actual_position=state.actual_position, go_to=state.go_to,
                    link=dict(getattr(self.robot.gripper, 'communication_stats', {})),
                    status_read_s=getattr(self.robot.gripper, 'last_status_read_s', None))
                if not state.ready:
                    raise RuntimeError(f'USB gripper not ready: {self.usb_gripper_status}')
                self.teach_publish_gripper(state)
                self.usb_gripper_error = None
                recovered_crc = self.usb_gripper_status['link'].get('crc_errors', 0) > previous_crc
                if recovered_crc:
                    self.get_logger().warning('USB CRC frame rejected; fresh status obtained by bounded read-only retry; '
                                              f'link={self.usb_gripper_status["link"]}')
                if not self.is_teleop_active and (previous_error is not None or first_status or recovered_crc):
                    self.teach_status('PAUSED', getattr(self, 'teach_pause_reason', None) or
                                      'USB gripper communication ready; press r to recheck and start')
            except Exception as exc:
                self.usb_gripper_error = f'{type(exc).__name__}: {exc}'
                self.teach_publish_gripper(state, self.usb_gripper_error)
                if self.is_teleop_active or previous_error != self.usb_gripper_error:
                    self.teach_pause(f'USB gripper feedback error: {self.usb_gripper_error}')

    def teach_status(self, state, reason=''):
        path = os.path.join(self.root_data_dir, 'operator_status.json')
        with open(path+'.tmp', 'w') as stream:
            json.dump(dict(state=state, reason=reason, episode=self.current_iteration,
                           frames=self.frame_count, observed_unix=time.time(),
                           arm_command_link=getattr(self.robot.cmd_socket, 'communication_stats', {}),
                           usb_gripper=getattr(self, 'usb_gripper_status', None),
                           usb_gripper_error=getattr(self, 'usb_gripper_error', None)), stream, indent=2)
        os.replace(path+'.tmp', path)

    def teach_actual(self, msg):
        try:
            lookup = dict(zip(msg.name, msg.position))
            values = finite_six([lookup[n] for n in UR_NAMES])
            stamp = msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
            if not 0 <= time.time()-stamp < .30:
                return
            self.teach_feedback = (values, time.monotonic(), stamp)
        except (ValueError, KeyError):
            return

    def teach_pause(self, reason):
        with self.teach_lock:
            was_active = self.is_teleop_active
            self.is_teleop_active = self.is_recording = False
            self.grey_button_held = self.white_button_held = False
            self.teach_guard = None
            self.teach_pause_reason = reason
            self.teach_status('PAUSED', reason)
            if was_active:
                # Best-effort software stop request; hardware e-stop remains
                # independent. Delivery is not proof of physical standstill.
                try:
                    self.robot.stop_j()
                    if self.command_log_file is not None:
                        self.command_log_writer.writerow([time.time(), 'stopj', 'stopj(0.5)'])
                except Exception as exc:
                    self.get_logger().error(f'Arm stop request failed: {exc}; use hardware stop')
                # Attempt each actuator independently, even if the arm socket failed.
                if hasattr(self.robot, 'gripper'):
                    try:
                        if self.gripper_options.get('gripper_backend') == 'usb_modbus':
                            self.robot.gripper.stop()
                        else:
                            self.robot.gripper._set_var(self.robot.gripper.GTO, 0)
                    except Exception as exc:
                        self.get_logger().error(f'Gripper stop request failed: {exc}; inspect hardware')
            self.teach_status('PAUSED', reason)
            self.get_logger().warning(f'TEACH PAUSED: {reason}')

    def teach_key(self, key):
        with self.teach_lock:
            if key in ('s', 'f', 'q', '\x03'):
                action = 'quit' if key == '\x03' else 'pause'
                label = 'Ctrl+C' if key == '\x03' else key
                self.teach_pause(f'operator {action} ({label}); no automatic Home or data deletion')
                if key == 'q':
                    self.get_logger().info('q paused following; terminal stays open. r=start, Ctrl+C=exit.')
                if key == '\x03':
                    self.keyboard_thread_running = False
                    import rclpy
                    rclpy.shutdown()
                return
            if key not in ('r', 'n') or self.is_teleop_active:
                return
            try:
                if self.teach_feedback is None or time.monotonic()-self.teach_feedback[1] > .30:
                    raise RuntimeError('No fresh mirrored actual joints; check ur3-mirror service')
                with socket.create_connection((self.robot.tcp_host_ip, 29999), timeout=2.) as sock:
                    sock.settimeout(2.)
                    stream = sock.makefile('rwb', buffering=0)
                    stream.readline()
                    for question, expected in (('robotmode', 'RUNNING'), ('safetymode', 'NORMAL'),
                                                ('running', 'false')):
                        stream.write((question+'\n').encode())
                        result = stream.readline().decode().strip()
                        if expected not in result:
                            raise RuntimeError(f'{question}: {result}')
                if self.gripper_enabled and not self.robot.gripper.is_active():
                    raise RuntimeError('Gripper not ready: inspect and activate separately before pressing r; '
                                       'no reset or activation was sent')
                if key == 'n':
                    self.current_iteration += 1
                    self.frame_count = 0
                    self.create_iteration_directories()
                self.teach_guard = None
                self.teach_limit_notified = False
                self.teach_started = self.teach_last_input = time.monotonic()
                self.is_teleop_active = True
                self.is_recording = self.recording_enabled
                self.teach_pause_reason = None
                self.teach_status('ARMED', 'next fresh Touch sample establishes neutral; 30-second trial')
                self.get_logger().warning(
                    f'TEACH ARMED: neutral first; Touch scale={self.teach_touch_scale:g}; '
                    f'input limit={self.teach_input_limit}; '
                    f'robot range deg={None if self.teach_joint_range is None else [round(math.degrees(v), 2) for v in self.teach_joint_range]}; '
                    f'<=0.1 rad/s, 30 s maximum; recording={self.is_recording}')
            except Exception as exc:
                self.teach_pause(f'Cannot arm: {exc}')

    def teach_watchdog(self):
        with self.teach_lock:
            if not self.is_teleop_active:
                return
            now = time.monotonic()
            if now-self.teach_started > 30.:
                self.teach_pause('30-second first trial finished; inspect before explicit r/n rearm')
            elif now-self.teach_last_input > .30:
                self.teach_pause('Touch input stale')
            elif self.teach_feedback is None or now-self.teach_feedback[1] > .30:
                self.teach_pause('Actual joint feedback stale')

    def teach_phantom(self, msg):
        with self.teach_lock:
            if not self.is_teleop_active:
                return
            try:
                mapped = map_touch(msg.position, msg.name)
                stamp = msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
                if not 0 <= time.time()-stamp < .30:
                    raise ValueError('Touch message timestamp stale')
                now = time.monotonic()
                self.teach_last_input = now
                if self.teach_feedback is None or now-self.teach_feedback[1] > .30:
                    raise ValueError('Actual feedback stale')
                measured, _, measured_stamp = self.teach_feedback
                if self.teach_guard is None:
                    self.teach_guard = NeutralTeachGuard(mapped, measured, now, self.teach_touch_scale,
                                                        self.teach_input_limit, self.teach_joint_range)
                    reference = dict(touch_mapped=mapped, measured_joints=measured,
                                     observed_unix=time.time(), mode='relative joint neutral',
                                     touch_scale=self.teach_touch_scale,
                                     input_limit=self.teach_input_limit,
                                     mapping=('continuous relative joints' if self.teach_input_limit == 'none'
                                              else 'wrapped relative joints'),
                                     limits=dict(joint_delta_rad=self.teach_joint_range,
                                                 measured_margin_rad=None if self.teach_joint_range is None else .05,
                                                 tracking_gap_rad=.08,
                                                 speed_rad_s=.1, duration_s=30, stale_s=.30))
                    path = os.path.join(self.root_data_dir, str(self.current_iteration), 'teach_reference.json')
                    with open(path, 'w') as stream:
                        json.dump(reference, stream, indent=2)
                    self.teach_status('READY', 'neutral captured; no initial motion command')
                    return
                if now-self.teach_guard.last_time < self.command_period:
                    return
                if self.save_queue.qsize() >= 20:
                    raise ValueError('Recording queue behind; pause instead of dropping teaching data')
                command = self.teach_guard.step(mapped, measured, now)
                if self.teach_guard.limited_joints and not self.teach_limit_notified:
                    names = ', '.join(UR_NAMES[i] for i in self.teach_guard.limited_joints)
                    self.get_logger().warning(
                        f'Touch target clamped at configured joint bounds: {names}; '
                        'following remains active. s=pause, reposition Touch, then r=new neutral.')
                    self.teach_limit_notified = True
                images, depths, camera_times = {}, {}, {}
                # -1 explicitly marks an absent gripper, outside its 0..255 range.
                if not self.gripper_enabled:
                    grip = -1
                elif self.gripper_options.get('gripper_backend') == 'usb_modbus':
                    grip = self.robot.gripper.require_ready().actual_position
                else:
                    grip = self.robot.gripper.get_current_position()
                if self.is_recording:
                    for camera in self.cameras:
                        frames = camera.get_latest_frames()
                        if (frames is None or frames['depth'] is None or
                                not 0 <= time.time()-frames['timestamp'] < .30):
                            raise ValueError(f'{camera.name}: camera frame missing/stale')
                        images[camera.name] = frames['color'].copy()
                        depths[camera.name+'_depth'] = frames['depth'].copy()
                        camera_times[camera.name] = frames['timestamp']
                    if len(images) != self.num_cameras:
                        raise ValueError('Missing configured camera')
                # USB recovery/camera work must not turn an earlier fresh sample
                # into a stale motion command. Recheck the samples actually used.
                if (time.time()-stamp >= .30 or time.time()-measured_stamp >= .30
                        or time.monotonic()-self.teach_feedback[1] >= .30):
                    raise ValueError('Input/actual feedback became stale during gripper or camera I/O')
                sent_at = time.time()
                sent = self.robot.servo_j(command, t=self.command_period,
                                           lookahead_time=self.servoj_lookahead, gain=self.servoj_gain)
                if self.command_log_file is not None:
                    self.command_log_writer.writerow([sent_at, 'servoj', sent.rstrip('\n')])
                if self.is_recording:
                    self.save_queue.put(dict(iteration=self.current_iteration, frame=self.frame_count,
                                             joints=list(measured), action=command, gripper=grip,
                                             timestamp=sent_at, images=images, depth_images=depths,
                                             teach_metadata=dict(touch_unix=stamp, measured_unix=measured_stamp,
                                                                 command_unix=sent_at, touch=list(msg.position),
                                                                 joints=list(measured), action=command, gripper=grip,
                                                                 gripper_present=self.gripper_enabled,
                                                                 input_limited_joints=list(self.teach_guard.limited_joints),
                                                                 camera_unix=camera_times)))
                    self.frame_count += 1
                    self.teach_status('RECORDING')
                else:
                    limited = self.teach_guard.limited_joints
                    self.teach_status('FOLLOWING_LIMITED' if limited else 'FOLLOWING',
                                      'Touch target clamped at robot bound' if limited else '')
            except Exception as exc:
                self.teach_pause(f'Control/recording error: {exc}')
