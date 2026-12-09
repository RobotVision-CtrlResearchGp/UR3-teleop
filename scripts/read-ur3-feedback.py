"""Record actual UR3 joints; optionally publish to the Isaac mirror input."""
import argparse
import csv
from datetime import datetime
import json
import math
from pathlib import Path
import signal
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from real.ur3_feedback import FeedbackReader, JOINT_NAMES, rotvec_quaternion


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host', default='192.168.1.120')
    parser.add_argument('--port', type=int, choices=(30013, 30003), default=30013)
    parser.add_argument('--seconds', type=float, default=10., help='0: stream until Ctrl+C')
    parser.add_argument('--ros', action='store_true', help='Publish /ur3/actual_joint_states')
    parser.add_argument('--csv', type=Path, help='New CSV path; never overwrites an existing file')
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or args.seconds < 0:
        parser.error('--seconds must be finite and nonnegative')
    output = args.csv or ROOT / '.runtime/feedback' / (datetime.now().strftime('%Y%m%d-%H%M%S-%f') + '.csv')
    output.parent.mkdir(parents=True, exist_ok=True)
    node = None
    def stop_reader(signum, frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, stop_reader)
    count, first, last, last_print = 0, None, None, 0.
    print(f'Receive-only UR3 feedback {args.host}:{args.port}; CSV={output}', flush=True)
    try:
        if args.ros:
            import rclpy
            from rclpy.qos import QoSProfile, ReliabilityPolicy
            from sensor_msgs.msg import JointState
            from geometry_msgs.msg import PoseStamped
            rclpy.init()
            node = rclpy.create_node('ur3_readonly_feedback')
            pub = node.create_publisher(JointState, '/ur3/actual_joint_states',
                                       QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
            tcp_pub = node.create_publisher(PoseStamped, '/ur3/actual_tcp_pose',
                                           QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        with output.open('x', newline='') as stream, FeedbackReader(args.host, args.port) as reader:
            writer = csv.writer(stream)
            writer.writerow(['received_unix_s', 'received_monotonic_s', 'controller_time_s']
                            + [f'{n}_actual_rad' for n in JOINT_NAMES]
                            + [f'{n}_velocity_rad_s' for n in JOINT_NAMES]
                            + [f'{n}_controller_target_rad' for n in JOINT_NAMES]
                            + ['tcp_x_m', 'tcp_y_m', 'tcp_z_m', 'tcp_rx_rad', 'tcp_ry_rad', 'tcp_rz_rad'])
            start = time.monotonic()
            while args.seconds == 0 or time.monotonic() - start < args.seconds:
                sample = reader.read()
                writer.writerow([sample.received_unix, sample.received_monotonic, sample.controller_time,
                                 *sample.positions, *sample.velocities, *sample.targets,
                                 *(sample.tcp_pose if sample.tcp_pose is not None else ['']*6)])
                first = sample if first is None else first
                last = sample
                count += 1
                if node is not None:
                    msg = JointState()
                    stamp_ns = round(sample.received_unix * 1e9)
                    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp_ns, 1000000000)
                    msg.name, msg.position, msg.velocity = list(JOINT_NAMES), list(sample.positions), list(sample.velocities)
                    pub.publish(msg)
                    if sample.tcp_pose is not None:
                        pose = PoseStamped()
                        pose.header.stamp = msg.header.stamp
                        # UR controller base frame, not the ROS URDF base_link.
                        pose.header.frame_id = 'base'
                        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = sample.tcp_pose[:3]
                        (pose.pose.orientation.x, pose.pose.orientation.y,
                         pose.pose.orientation.z, pose.pose.orientation.w) = rotvec_quaternion(sample.tcp_pose[3:])
                        tcp_pub.publish(pose)
                    rclpy.spin_once(node, timeout_sec=0.)
                if sample.received_monotonic - last_print >= 1:
                    print('q actual (deg): ' + ', '.join(f'{math.degrees(q):.2f}' for q in sample.positions), flush=True)
                    stream.flush()
                    last_print = sample.received_monotonic
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
            rclpy.shutdown()
        if count:
            span = last.controller_time - first.controller_time
            report = dict(samples=count, controller_span_s=span,
                          observed_hz=(count-1)/span if span > 0 else None,
                          last_positions_rad=last.positions, csv=str(output),
                          last_tcp_pose_m_rotvec_rad=last.tcp_pose,
                          source=f'{args.host}:{args.port}', receive_only=True)
            output.with_suffix('.json').write_text(json.dumps(report, indent=2))
            print(json.dumps(report, indent=2), flush=True)


if __name__ == '__main__':
    main()
