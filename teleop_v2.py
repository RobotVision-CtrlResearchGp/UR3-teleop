#!/usr/bin/env python3
"""UR3 + Geomagic Touch teleoperation v2.0 CLI (default offline self-test; --mode hardware for the real robot)."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from teleop_v2.runner import (  # noqa: E402
    refuse_uncalibrated_hardware_cli,
    run_hardware_mode,
    run_offline_selftest,
    run_shadow_mode,
)
from teleop_v2 import __version__  # noqa: E402
from teleop_v2.config import MAX_ROUND_DURATION_S  # noqa: E402


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description=(
            "Modular UR3 + Geomagic Touch teleoperation v2. "
            "Default mode is an offline self-test with fake backends (no ROS, no hardware); "
            "use --mode hardware for the real UR3 (see TELEOP_V2.md)."
        )
    )
    parser.add_argument("--version", action="version", version=f"teleop_v2 {__version__}")
    parser.add_argument(
        "--mode",
        choices=("offline", "shadow", "hardware"),
        default="offline",
        help="Execution mode (default: offline). Hardware mode requires TTY + verified CalibrationManifest.",
    )
    parser.add_argument(
        "--target-mode",
        choices=("pose_6d", "relative_joint"),
        default="pose_6d",
        help="Target source mode (default: pose_6d coupled 6D pose mapping).",
    )
    parser.add_argument(
        "--duration-s",
        type=float,
        default=2.0,
        help=f"Single-round duration in seconds (default: 2.0 offline, max {MAX_ROUND_DURATION_S:g}).",
    )
    parser.add_argument(
        "--output-root",
        type=Path,
        default=ROOT / ".runtime" / "rewrite-v2" / "runs",
        help="Output directory for offline/shadow/hardware evidence and telemetry.",
    )
    parser.add_argument(
        "--calibration",
        type=Path,
        default=None,
        help="Path to verified CalibrationManifest JSON (required for calibrated shadow or hardware mode).",
    )
    parser.add_argument(
        "--max-future-skew-s",
        type=float,
        default=0.0,
        help=(
            "Optional future wall-clock timestamp tolerance in [0.0, 0.05] seconds for multi-host "
            "ROS shadow/hardware mode (default: 0.0; multi-host requires NTP/chrony sync)."
        ),
    )
    parser.add_argument("--host", default="192.168.1.120", help="UR3 CB3 IP address (hardware mode).")
    parser.add_argument("--position-scale", type=float, default=1.0, help="Fixed 6D translation scale in (0, 3.0].")
    parser.add_argument(
        "--ballistic",
        action="store_true",
        help="Enable mouse-like velocity-adaptive 6D translation scaling (slow=fine grasp, fast=wide reach).",
    )
    parser.add_argument(
        "--min-position-scale",
        type=float,
        default=0.6,
        help="Ballistic fine-motion scale at <= --ballistic-low-speed (default: 0.6).",
    )
    parser.add_argument(
        "--max-position-scale",
        type=float,
        default=2.5,
        help="Ballistic fast-reach scale at >= --ballistic-high-speed (default: 2.5).",
    )
    parser.add_argument(
        "--ballistic-low-speed",
        type=float,
        default=0.025,
        help="Touch speed (m/s) below which --min-position-scale applies (default: 0.025 = 25 mm/s).",
    )
    parser.add_argument(
        "--ballistic-high-speed",
        type=float,
        default=0.14,
        help="Touch speed (m/s) above which --max-position-scale applies (default: 0.14 = 140 mm/s).",
    )
    parser.add_argument(
        "--z-scale",
        type=float,
        default=1.5,
        help="Anchor-relative linear Z scale in --ballistic mode (default: 1.5; prevents upward drift so z=0 is always reachable).",
    )
    parser.add_argument("--joint-scale", type=float, default=0.5, help="Relative joint scale in (0, 1.0].")
    parser.add_argument(
        "--max-velocity",
        type=float,
        default=0.1,
        help="Ruckig max joint velocity in rad/s (default: 0.1, safety cap: 1.50).",
    )
    parser.add_argument("--max-acceleration", type=float, default=0.3, help="Ruckig max joint acceleration rad/s^2.")
    parser.add_argument("--max-jerk", type=float, default=1.0, help="Ruckig max joint jerk rad/s^3.")
    parser.add_argument("--lookahead-s", type=float, default=0.1, help="CB3 servoJ lookahead_time in [0.03, 0.2] s.")
    parser.add_argument("--gain", type=int, default=300, help="CB3 servoJ gain in [100, 2000].")
    parser.add_argument(
        "--watchdog-hz",
        type=float,
        default=2.0,
        help="CB3 RTDE watchdog frequency in Hz (default: 2.0 -> 500 ms so servoStop(2.0) completes cleanly).",
    )
    parser.add_argument(
        "--stop-decel",
        type=float,
        default=3.5,
        help="CB3 servoStop deceleration in [0.5, 4.0] rad/s^2 (default: 3.5).",
    )
    parser.add_argument(
        "--gripper-port",
        default=None,
        help="USB Modbus gripper serial path (omit for arm-only hardware test; never auto-activates).",
    )
    parser.add_argument("--gripper-open-position", type=int, default=3)
    parser.add_argument("--gripper-closed-position", type=int, default=227)
    parser.add_argument("--gripper-speed", type=int, default=30)
    parser.add_argument("--gripper-force", type=int, default=20)
    parser.add_argument(
        "--gripper-mode",
        choices=("hold_force", "continuous", "binary"),
        default="hold_force",
        help=(
            "Gripper button mode (default: hold_force -> hold grey to close with Robotiq gOBJ==2 force auto-stop "
            "and release-to-halt in free air; tap white to fully open)."
        ),
    )
    parser.add_argument(
        "--camera",
        action="append",
        default=[],
        help="Optional camera TYPE:SERIAL (repeatable, e.g. --camera realsense:922612070843).",
    )
    parser.add_argument(
        "--with-depth",
        action="store_true",
        help="Enable RealSense depth stream, software depth-to-color alignment, and *_depth.npy recording (off by default for RGB-only performance).",
    )
    parser.add_argument(
        "--record-hz",
        type=float,
        default=10.0,
        help="Aligned action+image recording rate in Hz in (0, 125] (default: 10.0; 25.0 divides 125 Hz evenly).",
    )
    parser.add_argument("--no-recording", action="store_true", help="Disable async telemetry/camera disk recording.")
    parser.add_argument("--require-dual-realsense", action="store_true",
                        help="Require two different RealSense serials; fail instead of silently using one camera.")
    parser.add_argument("--camera-mode", choices=("auto", "single", "dual"), default="auto",
                        help="auto accepts configured cameras; single requires one; dual requires two RealSense cameras.")
    parser.add_argument("--api-port", type=int, default=None,
                        help="Optional localhost-only backend port (e.g. 8765); no frontend or motion-start API.")
    parser.add_argument(
        "--state-udp-port",
        type=int,
        default=18765,
        help="Loopback UDP port streaming 125 Hz teleop/arm/gripper state for decoupled collectors (0 to disable, default: 18765).",
    )
    parser.add_argument("--local-preview", action="store_true",
                        help="Show camera(s) in a read-only native window on the server desktop; no browser/streaming required.")
    parser.add_argument("--manual-capture", action="store_true",
                        help="After local r starts motion, wait for capture_start API before saving (preview continues).")
    parser.add_argument(
        "--ready-joints",
        default="67.6,-94.0,104.6,-100.7,-89.9,-22.1",
        help=(
            "6 comma-separated UR3 joint angles (deg) for explicit 'g yes' ready-pose move in hardware PAUSED menu "
            "(default: 67.6,-94.0,104.6,-100.7,-89.9,-22.1 -> TCP=[0,-300,+100]mm straight down)."
        ),
    )
    return parser


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    if not (0.0 < args.duration_s <= MAX_ROUND_DURATION_S):
        parser.error(f"--duration-s must be in (0, {MAX_ROUND_DURATION_S:g}] seconds")
    if not (0.0 <= args.max_future_skew_s <= 0.05):
        parser.error("--max-future-skew-s must be in [0.0, 0.05] seconds")
    if not (0.0 < args.record_hz <= 125.0):
        parser.error("--record-hz must be in (0, 125.0] Hz")
    if args.api_port is not None and not 0 <= args.api_port <= 65535:
        parser.error("--api-port must be in 0..65535")
    if not 0 <= args.state_udp_port <= 65535:
        parser.error("--state-udp-port must be in 0..65535")
    if args.manual_capture and (args.api_port is None or args.no_recording):
        parser.error("--manual-capture requires --api-port and recording enabled")
    if args.mode != "hardware" and (args.api_port is not None or args.require_dual_realsense or args.manual_capture or args.camera_mode != "auto" or args.local_preview):
        parser.error("Live API/dual-camera options require --mode hardware; offline test does not open devices")

    if args.mode == "offline":
        try:
            summary = run_offline_selftest(
                output_root=args.output_root,
                target_mode=args.target_mode,
                duration_s=args.duration_s,
            )
        except Exception as exc:
            print(f"ERROR: offline run failed: {type(exc).__name__}: {exc}", file=sys.stderr, flush=True)
            return 1
        print(json.dumps(summary, indent=2), flush=True)
        ok = (
            summary["final_state"] == "PAUSED"
            and summary["fault_reason"] is None
            and not summary.get("stop_unconfirmed")
            and summary.get("recorder_health_error") is None
            and not summary.get("cleanup_errors")
        )
        if not ok:
            print(
                f"ERROR: offline run ended unhealthy (state={summary['final_state']}, "
                f"fault={summary['fault_reason']}, stop_unconfirmed={summary.get('stop_unconfirmed')}, "
                f"recorder_error={summary.get('recorder_health_error')}, "
                f"cleanup_errors={summary.get('cleanup_errors')})",
                file=sys.stderr,
                flush=True,
            )
        return 0 if ok else 1

    if args.mode == "shadow":
        try:
            summary = run_shadow_mode(
                output_root=args.output_root,
                target_mode=args.target_mode,
                duration_s=args.duration_s,
                calibration_path=args.calibration,
                max_future_skew_s=args.max_future_skew_s,
                position_scale=args.position_scale,
                ballistic_scaling=args.ballistic,
                min_position_scale=args.min_position_scale,
                max_position_scale=args.max_position_scale,
                ballistic_low_speed_m_s=args.ballistic_low_speed,
                ballistic_high_speed_m_s=args.ballistic_high_speed,
                ballistic_z_linear_scale=args.z_scale,
                max_velocity_rad_s=args.max_velocity,
                max_acceleration_rad_s2=args.max_acceleration,
                max_jerk_rad_s3=args.max_jerk,
            )
        except Exception as exc:
            print(f"ERROR: shadow run failed: {type(exc).__name__}: {exc}", file=sys.stderr, flush=True)
            return 1
        print(json.dumps(summary, indent=2), flush=True)
        ok = (
            summary.get("final_state") != "FAULT"
            and summary.get("fault_reason") is None
            and not summary.get("stop_unconfirmed")
            and summary.get("recorder_health_error") is None
            and not summary.get("cleanup_errors")
        )
        if not ok:
            print(
                f"ERROR: shadow run ended unhealthy (state={summary.get('final_state')}, "
                f"fault={summary.get('fault_reason')}, stop_unconfirmed={summary.get('stop_unconfirmed')}, "
                f"recorder_error={summary.get('recorder_health_error')}, "
                f"cleanup_errors={summary.get('cleanup_errors')})",
                file=sys.stderr,
                flush=True,
            )
        return 0 if ok else 1

    try:
        summary = run_hardware_mode(
            output_root=args.output_root,
            calibration_path=args.calibration,
            host=args.host,
            target_mode=args.target_mode,
            duration_s=args.duration_s,
            position_scale=args.position_scale,
            ballistic_scaling=args.ballistic,
            min_position_scale=args.min_position_scale,
            max_position_scale=args.max_position_scale,
            ballistic_low_speed_m_s=args.ballistic_low_speed,
            ballistic_high_speed_m_s=args.ballistic_high_speed,
            ballistic_z_linear_scale=args.z_scale,
            joint_scale=args.joint_scale,
            max_velocity_rad_s=args.max_velocity,
            max_acceleration_rad_s2=args.max_acceleration,
            max_jerk_rad_s3=args.max_jerk,
            lookahead_s=args.lookahead_s,
            gain=args.gain,
            watchdog_hz=args.watchdog_hz,
            stop_decel_rad_s2=args.stop_decel,
            max_future_skew_s=args.max_future_skew_s,
            gripper_port=args.gripper_port,
            gripper_open_position=args.gripper_open_position,
            gripper_closed_position=args.gripper_closed_position,
            gripper_speed=args.gripper_speed,
            gripper_force=args.gripper_force,
            gripper_mode=args.gripper_mode,
            camera_specs=tuple(args.camera),
            save_depth=args.with_depth,
            record_hz=args.record_hz,
            recording_enabled=not args.no_recording,
            ready_joints_deg=tuple(float(x.strip()) for x in args.ready_joints.split(",")),
            require_dual_realsense=args.require_dual_realsense,
            camera_mode=args.camera_mode,
            api_port=args.api_port,
            state_udp_port=args.state_udp_port,
            capture_on_arm=not args.manual_capture,
            local_preview=args.local_preview,
        )
    except (RuntimeError, ValueError, TypeError, OSError, json.JSONDecodeError) as exc:
        print(f"ERROR: {exc}", file=sys.stderr, flush=True)
        return 2
    print(json.dumps(summary, indent=2), flush=True)
    ok = (
        summary.get("final_state") != "FAULT"
        and summary.get("fault_reason") is None
        and not summary.get("stop_unconfirmed")
        and summary.get("recorder_health_error") is None
        and not summary.get("cleanup_errors")
    )
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
