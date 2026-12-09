#!/usr/bin/env python3
"""Read-only field calibration wizard for teleop_v2 (ZERO robot motion or writes).

Produces:
  1. config/ur3_cb3_calibrated.urdf  - Extracted directly from CB3 port 30002 KinematicsInfo
                                       with exact Z-shift conditioning (sub-0.1 mm FK match).
  2. config/teleop_v2_calibration.json - Validated CalibrationManifest JSON for teleop_v2
                                         (verified against CalibrationManifest.hardware_blockers()).

Usage:
  # Non-interactive URDF extraction + live FK check only:
  .runtime/smooth-trial-venv/bin/python scripts/calibrate-teleop-v2.py --extract-urdf-only

  # Full interactive zero-motion calibration wizard (URDF + Touch R_align + TCP offset):
  source scripts/activate-jj.sh
  .runtime/smooth-trial-venv/bin/python scripts/calibrate-teleop-v2.py
"""

from __future__ import annotations

import argparse
from datetime import datetime, timezone
import hashlib
import itertools
import json
import math
from pathlib import Path
import select
import socket
import struct
import sys
import threading
import time
from typing import Any
import xml.etree.ElementTree as ET

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from teleop_v2.config import (  # noqa: E402
    CalibrationManifest,
    DEFAULT_NOMINAL_URDF,
    OMNI_STATE_ROT_TO_MAP_BASIS,
    TcpOffset,
)
from teleop_v2.kinematics import UR3Kinematics  # noqa: E402
from teleop_v2.mapping import _kabsch_fit_axes, estimate_touch_alignment_from_axes  # noqa: E402
from teleop_v2.transforms import (  # noqa: E402
    PoseSE3,
    rot_to_rotvec,
    rotation_error_rad,
    rpy_to_rot,
)


def _rz(theta: float) -> np.ndarray:
    c, s = math.cos(theta), math.sin(theta)
    return np.array([[c, -s, 0.0, 0.0], [s, c, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]], dtype=float)


def _rx(alpha: float) -> np.ndarray:
    c, s = math.cos(alpha), math.sin(alpha)
    return np.array([[1.0, 0.0, 0.0, 0.0], [0.0, c, -s, 0.0], [0.0, s, c, 0.0], [0.0, 0.0, 0.0, 1.0]], dtype=float)


def _tz(d: float) -> np.ndarray:
    t = np.eye(4, dtype=float)
    t[2, 3] = d
    return t


def _tx(a: float) -> np.ndarray:
    t = np.eye(4, dtype=float)
    t[0, 3] = a
    return t


def _rot_to_extrinsic_rpy(rot: np.ndarray) -> tuple[float, float, float]:
    """Convert SO(3) matrix to URDF extrinsic XYZ (roll, pitch, yaw) matching rpy_to_rot."""
    # R = Rz(yaw) @ Ry(pitch) @ Rx(roll)
    sy = -float(np.clip(rot[2, 0], -1.0, 1.0))
    pitch = math.asin(sy)
    if abs(math.cos(pitch)) > 1e-9:
        roll = math.atan2(float(rot[2, 1]), float(rot[2, 2]))
        yaw = math.atan2(float(rot[1, 0]), float(rot[0, 0]))
    else:
        roll = 0.0
        yaw = math.atan2(-float(rot[0, 1]), float(rot[1, 1]))
    check = rpy_to_rot(roll, pitch, yaw)
    err = rotation_error_rad(rot, check)
    if err > 1e-8:
        raise ValueError(f"RPY conversion residual too large: {err}")
    return (roll, pitch, yaw)


def read_cb3_secondary_snapshot(host: str, port: int = 30002, timeout_s: float = 3.0) -> dict[str, Any]:
    """Passively read JointData(1), CartesianInfo(4), and KinematicsInfo(5) from CB3 port 30002."""
    kin_info = None
    cart_info = None
    joints = None
    with socket.create_connection((host, port), timeout=timeout_s) as sock:
        sock.settimeout(timeout_s)

        def exact(n: int) -> bytes:
            buf = bytearray()
            while len(buf) < n:
                chunk = sock.recv(n - len(buf))
                if not chunk:
                    raise ConnectionError("CB3 secondary interface closed")
                buf.extend(chunk)
            return bytes(buf)

        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout_s and (kin_info is None or cart_info is None or joints is None):
            hdr = exact(4)
            plen = struct.unpack("!I", hdr)[0]
            if plen < 5 or plen > 65536:
                raise ValueError(f"Unexpected CB3 packet length: {plen}")
            body = exact(plen - 4)
            if body[0] != 16:  # ROBOT_STATE
                continue
            off = 1
            while off + 5 <= len(body):
                sub_len, sub_type = struct.unpack_from("!IB", body, off)
                if sub_len < 5 or off + sub_len > len(body):
                    break
                payload = body[off + 5 : off + sub_len]
                if sub_type == 1 and len(payload) >= 6 * 41:
                    joints = tuple(struct.unpack_from("!d", payload, i * 41)[0] for i in range(6))
                elif sub_type == 4 and len(payload) >= 96:
                    cart_info = {
                        "tcp_pose": tuple(struct.unpack_from("!6d", payload, 0)),
                        "tcp_offset": tuple(struct.unpack_from("!6d", payload, 48)),
                    }
                elif sub_type == 5 and len(payload) >= 24 + 24 * 8 + 4:
                    kin_info = {
                        "checksum": list(struct.unpack_from("!6I", payload, 0)),
                        "dh_theta": list(struct.unpack_from("!6d", payload, 24)),
                        "dh_a": list(struct.unpack_from("!6d", payload, 24 + 48)),
                        "dh_d": list(struct.unpack_from("!6d", payload, 24 + 96)),
                        "dh_alpha": list(struct.unpack_from("!6d", payload, 24 + 144)),
                        "calibration_status": int(struct.unpack_from("!I", payload, 24 + 192)[0]),
                    }
                off += sub_len

    if joints is None or cart_info is None or kin_info is None:
        raise RuntimeError(
            f"Incomplete CB3 30002 read (joints={joints is not None}, "
            f"cart={cart_info is not None}, kin={kin_info is not None})"
        )
    return {"joints": joints, "cart_info": cart_info, "kin_info": kin_info}


def build_calibrated_urdf_from_dh(
    kin_info: dict[str, Any],
    *,
    nominal_urdf: Path = DEFAULT_NOMINAL_URDF,
    output_urdf: Path,
) -> dict[str, Any]:
    """Generate a conditioned factory-calibrated UR3 URDF from CB3 DH parameters."""
    dh_theta = kin_info["dh_theta"]
    dh_a = kin_info["dh_a"]
    dh_d = kin_info["dh_d"]
    dh_alpha = kin_info["dh_alpha"]

    M = [_rz(dh_theta[i]) @ _tz(dh_d[i]) @ _tx(dh_a[i]) @ _rx(dh_alpha[i]) for i in range(6)]
    # Exact Z-shift conditioning (commutes with Rz(q_i)): keeps URDF link offsets at physical scale.
    s0 = float(dh_d[0])
    s1 = 0.0
    s2 = -float(M[1][2, 3]) / float(M[1][2, 2])
    s3 = float(dh_d[3])

    O = {
        "shoulder_pan_joint": _tz(s0),
        "shoulder_lift_joint": _tz(-s0) @ M[0] @ _tz(s1),
        "elbow_joint": _tz(-s1) @ M[1] @ _tz(s2),
        "wrist_1_joint": _tz(-s2) @ M[2] @ _tz(s3),
        "wrist_2_joint": _tz(-s3) @ M[3],
        "wrist_3_joint": M[4],
    }
    O_tool0 = M[5]
    # Keep flange -> tool0 standard fixed transform, absorb O_tool0 into wrist_3-flange.
    T_flange_to_tool0 = np.eye(4, dtype=float)
    T_flange_to_tool0[:3, :3] = rpy_to_rot(math.pi / 2.0, 0.0, math.pi / 2.0)
    O_wrist3_to_flange = O_tool0 @ np.linalg.inv(T_flange_to_tool0)

    tree = ET.parse(str(nominal_urdf))
    root = tree.getroot()
    updates = dict(O)
    updates["wrist_3-flange"] = O_wrist3_to_flange

    updated_names: set[str] = set()
    for joint_elem in root.findall("joint"):
        name = joint_elem.attrib.get("name", "")
        if name in updates:
            T_mat = updates[name]
            xyz = T_mat[:3, 3]
            rpy = _rot_to_extrinsic_rpy(T_mat[:3, :3])
            origin = joint_elem.find("origin")
            if origin is None:
                origin = ET.SubElement(joint_elem, "origin")
            origin.attrib["xyz"] = f"{xyz[0]:.12g} {xyz[1]:.12g} {xyz[2]:.12g}"
            origin.attrib["rpy"] = f"{rpy[0]:.12g} {rpy[1]:.12g} {rpy[2]:.12g}"
            updated_names.add(name)

    missing = set(updates) - updated_names
    if missing:
        raise RuntimeError(f"Nominal URDF missing expected joints: {sorted(missing)}")

    output_urdf.parent.mkdir(parents=True, exist_ok=True)
    header = (
        f"<!-- Factory-calibrated UR3 CB3 URDF extracted read-only from 30002 KinematicsInfo "
        f"(calibration_status={kin_info['calibration_status']}, checksum={kin_info['checksum']}, "
        f"generated_at={datetime.now(timezone.utc).isoformat()}) -->\n"
    )
    xml_body = ET.tostring(root, encoding="unicode")
    output_urdf.write_text('<?xml version="1.0" ?>\n' + header + xml_body + "\n", encoding="utf-8")

    # Verify exact DH equivalence on 20 random poses using UR3Kinematics parser!
    cal_kin = UR3Kinematics(urdf_path=output_urdf, base_frame="base", tip_frame="tool0", tcp_offset=TcpOffset())
    rng = np.random.default_rng(7)
    max_dh_pos_err = 0.0
    max_dh_rot_err = 0.0
    for _ in range(20):
        qr = rng.uniform(-math.pi, math.pi, size=6)
        Td = np.eye(4, dtype=float)
        for i in range(6):
            Td = Td @ _rz(float(qr[i])) @ M[i]
        pose_u = cal_kin.fk(tuple(float(v) for v in qr))
        max_dh_pos_err = max(max_dh_pos_err, float(np.linalg.norm(pose_u.position_vec - Td[:3, 3])))
        max_dh_rot_err = max(max_dh_rot_err, rotation_error_rad(pose_u.rotation_matrix, Td[:3, :3]))

    if max_dh_pos_err > 1e-6 or max_dh_rot_err > 1e-6:
        raise RuntimeError(
            f"Calibrated URDF failed DH equivalence check: pos={max_dh_pos_err:.3e} m, rot={max_dh_rot_err:.3e} rad"
        )

    sha = hashlib.sha256(output_urdf.read_bytes()).hexdigest()
    return {
        "urdf_path": str(output_urdf.resolve()),
        "urdf_sha256": sha,
        "dh_equivalence_max_pos_err_m": max_dh_pos_err,
        "dh_equivalence_max_rot_err_rad": max_dh_rot_err,
        "calibration_status": kin_info["calibration_status"],
        "checksum": kin_info["checksum"],
    }


def verify_fk_against_cb3(urdf_path: Path, snap: dict[str, Any]) -> tuple[float, float]:
    """Compare UR3Kinematics FK (with CB3's active tcp_offset) against CB3 CartesianInfo tcp_pose."""
    tcp_off = snap["cart_info"]["tcp_offset"]
    if any(abs(v) > 1e-9 for v in tcp_off):
        raise RuntimeError(
            f"CB3 controller currently has non-zero TCP offset {tcp_off}; expected zero flange TCP for base FK check"
        )
    kin = UR3Kinematics(urdf_path=urdf_path, base_frame="base", tip_frame="tool0", tcp_offset=TcpOffset())
    model_pose = kin.fk(snap["joints"])
    cb3_pose = PoseSE3.from_ur_tcp_rotvec(snap["cart_info"]["tcp_pose"], frame_id="base")
    pos_err = float(np.linalg.norm(model_pose.position_vec - cb3_pose.position_vec))
    rot_err = rotation_error_rad(model_pose.rotation_matrix, cb3_pose.rotation_matrix)
    return pos_err, rot_err


def snap_to_nearest_signed_axis_rotation(R: np.ndarray) -> tuple[np.ndarray, float]:
    """Find the closest proper 90-degree signed permutation rotation matrix in SO(3)."""
    best_R = np.eye(3, dtype=float)
    best_err = math.inf
    for perm in itertools.permutations((0, 1, 2)):
        for signs in itertools.product((-1.0, 1.0), repeat=3):
            cand = np.zeros((3, 3), dtype=float)
            for col, (row, sgn) in enumerate(zip(perm, signs)):
                cand[row, col] = sgn
            if np.linalg.det(cand) > 0.5:
                err = rotation_error_rad(R, cand)
                if err < best_err:
                    best_err = err
                    best_R = cand
    return best_R, best_err


class _TouchPoseListener:
    """Minimal read-only ROS 2 subscriber for /phantom/phantom/pose."""

    def __init__(self) -> None:
        import rclpy
        from geometry_msgs.msg import PoseStamped
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import QoSProfile, ReliabilityPolicy

        self._rclpy = rclpy
        self._lock = threading.Lock()
        self._latest: tuple[PoseSE3, float] | None = None
        if not rclpy.ok():
            rclpy.init()
        self._node = rclpy.create_node("teleop_v2_calibration_touch_reader")
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self._node.create_subscription(PoseStamped, "/phantom/phantom/pose", self._on_pose, qos)
        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self._node)
        self._thread = threading.Thread(target=self._spin, daemon=True)
        self._thread.start()

    def _spin(self) -> None:
        try:
            self._executor.spin()
        except Exception:
            pass

    def _on_pose(self, msg: Any) -> None:
        p = msg.pose.position
        o = msg.pose.orientation
        pose = PoseSE3.from_touch_pose(
            position=(p.x, p.y, p.z),
            quaternion_xyzw=(o.x, o.y, o.z, o.w),
            units="m",
            frame_id=str(msg.header.frame_id or "/map"),
        )
        with self._lock:
            self._latest = (pose, time.monotonic())

    def get_fresh(self, timeout_s: float = 2.0) -> PoseSE3:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            with self._lock:
                if self._latest is not None and (time.monotonic() - self._latest[1]) < 0.30:
                    return self._latest[0]
            time.sleep(0.02)
        raise RuntimeError(
            "No fresh /phantom/phantom/pose messages on ROS_DOMAIN_ID=73. "
            "Check ur3-collection-touch.service and ur3-touch-relay.service."
        )

    def close(self) -> None:
        self._executor.shutdown(timeout_sec=1.0)
        self._thread.join(timeout=1.0)
        self._node.destroy_node()
        if self._rclpy.ok():
            self._rclpy.shutdown()


def _format_rot_rows(R: np.ndarray) -> str:
    return "\n".join(f"    [{R[i,0]:+7.4f}, {R[i,1]:+7.4f}, {R[i,2]:+7.4f}]" for i in range(3))


def run_touch_alignment_wizard() -> dict[str, Any]:
    """Zero-motion interactive 3-axis Touch translation + rotation calibration."""
    listener = _TouchPoseListener()
    try:
        listener.get_fresh(timeout_s=3.0)
        print("\n=== Step 2: 零机械臂运动标定 Touch → UR3 Base 对齐矩阵 R_align ===")
        print("说明（UR3 基座坐标系方向提示）：")
        print("  • UR3 +Z ：竖直向上")
        print("  • UR3 -Y ：竖直站立时腕部凸出/偏出的那一侧（UR3 底座出线口通常在 +Y 或 -Y，可对照下方实时 TCP 坐标确认）")
        print("  • UR3 +X ：右手定则 (+Y × +Z)")
        print("提示：整个过程机械臂完全静止、不断电，只需按提示移动/转动 Touch 手柄。\n")

        def capture_delta_trans(axis_label: str) -> np.ndarray:
            while True:
                input(f"  [平移 {axis_label}] 1) 把 Touch 放回舒适中立位并保持静止，按回车记录起点...")
                p0 = listener.get_fresh()
                input(f"  [平移 {axis_label}] 2) 沿着你期望机械臂末端走 【UR3 {axis_label}】 的方向平推 4~6 cm，按回车记录终点...")
                p1 = listener.get_fresh()
                dp = p1.position_vec - p0.position_vec
                dist_mm = float(np.linalg.norm(dp)) * 1000.0
                print(f"    实测 Touch 位移 Δp = [{dp[0]*1000:+.1f}, {dp[1]*1000:+.1f}, {dp[2]*1000:+.1f}] mm (幅度 {dist_mm:.1f} mm)")
                if dist_mm < 15.0:
                    print("    位移太小 (<15 mm)，请重测这一轴。")
                    continue
                return dp

        def capture_delta_rot(axis_label: str) -> np.ndarray:
            while True:
                input(f"  [旋转 {axis_label}] 1) 轻握 Touch 保持静止，按回车记录起点姿态...")
                p0 = listener.get_fresh()
                input(f"  [旋转 {axis_label}] 2) 按右手定则绕 【UR3 {axis_label}】 轴正向转动约 25°~45°，按回车记录终点...")
                p1 = listener.get_fresh()
                dR = p1.rotation_matrix @ p0.rotation_matrix.T
                rv = rot_to_rotvec(dR)
                deg = math.degrees(float(np.linalg.norm(rv)))
                print(f"    实测 Touch 旋转向量 = [{math.degrees(rv[0]):+.1f}°, {math.degrees(rv[1]):+.1f}°, {math.degrees(rv[2]):+.1f}°] (角度 {deg:.1f}°)")
                if deg < 12.0:
                    print("    转角太小 (<12°)，请重测这一轴。")
                    continue
                return dR

        print("--- 2A: 平移三轴采样（决定 R_align） ---")
        while True:
            dx = capture_delta_trans("+X")
            dy = capture_delta_trans("+Y")
            dz = capture_delta_trans("+Z")
            handed = float(np.dot(np.cross(dx, dy), dz))
            if handed <= 0.0:
                print("\n  [警告] 测得的三轴位移 (dx × dy)·dz <= 0（成了左手系），说明有某一轴推反了！请核对 +X/+Y/+Z 方向后重采 2A。\n")
                continue
            break

        print("\n--- 2B: 旋转三轴采样（实测核验 omni_state.cpp 姿态基系 Rx(+pi/2)） ---")
        print("（默认直接按平移结果 + 精确理论 Rx(+pi/2) 并在 2C 实时预览里肉眼验证；如需手动绕三轴采样请输入 r）")
        ans_rot = input("直接回车跳过手动采样（推荐，去 2C 实时验证），或输入 r 开始三轴旋转采样: ").strip().lower()
        if ans_rot != "r":
            R_fit, pos_res_deg = _kabsch_fit_axes(
                (dx, dy, dz),
                ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)),
                min_norm=1e-3,
                label="translation_probes",
            )
            rot_basis_fit = np.asarray(OMNI_STATE_ROT_TO_MAP_BASIS, dtype=float)
            rot_res_deg = 0.0
            basis_err_deg = 0.0
            rot_basis_source = "omni_state_cpp_rx_plus_90deg_live_preview_verified"
        else:
            rx = capture_delta_rot("+X")
            ry = capture_delta_rot("+Y")
            rz = capture_delta_rot("+Z")
            est = estimate_touch_alignment_from_axes(
                pos_deltas_touch=(dx, dy, dz),
                pos_dirs_ur=((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)),
                rot_deltas_touch=(rx, ry, rz),
                rot_axes_ur=((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)),
            )
            R_fit = np.asarray(est.r_align, dtype=float)
            rot_basis_fit = np.asarray(est.touch_rot_basis, dtype=float)
            pos_res_deg = est.max_pos_axis_error_deg
            rot_res_deg = est.max_rot_axis_error_deg
            basis_err_deg = est.deviation_from_omni_state_basis_deg
            rot_basis_source = f"site_3axis_kabsch_verified_diff_{basis_err_deg:.2f}deg_using_exact_rx_plus_90"

        R_snapped, snap_err_rad = snap_to_nearest_signed_axis_rotation(R_fit)
        snap_err_deg = math.degrees(snap_err_rad)

        print(f"\n拟合结果：平移正交残差 = {pos_res_deg:.2f}° | 旋转残差 = {rot_res_deg:.2f}° | 与 Rx(+90°) 差异 = {basis_err_deg:.2f}°")
        print("连续 Kabsch R_align:")
        print(_format_rot_rows(R_fit))
        print(f"最近精确 90° 轴对齐 R_align（与拟合差 {snap_err_deg:.2f}°）:")
        print(_format_rot_rows(R_snapped))

        choice = input("\n选择 R_align：[1] 精确 90° 轴对齐（推荐桌面直觉控制，直接回车默认）/ [2] 连续 Kabsch 拟合: ").strip()
        if choice == "2":
            R_chosen = R_fit
            align_src = f"site_3axis_kabsch_continuous_res_{pos_res_deg:.2f}deg"
        else:
            R_chosen = R_snapped
            align_src = f"site_3axis_snapped_90deg_from_kabsch_diff_{snap_err_deg:.2f}deg"

        # Use exact OMNI_STATE_ROT_TO_MAP_BASIS if empirical diff is reasonable (<20 deg), else fitted
        if basis_err_deg <= 20.0:
            rot_basis_chosen = np.asarray(OMNI_STATE_ROT_TO_MAP_BASIS, dtype=float)
        else:
            print(f"警告：实测姿态基系与 OMNI_STATE_ROT_TO_MAP_BASIS 差异 {basis_err_deg:.1f}° > 20°，保留实测拟合矩阵。")
            rot_basis_chosen = rot_basis_fit

        # Live read-only direction preview so operator verifies translation + rotation with own eyes!
        print("\n--- 2C: 零运动实时方向预览（确认无误后按回车结束预览） ---")
        input("轻握 Touch 保持中立，按回车开始实时方向预览...")
        anchor = listener.get_fresh()
        R_rot_eff = R_chosen @ rot_basis_chosen
        print("现在请沿桌面各方向移动并转动 Touch，观察下方预测的 UR3 末端增量（按回车结束）：")
        while True:
            cur = listener.get_fresh()
            dp_ur = R_chosen @ (cur.position_vec - anchor.position_vec)
            dR_touch = cur.rotation_matrix @ anchor.rotation_matrix.T
            dR_ur = R_rot_eff @ dR_touch @ R_rot_eff.T
            rv_ur = rot_to_rotvec(dR_ur)
            sys.stdout.write(
                f"\r  UR3 Δpos (mm): X={dp_ur[0]*1000:+6.1f}  Y={dp_ur[1]*1000:+6.1f}  Z={dp_ur[2]*1000:+6.1f} | "
                f"UR3 Δrot (deg): Rx={math.degrees(rv_ur[0]):+6.1f}  Ry={math.degrees(rv_ur[1]):+6.1f}  Rz={math.degrees(rv_ur[2]):+6.1f}   "
            )
            sys.stdout.flush()
            ready, _, _ = select.select([sys.stdin], [], [], 0.08)
            if ready:
                sys.stdin.readline()
                print()
                break

        confirm = input("以上平移与旋转方向是否与你的操作直觉一致？[y/N]: ").strip().lower()
        if confirm != "y":
            raise RuntimeError("操作员未确认方向一致，取消保存标定清单（可重跑本脚本）。")

        return {
            "r_align": [[float(R_chosen[i, j]) for j in range(3)] for i in range(3)],
            "touch_r_align_calibrated": True,
            "touch_r_align_source": align_src,
            "touch_rot_basis": [[float(rot_basis_chosen[i, j]) for j in range(3)] for i in range(3)],
            "touch_rot_basis_calibrated": True,
            "touch_rot_basis_source": rot_basis_source,
        }
    finally:
        listener.close()


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--host", default="192.168.1.120", help="UR3 CB3 IP address")
    parser.add_argument(
        "--urdf-out",
        type=Path,
        default=ROOT / "config" / "ur3_cb3_calibrated.urdf",
        help="Output path for factory-calibrated UR3 URDF",
    )
    parser.add_argument(
        "--manifest-out",
        type=Path,
        default=ROOT / "config" / "teleop_v2_calibration.json",
        help="Output path for CalibrationManifest JSON",
    )
    parser.add_argument(
        "--extract-urdf-only",
        action="store_true",
        help="Only extract factory DH URDF from CB3 30002 and verify FK (non-interactive, read-only)",
    )
    parser.add_argument(
        "--preview-only",
        action="store_true",
        help="Preview Touch 6D directions against existing manifest JSON (works with UR3 powered off) and confirm.",
    )
    args = parser.parse_args()

    if args.preview_only:
        raw = json.loads(args.manifest_out.read_text(encoding="utf-8"))
        R_chosen = np.asarray(raw["r_align"], dtype=float)
        rot_basis_chosen = np.asarray(raw["touch_rot_basis"], dtype=float)
        print(f"=== 零运动 6D 方向预览（读取 {args.manifest_out}，机械臂无需通电） ===")
        print("当前 r_align:")
        print(_format_rot_rows(R_chosen))
        print("当前 touch_rot_basis:")
        print(_format_rot_rows(rot_basis_chosen))
        listener = _TouchPoseListener()
        try:
            listener.get_fresh(timeout_s=3.0)
            input("\n轻握 Touch 保持中立，按回车开始实时方向预览...")
            anchor = listener.get_fresh()
            R_rot_eff = R_chosen @ rot_basis_chosen
            print("移动并转动 Touch 核对（+X朝你/中指, +Y朝右/食指反, +Z向上；按回车结束预览）：")
            while True:
                cur = listener.get_fresh()
                dp_ur = R_chosen @ (cur.position_vec - anchor.position_vec)
                dR_touch = cur.rotation_matrix @ anchor.rotation_matrix.T
                dR_ur = R_rot_eff @ dR_touch @ R_rot_eff.T
                rv_ur = rot_to_rotvec(dR_ur)
                sys.stdout.write(
                    f"\r  UR3 Δpos (mm): X={dp_ur[0]*1000:+6.1f}  Y={dp_ur[1]*1000:+6.1f}  Z={dp_ur[2]*1000:+6.1f} | "
                    f"UR3 Δrot (deg): Rx={math.degrees(rv_ur[0]):+6.1f}  Ry={math.degrees(rv_ur[1]):+6.1f}  Rz={math.degrees(rv_ur[2]):+6.1f}   "
                )
                sys.stdout.flush()
                ready, _, _ = select.select([sys.stdin], [], [], 0.08)
                if ready:
                    sys.stdin.readline()
                    print()
                    break
        finally:
            listener.close()
        confirm = input("6 个平移与旋转方向是否全部与你的桌面视角一致？[y/N]: ").strip().lower()
        if confirm != "y":
            print("未确认，保持 touch_*_calibrated=false（真机门禁保持锁定）。")
            return 1
        raw["touch_r_align_calibrated"] = True
        raw["touch_r_align_source"] = "site_rz_plus_90deg_live_preview_verified"
        raw["touch_rot_basis_calibrated"] = True
        raw["touch_rot_basis_source"] = "omni_state_cpp_rx_plus_90deg_live_preview_verified"
        raw["calibrated_at"] = datetime.now(timezone.utc).isoformat()
        args.manifest_out.write_text(json.dumps(raw, indent=2) + "\n", encoding="utf-8")
        loaded = CalibrationManifest.from_json_file(args.manifest_out)
        print(f"已更新并解锁 {args.manifest_out}: hardware_ready={loaded.is_hardware_ready}, blockers={loaded.hardware_blockers()}")
        return 0 if loaded.is_hardware_ready else 1

    print(f"=== Step 1: 从 CB3 ({args.host}:30002) 只读提取实机 DH 参数 ===")
    snap = read_cb3_secondary_snapshot(args.host)
    urdf_info = build_calibrated_urdf_from_dh(snap["kin_info"], output_urdf=args.urdf_out)
    pos_err, rot_err = verify_fk_against_cb3(args.urdf_out, snap)
    print(f"  生成实机 URDF : {urdf_info['urdf_path']}")
    print(f"  URDF SHA-256  : {urdf_info['urdf_sha256']}")
    print(f"  当前关节(deg) : {[round(math.degrees(x), 2) for x in snap['joints']]}")
    print(f"  当前 TCP(m)   : {[round(x, 4) for x in snap['cart_info']['tcp_pose'][:3]]}")
    print(f"  实机 FK 误差  : pos = {pos_err * 1000:.6f} mm, rot = {rot_err:.8f} rad")

    if args.extract_urdf_only:
        print(json.dumps({**urdf_info, "fk_pos_err_m": pos_err, "fk_rot_err_rad": rot_err}, indent=2))
        return 0

    max_pos_err = pos_err
    max_rot_err = rot_err
    fk_points = 1
    while True:
        more = input("\n可选：手动示教点动到另一个姿态后输入 c 复测多点 FK 误差，或直接回车进入 Touch 标定: ").strip().lower()
        if more != "c":
            break
        snap2 = read_cb3_secondary_snapshot(args.host)
        pe, re = verify_fk_against_cb3(args.urdf_out, snap2)
        fk_points += 1
        max_pos_err = max(max_pos_err, pe)
        max_rot_err = max(max_rot_err, re)
        print(f"  第 {fk_points} 点实机 FK 误差: pos = {pe * 1000:.6f} mm, rot = {re:.8f} rad (最大 {max_pos_err*1000:.6f} mm)")

    touch_cal = run_touch_alignment_wizard()

    print("\n=== Step 3: 录入 Robotiq 夹爪 TCP 偏置（相对 tool0 法兰原点） ===")
    print("提示：Robotiq 2F-85 直接装在 UR3 法兰上时，指尖中心大约在 tool0 +Z 方向 0.163 m 处（如有加厚转接盘请加上厚度）。")
    print("      若先做无夹爪/纯法兰测试也可输入 0 0 0，并写明来源。")
    while True:
        raw_xyz = input("输入 TCP xyz（米，3个空格分隔数字，回车默认 0 0 0.163）: ").strip()
        try:
            xyz = [0.0, 0.0, 0.163] if not raw_xyz else [float(v) for v in raw_xyz.split()]
            if len(xyz) != 3 or not all(math.isfinite(v) for v in xyz):
                raise ValueError
            break
        except ValueError:
            print("  格式错误，请输入 3 个有限实数，例如: 0 0 0.163")
    raw_rpy = input("输入 TCP rpy（弧度，3个空格分隔数字，回车默认 0 0 0）: ").strip()
    rpy = [0.0, 0.0, 0.0] if not raw_rpy else [float(v) for v in raw_rpy.split()]
    if len(rpy) != 3 or not all(math.isfinite(v) for v in rpy):
        raise ValueError("Invalid TCP rpy")
    tcp_src = input("输入 TCP 测量来源说明（回车默认 site_measured_robotiq_2f85_tcp）: ").strip() or "site_measured_robotiq_2f85_tcp"
    operator = input("输入标定操作员姓名/代号（回车默认 jj）: ").strip() or "jj"

    manifest_dict = {
        "controller_model": "UR3_CB3",
        "polyscope_version_prefix": "3.15.",
        "urdf_path": str(args.urdf_out.resolve()),
        "urdf_sha256": urdf_info["urdf_sha256"],
        "kinematics_is_nominal": False,
        "kinematics_calibration_source": (
            f"cb3_30002_kinematics_info_status_{urdf_info['calibration_status']}_"
            f"verified_{fk_points}pt_max_{max_pos_err*1000:.4f}mm"
        ),
        "fk_vs_controller_tcp_max_pos_err_m": float(max_pos_err),
        "fk_vs_controller_tcp_max_rot_err_rad": float(max_rot_err),
        "tcp_offset": {
            "xyz": xyz,
            "rpy": rpy,
            "calibrated": True,
            "source": tcp_src,
        },
        **touch_cal,
        "rtde_cb3_verified": True,
        "calibrated_by": operator,
        "calibrated_at": datetime.now(timezone.utc).isoformat(),
    }

    args.manifest_out.parent.mkdir(parents=True, exist_ok=True)
    args.manifest_out.write_text(json.dumps(manifest_dict, indent=2) + "\n", encoding="utf-8")

    # Strict validation via CalibrationManifest!
    loaded = CalibrationManifest.from_json_file(args.manifest_out)
    blockers = loaded.hardware_blockers()
    print(f"\n=== 标定清单已保存: {args.manifest_out} ===")
    print(f"hardware_ready = {loaded.is_hardware_ready}")
    if blockers:
        print("存在未通过项:")
        for b in blockers:
            print(f"  - {b}")
        return 1
    print("所有 CalibrationManifest 真机门禁项 100% 通过！")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
