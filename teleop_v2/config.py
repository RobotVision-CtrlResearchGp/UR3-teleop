"""Configuration and calibration provenance types for teleop_v2."""

from __future__ import annotations

from dataclasses import asdict, dataclass, field
import hashlib
import json
import math
from pathlib import Path
from typing import Any

from .transforms import validate_rotation_matrix

# User-selected round limit (2026-12-08); other commissioning gates are unchanged.
MAX_ROUND_DURATION_S = 90.0

UR_JOINT_NAMES: tuple[str, ...] = (
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
)

TOUCH_JOINT_NAMES: tuple[str, ...] = (
    "waist",
    "shoulder",
    "elbow",
    "yaw",
    "pitch",
    "roll",
)

DEFAULT_NOMINAL_URDF = Path(__file__).resolve().parent / "assets" / "ur3_nominal.urdf"
DEFAULT_URDF_PROVENANCE = Path(__file__).resolve().parent / "assets" / "PROVENANCE.json"

# Historical comfortable UR3 home joint angles (radians) for offline synthetic demos only.
# Never commanded automatically to real hardware.
NOMINAL_DEMO_JOINTS_RAD: tuple[float, ...] = tuple(
    math.radians(v)
    for v in (91.5930, -100.7203, 80.8329, -61.7706, -96.0506, -362.5276)
)

IDENTITY_ROT_3X3: tuple[tuple[float, float, float], ...] = (
    (1.0, 0.0, 0.0),
    (0.0, 1.0, 0.0),
    (0.0, 0.0, 1.0),
)

# Exact OpenHaptics HD -> ROS /map orientation basis correction for this repo's
# Geomagic_Touch_ROS_Drivers-hydro-devel/omni_common/src/omni_state.cpp (lines 276-286).
# In omni_state.cpp:
#   - Position applies (Tx, -Tz, Ty) = Rx(+pi/2) @ t_HD (OpenHaptics Y-up/Z-toward-user
#     -> ROS /map Z-up/Y-away-from-user).
#   - Orientation computes hduQuaternion(rotation_offset * rotation) in row-vector hduMatrix
#     storage, yielding column-vector R_pub = R_HD @ Rz(-pi/2). In relative spatial form
#     (R_pub @ R_pub_0^T = R_HD @ R_HD_0^T), the stylus-frame Rz(-pi/2) cancels completely,
#     leaving angular increments in OpenHaptics HD base rather than /map.
# Similarity-transforming by Rx(+pi/2) aligns Touch rotation axes with /map position axes.
OMNI_STATE_ROT_TO_MAP_BASIS: tuple[tuple[float, float, float], ...] = (
    (1.0, 0.0, 0.0),
    (0.0, 0.0, -1.0),
    (0.0, 1.0, 0.0),
)


def _is_finite_real(value: Any) -> bool:
    """Return True only for finite int/float values (explicitly rejects bool and strings)."""
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(float(value))


def _is_strict_int(value: Any) -> bool:
    """Return True only for int values (explicitly rejects bool)."""
    return isinstance(value, int) and not isinstance(value, bool)


def _require_strict_bool(raw: dict[str, Any], key: str, *, default: bool) -> bool:
    """Read a JSON boolean field strictly; never coerce strings like 'false'/'0' or ints via bool()."""
    if key not in raw:
        return default
    val = raw[key]
    if not isinstance(val, bool):
        raise ValueError(
            f"CalibrationManifest field {key!r} must be a JSON boolean (true/false), "
            f"got {type(val).__name__}: {val!r}"
        )
    return val


def _require_strict_str(raw: dict[str, Any], key: str, *, default: str) -> str:
    """Read a JSON string field strictly; never coerce null/None into the string 'None'."""
    if key not in raw:
        return default
    val = raw[key]
    if not isinstance(val, str):
        raise ValueError(
            f"CalibrationManifest field {key!r} must be a JSON string, "
            f"got {type(val).__name__}: {val!r}"
        )
    return val


def _require_finite_float_tuple(val: Any, length: int, name: str) -> tuple[float, ...]:
    if not isinstance(val, (list, tuple)) or len(val) != length:
        raise ValueError(f"{name} must be a list of {length} finite numbers")
    out: list[float] = []
    for idx, item in enumerate(val):
        if not _is_finite_real(item):
            raise ValueError(
                f"{name}[{idx}] must be a finite number (booleans/strings/null rejected), "
                f"got {type(item).__name__}: {item!r}"
            )
        out.append(float(item))
    return tuple(out)


def _require_matrix3x3(
    raw: dict[str, Any],
    key: str,
    default: tuple[tuple[float, float, float], ...],
) -> tuple[tuple[float, float, float], ...]:
    if key not in raw:
        return default
    val = raw[key]
    if not isinstance(val, (list, tuple)) or len(val) != 3:
        raise ValueError(f"CalibrationManifest field {key!r} must be a 3x3 list of finite numbers")
    rows: list[tuple[float, float, float]] = []
    for i, row in enumerate(val):
        t = _require_finite_float_tuple(row, 3, f"{key}[{i}]")
        rows.append((t[0], t[1], t[2]))
    return tuple(rows)


@dataclass(frozen=True)
class TcpOffset:
    """Explicit TCP transform relative to UR3 tool0 (meters, xyz extrinsic rpy radians).

    Historical UR3 controller TCP offset is zero. Never guess gripper length.
    """

    xyz: tuple[float, float, float] = (0.0, 0.0, 0.0)
    rpy: tuple[float, float, float] = (0.0, 0.0, 0.0)
    calibrated: bool = False
    source: str = "uncalibrated_zero_tool0_default"

    def validate(self) -> None:
        if not isinstance(self.xyz, (tuple, list)) or len(self.xyz) != 3 or not all(_is_finite_real(v) for v in self.xyz):
            raise ValueError("TcpOffset.xyz must contain 3 finite meters values")
        if not isinstance(self.rpy, (tuple, list)) or len(self.rpy) != 3 or not all(_is_finite_real(v) for v in self.rpy):
            raise ValueError("TcpOffset.rpy must contain 3 finite radian values")
        if not isinstance(self.calibrated, bool):
            raise ValueError(f"TcpOffset.calibrated must be bool, got {type(self.calibrated).__name__}")
        if not self.source or not isinstance(self.source, str) or not self.source.strip():
            raise ValueError("TcpOffset.source must be a non-empty string")


@dataclass(frozen=True)
class MappingConfig:
    """Explicit Touch -> UR base mapping configuration."""

    target_mode: str = "pose_6d"  # "pose_6d" or "relative_joint"
    position_scale: float = 1.0
    joint_scale: float = 1.0
    # Mouse-like velocity-adaptive 6D translation scaling: slow=fine grasp, fast=wide reach.
    ballistic_scaling: bool = False
    min_position_scale: float = 0.45
    max_position_scale: float = 2.0
    ballistic_low_speed_m_s: float = 0.025
    ballistic_high_speed_m_s: float = 0.20
    # Optional anchor-relative linear scale on UR Z when ballistic_scaling=True (prevents
    # lift-fast / lower-slow upward ratcheting so tabletop z=0 is always reachable).
    ballistic_z_linear_scale: float | None = None
    # 3x3 proper rotation matrix mapping Touch position (/map) frame vectors into UR base frame.
    # Default identity is for offline/nominal testing; physical station must calibrate.
    r_align: tuple[tuple[float, float, float], ...] = IDENTITY_ROT_3X3
    # 3x3 proper rotation matrix mapping published Touch quaternion base frame -> Touch position
    # (/map) frame before applying r_align. Identity assumes consistent position & orientation
    # frames; use OMNI_STATE_ROT_TO_MAP_BASIS (Rx(+pi/2)) for this repo's omni_state.cpp driver.
    touch_rot_basis: tuple[tuple[float, float, float], ...] = IDENTITY_ROT_3X3
    touch_pose_frame_id: str = "/map"
    ur_tcp_frame_id: str = "base"
    touch_pose_units: str = "m"  # ROS PoseStamped divides driver mm by 1000 -> "m"
    alignment_calibrated: bool = False
    alignment_source: str = "uncalibrated_identity_default"
    touch_rot_basis_calibrated: bool = False
    touch_rot_basis_source: str = "identity_unverified"

    @classmethod
    def for_omni_state_driver(
        cls,
        *,
        r_align: tuple[tuple[float, float, float], ...] = IDENTITY_ROT_3X3,
        position_scale: float = 1.0,
        alignment_calibrated: bool = False,
        alignment_source: str = "uncalibrated_identity_default",
        touch_rot_basis_calibrated: bool = False,
        touch_rot_basis_source: str = "omni_state_cpp_hd_to_map_rx_plus_90deg",
    ) -> "MappingConfig":
        """Build a 6D MappingConfig with the exact Rx(+pi/2) basis fix for omni_state.cpp."""
        cfg = cls(
            target_mode="pose_6d",
            position_scale=position_scale,
            r_align=r_align,
            touch_rot_basis=OMNI_STATE_ROT_TO_MAP_BASIS,
            alignment_calibrated=alignment_calibrated,
            alignment_source=alignment_source,
            touch_rot_basis_calibrated=touch_rot_basis_calibrated,
            touch_rot_basis_source=touch_rot_basis_source,
        )
        cfg.validate()
        return cfg

    def validate(self) -> None:
        if self.target_mode not in ("pose_6d", "relative_joint"):
            raise ValueError(f"Unsupported target_mode: {self.target_mode}")
        if not _is_finite_real(self.position_scale) or not 0.0 < float(self.position_scale) <= 3.0:
            raise ValueError("position_scale must be finite and in (0, 3.0]")
        if not isinstance(self.ballistic_scaling, bool):
            raise ValueError("ballistic_scaling must be bool")
        if (
            not _is_finite_real(self.min_position_scale)
            or not _is_finite_real(self.max_position_scale)
            or not 0.0 < float(self.min_position_scale) <= float(self.max_position_scale) <= 3.0
        ):
            raise ValueError("min_position_scale/max_position_scale must satisfy 0 < min <= max <= 3.0")
        if (
            not _is_finite_real(self.ballistic_low_speed_m_s)
            or not _is_finite_real(self.ballistic_high_speed_m_s)
            or not 0.0 <= float(self.ballistic_low_speed_m_s) < float(self.ballistic_high_speed_m_s) <= 2.0
        ):
            raise ValueError("ballistic speed thresholds must satisfy 0 <= low < high <= 2.0 m/s")
        if self.ballistic_z_linear_scale is not None and (
            not _is_finite_real(self.ballistic_z_linear_scale)
            or not 0.0 < float(self.ballistic_z_linear_scale) <= 3.0
        ):
            raise ValueError("ballistic_z_linear_scale must be None or finite in (0, 3.0]")
        if not _is_finite_real(self.joint_scale) or not 0.0 < float(self.joint_scale) <= 1.0:
            raise ValueError("joint_scale must be finite and in (0, 1.0]")
        if self.touch_pose_units not in ("m", "mm"):
            raise ValueError("touch_pose_units must be 'm' or 'mm'")
        if not isinstance(self.alignment_calibrated, bool):
            raise ValueError("alignment_calibrated must be bool")
        if not isinstance(self.touch_rot_basis_calibrated, bool):
            raise ValueError("touch_rot_basis_calibrated must be bool")
        validate_rotation_matrix(self.r_align)
        validate_rotation_matrix(self.touch_rot_basis)


@dataclass(frozen=True)
class ControlConfig:
    """Preserved CB3 125 Hz control and safety envelope parameters."""

    rate_hz: float = 125.0
    ik_rate_hz: float = 50.0
    record_hz: float = 10.0
    lookahead_s: float = 0.2
    gain: int = 150
    max_velocity_rad_s: float = 0.1
    max_acceleration_rad_s2: float = 0.3
    max_jerk_rad_s3: float = 1.0
    tracking_gap_rad: float = 0.08
    stale_s: float = 0.30
    max_future_skew_s: float = 0.0
    max_duration_s: float = 10.0
    max_lateness_s: float = 0.016
    watchdog_hz: float = 20.0
    stationary_vel_rad_s: float = 0.01
    record_queue_maxsize: int = 64
    gripper_poll_hz: float = 10.0
    gripper_enabled: bool = True
    recording_enabled: bool = True
    max_ik_jump_rad: float = 0.5
    ik_pos_tol_m: float = 1e-4
    ik_rot_tol_rad: float = 1e-3
    ik_max_iters: int = 60
    ik_min_sigma: float = 1e-3
    hold_on_ik_reject: bool = False

    @property
    def period_s(self) -> float:
        return 1.0 / self.rate_hz

    def validate(self) -> None:
        positive_floats = (
            "rate_hz",
            "ik_rate_hz",
            "record_hz",
            "lookahead_s",
            "max_velocity_rad_s",
            "max_acceleration_rad_s2",
            "max_jerk_rad_s3",
            "tracking_gap_rad",
            "stale_s",
            "max_duration_s",
            "max_lateness_s",
            "watchdog_hz",
            "stationary_vel_rad_s",
            "gripper_poll_hz",
            "max_ik_jump_rad",
            "ik_pos_tol_m",
            "ik_rot_tol_rad",
            "ik_min_sigma",
        )
        for name in positive_floats:
            value = getattr(self, name)
            if not _is_finite_real(value) or float(value) <= 0.0:
                raise ValueError(f"{name} must be finite and positive, got {value}")
        if not _is_finite_real(self.max_future_skew_s) or not 0.0 <= float(self.max_future_skew_s) <= 0.05:
            raise ValueError(
                f"max_future_skew_s must be finite and in [0.0, 0.05] s, got {self.max_future_skew_s}"
            )
        if self.rate_hz > 125.0:
            raise ValueError("CB3 control rate must be <= 125 Hz")
        if self.record_hz > self.rate_hz:
            raise ValueError("record_hz must be <= rate_hz")
        if self.ik_rate_hz > self.rate_hz:
            raise ValueError("ik_rate_hz must be <= rate_hz")
        if not 0.03 <= self.lookahead_s <= 0.2:
            raise ValueError("CB3 servoj lookahead_s must be in [0.03, 0.2]")
        if not _is_strict_int(self.gain) or not 100 <= self.gain <= 2000:
            raise ValueError("CB3 servoj gain must be int in [100, 2000]")
        if self.max_velocity_rad_s > 1.5:
            raise ValueError("Hardware safety envelope requires max_velocity_rad_s <= 1.50")
        if self.tracking_gap_rad > 0.08:
            raise ValueError("Preserved tracking gap check requires tracking_gap_rad <= 0.08")
        if self.stale_s > 0.30:
            raise ValueError("Preserved freshness check requires stale_s <= 0.30")
        if self.max_duration_s > MAX_ROUND_DURATION_S:
            raise ValueError(f"Single-round duration requires max_duration_s <= {MAX_ROUND_DURATION_S:g}")
        if self.max_lateness_s > self.stale_s:
            raise ValueError("max_lateness_s must be <= stale_s")
        if not _is_strict_int(self.record_queue_maxsize) or self.record_queue_maxsize < 1:
            raise ValueError("record_queue_maxsize must be int >= 1")
        if not _is_strict_int(self.ik_max_iters) or self.ik_max_iters < 1:
            raise ValueError("ik_max_iters must be int >= 1")
        if (
            not isinstance(self.gripper_enabled, bool)
            or not isinstance(self.recording_enabled, bool)
            or not isinstance(self.hold_on_ik_reject, bool)
        ):
            raise ValueError("gripper_enabled, recording_enabled, and hold_on_ik_reject must be bool")

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass(frozen=True)
class CalibrationManifest:
    """Structured calibration evidence required before any physical hardware mode.

    A single CLI boolean flag can NEVER certify a nominal URDF or identity alignment.
    """

    controller_model: str = "UR3_CB3"
    polyscope_version_prefix: str = "3.15."
    urdf_path: str = str(DEFAULT_NOMINAL_URDF)
    urdf_sha256: str = ""
    kinematics_is_nominal: bool = True
    kinematics_calibration_source: str = ""
    fk_vs_controller_tcp_max_pos_err_m: float | None = None
    fk_vs_controller_tcp_max_rot_err_rad: float | None = None
    tcp_offset: TcpOffset = field(default_factory=TcpOffset)
    r_align: tuple[tuple[float, float, float], ...] = IDENTITY_ROT_3X3
    touch_r_align_calibrated: bool = False
    touch_r_align_source: str = ""
    touch_rot_basis: tuple[tuple[float, float, float], ...] = OMNI_STATE_ROT_TO_MAP_BASIS
    touch_rot_basis_calibrated: bool = False
    touch_rot_basis_source: str = "omni_state_cpp_rx_plus_90deg_unverified"
    rtde_cb3_verified: bool = False
    calibrated_by: str = ""
    calibrated_at: str = ""

    def hardware_blockers(self) -> list[str]:
        """Return all reasons why this manifest is NOT cleared for physical hardware."""
        blockers: list[str] = []
        try:
            self.tcp_offset.validate()
        except ValueError as exc:
            blockers.append(f"invalid tcp_offset: {exc}")
        try:
            validate_rotation_matrix(self.r_align)
        except ValueError as exc:
            blockers.append(f"invalid r_align rotation matrix: {exc}")
        try:
            validate_rotation_matrix(self.touch_rot_basis)
        except ValueError as exc:
            blockers.append(f"invalid touch_rot_basis rotation matrix: {exc}")
        if (
            not isinstance(self.controller_model, str)
            or not isinstance(self.polyscope_version_prefix, str)
            or self.controller_model.strip() != "UR3_CB3"
            or not self.polyscope_version_prefix.strip().startswith("3.15.")
        ):
            blockers.append("controller profile must explicitly target verified UR3 CB3 PolyScope 3.15.x")
        if self.kinematics_is_nominal is not False:
            blockers.append("kinematics URDF is nominal (uncalibrated against physical controller DH parameters)")
        if not isinstance(self.kinematics_calibration_source, str) or not self.kinematics_calibration_source.strip():
            blockers.append("missing kinematics_calibration_source")
        if not isinstance(self.urdf_path, str) or not self.urdf_path.strip():
            blockers.append("missing kinematics urdf_path")
        else:
            urdf = Path(self.urdf_path)
            if not urdf.is_file():
                blockers.append(f"kinematics URDF file not found: {self.urdf_path}")
            else:
                actual_sha = hashlib.sha256(urdf.read_bytes()).hexdigest()
                if (
                    not isinstance(self.urdf_sha256, str)
                    or not self.urdf_sha256.strip()
                    or self.urdf_sha256.strip() != actual_sha
                ):
                    blockers.append("urdf_sha256 missing or does not match urdf_path contents")
                if DEFAULT_NOMINAL_URDF.is_file():
                    nominal_sha = hashlib.sha256(DEFAULT_NOMINAL_URDF.read_bytes()).hexdigest()
                    if actual_sha == nominal_sha:
                        blockers.append("urdf_path bytes match nominal uncalibrated ur3_nominal.urdf")
                try:
                    from .kinematics import UR3Kinematics

                    UR3Kinematics(urdf_path=urdf, base_frame="base", tip_frame="tool0")
                except Exception as exc:
                    blockers.append(f"urdf_path failed UR3 kinematic chain validation: {exc}")
        if (
            not _is_finite_real(self.fk_vs_controller_tcp_max_pos_err_m)
            or float(self.fk_vs_controller_tcp_max_pos_err_m) < 0.0  # type: ignore[arg-type]
            or float(self.fk_vs_controller_tcp_max_pos_err_m) > 0.002  # type: ignore[arg-type]
        ):
            blockers.append("missing or excessive FK vs controller TCP position verification (0 <= err <= 2 mm required)")
        if (
            not _is_finite_real(self.fk_vs_controller_tcp_max_rot_err_rad)
            or float(self.fk_vs_controller_tcp_max_rot_err_rad) < 0.0  # type: ignore[arg-type]
            or float(self.fk_vs_controller_tcp_max_rot_err_rad) > 0.01  # type: ignore[arg-type]
        ):
            blockers.append("missing or excessive FK vs controller TCP rotation verification (0 <= err <= 0.01 rad required)")
        tcp_src = self.tcp_offset.source.strip() if isinstance(self.tcp_offset.source, str) else ""
        if self.tcp_offset.calibrated is not True or not tcp_src or tcp_src == "uncalibrated_zero_tool0_default":
            blockers.append("TCP offset is not calibrated for the mounted gripper")
        align_src = self.touch_r_align_source.strip() if isinstance(self.touch_r_align_source, str) else ""
        if (
            self.touch_r_align_calibrated is not True
            or not align_src
            or align_src == "uncalibrated_identity_default"
        ):
            blockers.append("Touch-to-UR base rotation alignment R_align is not calibrated")
        rot_basis_src = (
            self.touch_rot_basis_source.strip() if isinstance(self.touch_rot_basis_source, str) else ""
        )
        if (
            self.touch_rot_basis_calibrated is not True
            or not rot_basis_src
            or rot_basis_src in ("identity_unverified", "omni_state_cpp_rx_plus_90deg_unverified")
        ):
            blockers.append("Touch driver orientation basis (touch_rot_basis) is not empirically verified on site")
        if self.rtde_cb3_verified is not True:
            blockers.append("CB3 PolyScope 3.15 RTDE control script & watchdog behavior not verified on site")
        if (
            not isinstance(self.calibrated_by, str)
            or not isinstance(self.calibrated_at, str)
            or not self.calibrated_by.strip()
            or not self.calibrated_at.strip()
        ):
            blockers.append("missing calibrated_by / calibrated_at audit fields")
        return blockers

    def build_mapping_config(
        self,
        *,
        target_mode: str = "pose_6d",
        position_scale: float = 1.0,
        joint_scale: float = 1.0,
        ballistic_scaling: bool = False,
        min_position_scale: float = 0.45,
        max_position_scale: float = 2.0,
        ballistic_low_speed_m_s: float = 0.025,
        ballistic_high_speed_m_s: float = 0.20,
        ballistic_z_linear_scale: float | None = None,
    ) -> MappingConfig:
        """Assemble MappingConfig directly from this manifest so alignment provenance stays coupled."""
        cfg = MappingConfig(
            target_mode=target_mode,
            position_scale=position_scale,
            joint_scale=joint_scale,
            ballistic_scaling=ballistic_scaling,
            min_position_scale=min_position_scale,
            max_position_scale=max_position_scale,
            ballistic_low_speed_m_s=ballistic_low_speed_m_s,
            ballistic_high_speed_m_s=ballistic_high_speed_m_s,
            ballistic_z_linear_scale=ballistic_z_linear_scale,
            r_align=self.r_align,
            touch_rot_basis=self.touch_rot_basis,
            alignment_calibrated=self.touch_r_align_calibrated,
            alignment_source=self.touch_r_align_source.strip() or "uncalibrated_identity_default",
            touch_rot_basis_calibrated=self.touch_rot_basis_calibrated,
            touch_rot_basis_source=self.touch_rot_basis_source.strip() or "identity_unverified",
        )
        cfg.validate()
        return cfg

    def build_kinematics(self, *, base_frame: str = "base", tip_frame: str = "tool0") -> Any:
        """Assemble UR3Kinematics directly from this manifest's URDF and explicit TcpOffset."""
        from .kinematics import UR3Kinematics

        return UR3Kinematics(
            urdf_path=Path(self.urdf_path),
            base_frame=base_frame,
            tip_frame=tip_frame,
            tcp_offset=self.tcp_offset,
        )

    @property
    def is_hardware_ready(self) -> bool:
        return len(self.hardware_blockers()) == 0

    @classmethod
    def nominal_default(cls) -> "CalibrationManifest":
        sha = ""
        if DEFAULT_NOMINAL_URDF.is_file():
            sha = hashlib.sha256(DEFAULT_NOMINAL_URDF.read_bytes()).hexdigest()
        return cls(urdf_path=str(DEFAULT_NOMINAL_URDF), urdf_sha256=sha)

    @classmethod
    def from_json_file(cls, path: Path) -> "CalibrationManifest":
        raw = json.loads(Path(path).read_text(encoding="utf-8"))
        if not isinstance(raw, dict):
            raise ValueError(
                f"CalibrationManifest JSON root must be an object, got {type(raw).__name__}"
            )
        if "tcp_offset" in raw:
            tcp_raw = raw["tcp_offset"]
            if not isinstance(tcp_raw, dict):
                raise ValueError(
                    f"CalibrationManifest field 'tcp_offset' must be a JSON object, got {type(tcp_raw).__name__}"
                )
        else:
            tcp_raw = {}
        xyz_t = (
            _require_finite_float_tuple(tcp_raw["xyz"], 3, "tcp_offset.xyz")
            if "xyz" in tcp_raw
            else (0.0, 0.0, 0.0)
        )
        rpy_t = (
            _require_finite_float_tuple(tcp_raw["rpy"], 3, "tcp_offset.rpy")
            if "rpy" in tcp_raw
            else (0.0, 0.0, 0.0)
        )
        tcp = TcpOffset(
            xyz=(xyz_t[0], xyz_t[1], xyz_t[2]),
            rpy=(rpy_t[0], rpy_t[1], rpy_t[2]),
            calibrated=_require_strict_bool(tcp_raw, "calibrated", default=False),
            source=_require_strict_str(tcp_raw, "source", default=""),
        )
        r_align = _require_matrix3x3(raw, "r_align", IDENTITY_ROT_3X3)
        touch_rot_basis = _require_matrix3x3(raw, "touch_rot_basis", OMNI_STATE_ROT_TO_MAP_BASIS)
        urdf_path = Path(_require_strict_str(raw, "urdf_path", default=str(DEFAULT_NOMINAL_URDF)))
        if not urdf_path.is_absolute():
            urdf_path = (Path(path).resolve().parent / urdf_path).resolve()
        return cls(
            controller_model=_require_strict_str(raw, "controller_model", default="UR3_CB3"),
            polyscope_version_prefix=_require_strict_str(raw, "polyscope_version_prefix", default="3.15."),
            urdf_path=str(urdf_path),
            urdf_sha256=_require_strict_str(raw, "urdf_sha256", default=""),
            kinematics_is_nominal=_require_strict_bool(raw, "kinematics_is_nominal", default=True),
            kinematics_calibration_source=_require_strict_str(raw, "kinematics_calibration_source", default=""),
            fk_vs_controller_tcp_max_pos_err_m=raw.get("fk_vs_controller_tcp_max_pos_err_m"),
            fk_vs_controller_tcp_max_rot_err_rad=raw.get("fk_vs_controller_tcp_max_rot_err_rad"),
            tcp_offset=tcp,
            r_align=r_align,
            touch_r_align_calibrated=_require_strict_bool(raw, "touch_r_align_calibrated", default=False),
            touch_r_align_source=_require_strict_str(raw, "touch_r_align_source", default=""),
            touch_rot_basis=touch_rot_basis,
            touch_rot_basis_calibrated=_require_strict_bool(raw, "touch_rot_basis_calibrated", default=False),
            touch_rot_basis_source=_require_strict_str(
                raw,
                "touch_rot_basis_source",
                default="omni_state_cpp_rx_plus_90deg_unverified",
            ),
            rtde_cb3_verified=_require_strict_bool(raw, "rtde_cb3_verified", default=False),
            calibrated_by=_require_strict_str(raw, "calibrated_by", default=""),
            calibrated_at=_require_strict_str(raw, "calibrated_at", default=""),
        )

    def to_dict(self) -> dict[str, Any]:
        data = asdict(self)
        data["hardware_ready"] = self.is_hardware_ready
        data["hardware_blockers"] = self.hardware_blockers()
        return data
