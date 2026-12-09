"""Shared desktop/release launch defaults and validation, with no hardware access."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Any, Mapping

from .config import MAX_ROUND_DURATION_S

@dataclass(frozen=True)
class LaunchParameter:
    name: str
    flag: str
    title: str
    unit: str
    default: float | int
    minimum: float
    maximum: float | None
    positive: bool
    integer: bool
    group: str
    description: str

    def text(self, value: float | int) -> str:
        return str(int(value)) if self.integer else format(float(value), ".12g")


PARAMETERS = (
    LaunchParameter("duration_s", "--duration-s", "每轮持续时间", "秒", 30, 0, MAX_ROUND_DURATION_S, True, False, "常用参数",
        f"从终端按 r 开始计时，到时暂停遥操作与新增采集；相机预览继续。允许大于 0、最多 {MAX_ROUND_DURATION_S:g} 秒。"),
    LaunchParameter("gripper_force", "--gripper-force", "夹爪力度", "（0–255 整数）", 20, 0, 255, False, True, "常用参数",
        "数值越大通常夹持越强。这是夹爪原始档位，不是牛顿，也不是 Touch 力反馈；0 不代表零夹持力。"),
    LaunchParameter("gripper_speed", "--gripper-speed", "夹爪开合速度", "（0–255 整数）", 50, 0, 255, False, True, "常用参数",
        "控制夹爪张开、闭合的速度档位，与机械臂移动速度分开设置。"),
    LaunchParameter("max_velocity", "--max-velocity", "关节目标速度上限", "rad/s", 1.4, 0, 1.5, True, False, "常用参数",
        "限制生成轨迹的关节速度。允许大于 0、最多 1.5 rad/s；不是末端直线速度，也不是物理速度认证上限。"),
    LaunchParameter("min_position_scale", "--min-position-scale", "慢动作平移倍率", "倍", .6, 0, 3, True, False, "手柄映射",
        "手柄慢移时的 XY 平移倍率，较小便于精细操作；不能大于快动作倍率。"),
    LaunchParameter("max_position_scale", "--max-position-scale", "快动作平移倍率", "倍", 2.5, 0, 3, True, False, "手柄映射",
        "手柄快移时的 XY 平移倍率，较大便于扩大移动范围；不能小于慢动作倍率，最多 3 倍。"),
    LaunchParameter("z_scale", "--z-scale", "上下移动倍率", "倍", 1.5, 0, 3, True, False, "手柄映射",
        "Z 轴始终按锚点相对位移线性映射，不随快慢改变。允许大于 0、最多 3 倍。"),
    LaunchParameter("max_acceleration", "--max-acceleration", "目标加速度上限", "rad/s²", 20, 0, None, True, False, "高级控制",
        "控制目标轨迹加速、减速的快慢；值越大，目标速度变化越快。必须大于 0。"),
    LaunchParameter("max_jerk", "--max-jerk", "目标 jerk 上限", "rad/s³", 250, 0, None, True, False, "高级控制",
        "jerk 是加速度变化率。影响运动过渡的急缓，必须大于 0；较小也可能增加跟随延迟。"),
    LaunchParameter("lookahead_s", "--lookahead-s", "ServoJ 前瞻时间", "秒", .03, .03, .2, False, False, "高级控制",
        "控制器的前瞻参数，范围 0.03–0.2 秒。改变它会影响响应与平滑程度。"),
    LaunchParameter("gain", "--gain", "ServoJ 跟踪增益", "（100–2000 整数）", 700, 100, 2000, False, True, "高级控制",
        "控制关节目标跟踪增益。增大不等于更平滑；这是伺服增益，不是夹爪力度。"),
)

PARAMETER_BY_NAME = {parameter.name: parameter for parameter in PARAMETERS}


class ParameterError(ValueError):
    def __init__(self, errors: dict[str, str]):
        self.errors = errors
        super().__init__("\n".join(errors.values()))


def resolve_parameters(raw: Mapping[str, Any]) -> dict[str, float | int]:
    """Empty/whitespace values mean the explicit current site defaults, never zero."""
    unknown = set(raw) - PARAMETER_BY_NAME.keys()
    if unknown:
        raise ValueError("Unknown launch parameters: " + ", ".join(sorted(unknown)))
    values, errors = {}, {}
    for parameter in PARAMETERS:
        value = raw.get(parameter.name, "")
        text = str(value).strip() if value is not None else ""
        try:
            if isinstance(value, bool):
                raise ValueError()
            number = parameter.default if not text else int(text) if parameter.integer else float(text)
            if not math.isfinite(number):
                raise ValueError()
            if number < parameter.minimum or (parameter.positive and number == parameter.minimum):
                raise ValueError()
            if parameter.maximum is not None and number > parameter.maximum:
                raise ValueError()
            values[parameter.name] = number
        except (ValueError, TypeError, OverflowError):
            left = ">" if parameter.positive else "≥"
            interval = f"{left} {parameter.minimum:g}"
            if parameter.maximum is not None:
                interval += f" 且 ≤ {parameter.maximum:g}"
            errors[parameter.name] = f"{parameter.title}：请输入{interval}的{'整数' if parameter.integer else '有限数值'}，或留空使用默认值。"
    if not errors and values["min_position_scale"] > values["max_position_scale"]:
        errors["min_position_scale"] = "慢动作倍率不能大于快动作倍率。"
        errors["max_position_scale"] = "快动作倍率不能小于慢动作倍率。"
    if errors:
        raise ParameterError(errors)
    return values


def parameter_arguments(raw: Mapping[str, Any]) -> list[str]:
    values = resolve_parameters(raw)
    return [argument for parameter in PARAMETERS
            for argument in (parameter.flag, parameter.text(values[parameter.name]))]
