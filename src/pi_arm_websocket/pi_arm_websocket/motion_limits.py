"""网页和执行服务使用的运动参数边界。"""

import math

MAX_ANGULAR_SPEED_DEG_S = 20.0
DEFAULT_ANGULAR_SPEED_DEG_S = MAX_ANGULAR_SPEED_DEG_S
DEFAULT_ORIENTATION_SPEED_DEG_S = 10.0
JOINT_ROUNDOFF_DEG = math.degrees(1e-9)
HOLD_TOLERANCE_DEG = 0.5
MOVEL_LIMITS = {
    "linear_vel": (200.0, "mm/s"),
    "linear_acc": (200.0, "mm/s²"),
    "angular_acc": (20.0, "°/s²"),
}


def check_movel_parameter(name, value):
    maximum, unit = MOVEL_LIMITS[name]
    if value > maximum:
        raise ValueError(f"{name} 不得超过 {maximum:g} {unit}")
    return value


def check_trajectory_duration(point_count, dt_ms):
    if point_count * dt_ms >= (1 << 31) * 1000:
        raise ValueError("轨迹总时长超出 ROS 可表示范围")
