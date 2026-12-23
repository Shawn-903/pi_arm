"""校验程序并展开为有限步骤。"""

from copy import deepcopy
import sys

from pi_arm_websocket.joint_angles import program_archive
from pi_arm_websocket.motion_limits import (
    DEFAULT_ANGULAR_SPEED_DEG_S, MAX_ANGULAR_SPEED_DEG_S, MOVEL_LIMITS,
    check_movel_parameter, check_trajectory_duration,
)

MOTIONS = {
    "move",
    "movej",
    "movel",
    "step_move",
    "move_to_point",
    "movejs",
    "motor_move",
    "output_move",
    "move_preset",
}
MAX_STEPS = 10000
JOINT_STEPS = {"joint_relative", "joint_absolute", "joint_sweep"}


def number(value, label, *, positive=False):
    if type(value) not in (int, float) or not -sys.float_info.max <= value <= sys.float_info.max:
        raise ValueError(f"{label} 必须是有限数字")
    if positive and value <= 0:
        raise ValueError(f"{label} 必须大于零")
    return value


def vector(value, label, size=6):
    if not isinstance(value, list) or len(value) != size:
        raise ValueError(f"{label} 必须包含 {size} 个数字")
    return [number(v, label) for v in value]


def validate_motion(command, params):
    if not isinstance(params, dict):
        raise ValueError("运动参数必须是对象")
    if command in ("move", "movej", "movel"):
        key = "targets" if command == "move" else "target"
        vector(params.get(key), key)
        fields = {
            "move": ["max_speed"],
            "movej": ["vel", "acc"],
            "movel": ["linear_vel", "linear_acc", "angular_vel", "angular_acc"],
        }[command]
        for field in fields:
            number(params.get(field), field, positive=True)
        for field in ("max_speed", "vel", "angular_vel"):
            if field in params and params[field] > MAX_ANGULAR_SPEED_DEG_S:
                raise ValueError(f"关节和角速度上限为 {MAX_ANGULAR_SPEED_DEG_S:g} 度/秒")
        if command == "movel":
            for field in MOVEL_LIMITS:
                check_movel_parameter(field, params[field])
    elif command == "step_move":
        space = params.get("space")
        if space not in ("joint", "position", "orientation"):
            raise ValueError("步进空间无效")
        axis = params.get("axis")
        if type(axis) is not int or not 0 <= axis < (6 if space == "joint" else 3):
            raise ValueError("步进轴序号无效")
        if number(params.get("delta"), "步长") == 0:
            raise ValueError("步长不能为零")
    elif command == "move_to_point":
        if not isinstance(params.get("point"), str) or not params["point"]:
            raise ValueError("请选择点位")
        if params.get("motion") not in ("move", "movej", "movel"):
            raise ValueError("点位运动方式必须为 move/movej/movel")
    elif command == "movejs":
        targets = params.get("targets")
        if not isinstance(targets, list) or not 1 <= len(targets) <= 50000:
            raise ValueError("轨迹需要 1–50000 组目标")
        for row in targets:
            vector(row, "targets")
        if type(params.get("dt")) is not int or params["dt"] <= 0:
            raise ValueError("dt 必须为正整数毫秒")
        check_trajectory_duration(len(targets), params["dt"])
    elif command == "output_move":
        vector(params.get("targets"), "targets")
    elif command == "motor_move":
        if type(params.get("joint_id")) is not int or not 1 <= params["joint_id"] <= 6:
            raise ValueError("joint_id 应为 1–6")
        number(params.get("target_angle"), "目标角")
        speed = number(params.get("max_speed", DEFAULT_ANGULAR_SPEED_DEG_S), "速度", positive=True)
        if speed > MAX_ANGULAR_SPEED_DEG_S:
            raise ValueError(f"关节和角速度上限为 {MAX_ANGULAR_SPEED_DEG_S:g} 度/秒")
    elif command == "move_preset":
        if params.get("preset") not in ("packing", "zero"):
            raise ValueError("预设姿态无效")
    else:
        raise ValueError("不支持的运动方式")
    if (
        "output_speed_limit" in params
        and not 1 / 6 <= number(params["output_speed_limit"], "输出轴限速") <= MAX_ANGULAR_SPEED_DEG_S
    ):
        raise ValueError(f"输出轴限速范围为 1/6–{MAX_ANGULAR_SPEED_DEG_S:g} 度/秒")


def joint_rows(kind, step, remaining):
    """展开单关节指令。只保存顺序和参数，实测起点由执行器在派发前取得。"""
    params = step.get("params")
    if "point_id" in step or not isinstance(params, dict):
        raise ValueError("单关节指令需要参数且不能引用点位")
    angle = "target_angle" if kind == "joint_absolute" else "delta"
    allowed = {"joint_id", angle, "max_speed", "output_speed_limit"}
    if kind == "joint_sweep":
        allowed.update(("count", "cycles", "dwell_s"))
    if params.keys() - allowed:
        raise ValueError("单关节指令含未支持的参数")
    p = dict(max_speed=2.0, output_speed_limit=DEFAULT_ANGULAR_SPEED_DEG_S)
    p.update(params)
    validate_motion("motor_move", dict(p, target_angle=p.get(angle)))
    if angle == "delta" and p[angle] == 0:
        raise ValueError("关节步长不能为零")
    if kind != "joint_sweep":
        yield dict(type=kind, params=p)
        return

    count, cycles = p.get("count"), p.setdefault("cycles", 1)
    if any(type(n) is not int or not 1 <= n <= MAX_STEPS for n in (count, cycles)):
        raise ValueError("单程步数和往返轮数必须为正整数")
    dwell = number(p.setdefault("dwell_s", 0), "每步停留时间")
    if dwell < 0:
        raise ValueError("每步停留时间不能为负")
    if 2 * count * cycles * (2 if dwell else 1) > remaining:
        raise ValueError(f"展开后最多 {MAX_STEPS} 个步骤（含停留）")
    for i in range(1, 2 * count * cycles + 1):
        yield dict(type=kind, params=p.copy(), sweep_step=i)
        if dwell:
            yield dict(type="wait", seconds=dwell, sweep_step=i)


def joint_command(row, origin, check_target):
    """对已知起点进行预检，运行时用实际起点重新计算单关节目标。"""
    kind, p = row["type"], row["params"]
    command = dict(joint_id=p["joint_id"], max_speed=p["max_speed"], output_speed_limit=p["output_speed_limit"])
    if kind == "joint_absolute":
        target = p["target_angle"]
    elif kind == "joint_relative":
        target = origin + p["delta"]
    else:
        count = p["count"]
        if row["sweep_step"] == 1:
            # 整段单调去程和原路返回都在两端之间。首步前先核对折返点与回程终点。
            for endpoint in (origin, origin + count * p["delta"]):
                check_target("motor_move", dict(command, target_angle=endpoint))
        i = (row["sweep_step"] - 1) % (2 * count) + 1
        target = origin + min(i, 2 * count - i) * p["delta"]
    command["target_angle"] = target
    check_target("motor_move", command)
    return command


def validate_program(document):
    document = program_archive(document)
    if document.get("kind") == "python":
        raise ValueError("请将 Python 源码与步骤程序分开保存")
    name = document.get("name")
    if not isinstance(name, str) or not 1 <= len(name.strip()) <= 80:
        raise ValueError("程序名称应为 1–80 个字符")
    steps = document.get("steps")
    if not isinstance(steps, list) or not steps:
        raise ValueError("程序至少需要一个步骤")
    expanded = []

    def append(rows, inside=False, cycle=None):
        if not isinstance(rows, list) or not rows:
            raise ValueError("循环体不能为空")
        for index, step in enumerate(rows):
            if not isinstance(step, dict):
                raise ValueError("步骤必须是对象")
            kind = step.get("type")
            if kind == "repeat":
                count = step.get("count")
                if inside or type(count) is not int or not 1 <= count <= MAX_STEPS:
                    raise ValueError("循环次数应为正整数，且仅支持单层循环")
                for iteration in range(count):
                    append(step.get("steps"), True, iteration + 1)
                continue
            if kind in JOINT_STEPS:
                first = len(expanded) + 1
                try:
                    for result in joint_rows(kind, step, MAX_STEPS - len(expanded)):
                        if len(expanded) >= MAX_STEPS:
                            raise ValueError(f"展开后最多 {MAX_STEPS} 个步骤")
                        result["source_index"] = index
                        if cycle is not None:
                            result["cycle"] = cycle
                        expanded.append(result)
                except ValueError as error:
                    raise ValueError(f"步骤 {first}：{error}") from error
                continue
            if kind == "wait":
                if number(step.get("seconds"), "等待时间") < 0:
                    raise ValueError("等待时间不能为负数")
            elif kind in ("move", "movej", "movel"):
                if "point_id" not in step:
                    validate_motion(kind, step.get("params"))
                elif not isinstance(step["point_id"], str) or not step["point_id"]:
                    raise ValueError("点位编号无效")
            else:
                raise ValueError("程序仅支持运动、等待和有限循环")
            result = deepcopy(step)
            result["source_index"] = step.get("source_index", index)
            if cycle is not None:
                result["cycle"] = cycle
            expanded.append(result)
            if len(expanded) > MAX_STEPS:
                raise ValueError(f"展开后最多 {MAX_STEPS} 个步骤")

    append(steps)
    return expanded
