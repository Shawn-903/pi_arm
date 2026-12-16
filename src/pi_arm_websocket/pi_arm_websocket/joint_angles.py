"""关节存档第 2 版使用 J3、J4、J5 的总角。原始电机角和笛卡尔位姿保持原单位。"""

from copy import deepcopy
import sys


def total_angles(values):
    if not isinstance(values, list) or len(values) != 6 or not all(
        type(v) in (int, float) and -sys.float_info.max <= v <= sys.float_info.max for v in values
    ):
        raise ValueError("旧版关节角必须包含六个有限数字")
    if any(abs(v) > sys.float_info.max / 2 for v in values[2:5]):
        raise ValueError("关节角超出可表示范围")
    return [values[0], values[1], *[2 * v for v in values[2:5]], values[5]]


def _upgrade_point(point):
    if not isinstance(point, dict):
        raise ValueError("旧版点位格式无效")
    if point.get("kind") == "joint":
        point["values"] = total_angles(point.get("values"))
    if point.get("joint_angles_deg") is not None:
        point["joint_angles_deg"] = total_angles(point["joint_angles_deg"])


def point_archive(document):
    """在副本上转换，预检和提交可复用同一份导入数据。"""
    if not isinstance(document, dict) or not isinstance(document.get("points"), list):
        raise ValueError("点位格式无效")
    version = document.get("schema_version")
    if type(version) is not int or version not in (1, 2):
        raise ValueError("点位格式版本无效")
    result = deepcopy(document)
    if version == 1:
        for point in result["points"]:
            _upgrade_point(point)
    result["schema_version"] = 2
    return result


def program_archive(document, *, stored=False):
    """旧存档可含一层循环，移动步骤可直接保存目标或引用稳定的点位 ID。"""
    if not isinstance(document, dict):
        raise ValueError("程序格式无效")
    version = document.get("schema_version", 1 if stored else 2)
    if type(version) is not int or version not in (1, 2):
        raise ValueError("程序格式版本无效")
    result = deepcopy(document)
    result["schema_version"] = 2
    if version == 2:
        return result

    def upgrade(steps, inside=False):
        if not isinstance(steps, list):
            raise ValueError("程序步骤格式无效")
        for step in steps:
            if not isinstance(step, dict):
                raise ValueError("程序步骤格式无效")
            kind = step.get("type")
            if kind == "repeat" and not inside:
                upgrade(step.get("steps"), True)
            elif kind in ("move", "movej"):
                params = step.get("params")
                key = "targets" if kind == "move" else "target"
                if isinstance(params, dict) and key in params:
                    params[key] = total_angles(params[key])
            if "point_snapshot" in step:
                _upgrade_point(step["point_snapshot"])

    upgrade(result.get("steps"))
    if isinstance(result.get("ab_config"), dict):
        for name in ("start", "target"):
            if isinstance(result["ab_config"].get(name), dict):
                _upgrade_point(result["ab_config"][name])
    return result
