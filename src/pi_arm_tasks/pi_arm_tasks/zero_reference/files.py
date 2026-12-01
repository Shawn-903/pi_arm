"""按 CAN 接口选择零点文件，兼容已保存的打包标定。"""

import os
from pathlib import Path
import shlex

from ament_index_python.packages import get_package_share_directory
import yaml


def _document(path):
    try:
        value = yaml.safe_load(path.read_text(encoding="utf-8"))
    except (OSError, UnicodeError, yaml.YAMLError):
        # 硬件加载器报告原始文件错误；只有明确识别的旧文件才使用外部基础配置。
        return {}
    return value if isinstance(value, dict) else {}


def resolve_cable_model(can_interface, path=None, *, mock=False):
    if path:
        return Path(path).expanduser().absolute()
    if not mock:
        selected = Path.home() / ".local/share/pi_arm/kinematics" / f"{can_interface}.yaml"
        if os.path.lexists(selected):
            return selected
    return Path(get_package_share_directory("pi_arm_description")) / "config/cable_kinematics.yaml"


def resolve_reference_files(can_interface, calibration_file=None, software_zero_file=None,
                            *, capture=False, mock=False):
    config = Path(get_package_share_directory("pi_arm_hardware")) / "config"
    template = config / "pack_reference_calibration.template.yaml"
    factory = config / "pack_reference_calibration.R10.recorded.yaml"
    base = Path(calibration_file).expanduser().absolute() if calibration_file else None
    if mock:
        return base or template, None

    if software_zero_file:
        zero = Path(software_zero_file).expanduser().absolute()
    elif base and "software_zero" in _document(base):
        zero = base
    else:
        zero = Path.home() / ".local/share/pi_arm" / f"software-zero-{can_interface}.yaml"

    if os.path.lexists(zero):
        if base is None:
            document = _document(zero)
            record = document.get("software_zero")
            legacy = ("calibration" not in document and isinstance(record, dict)
                      and record.get("schema_version") == 1)
            base = factory if legacy and not capture else zero
        return base, zero
    if capture or software_zero_file or base is None:
        return base or zero, zero
    return base, None


def configure_launch_references(context, *, monitor=False):
    args = context.launch_configurations
    mock = not monitor and args["hardware_type"] == "mock"
    args["cable_kinematics_file"] = str(resolve_cable_model(
        args["can_interface"], args["cable_kinematics_file"], mock=mock))
    base, zero = resolve_reference_files(
        args["can_interface"], args["calibration_file"], args["software_zero_file"],
        capture=monitor and args["commissioning"] == "true", mock=mock)
    args["calibration_file"] = str(base)
    args["software_zero_file"] = str(zero) if zero is not None else ""
    args["reference_xacro_args"] = shlex.join([
        "calibration_file:=" + args["calibration_file"],
        "software_zero_file:=" + args["software_zero_file"],
    ])
