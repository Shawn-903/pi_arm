#!/usr/bin/env python3

import runpy
import subprocess
import sys
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path
from unittest.mock import patch

import yaml


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
KINEMATICS_YAML = (
    PACKAGE_ROOT.parent / "pi_arm_description" / "config" / "cable_kinematics.yaml"
)


class VisualizerAssetsTest(unittest.TestCase):
    def test_generated_slider_urdf_uses_yaml_output_limits(self) -> None:
        completed = subprocess.run(
            [
                sys.executable,
                str(PACKAGE_ROOT / "scripts" / "generate_output_shaft_urdf.py"),
                str(KINEMATICS_YAML),
            ],
            check=True,
            capture_output=True,
            text=True,
        )
        root = ET.fromstring(completed.stdout)
        joints = root.findall("joint")
        self.assertEqual(
            [joint.attrib["name"] for joint in joints],
            [f"motor_{index:02d}_output" for index in range(1, 7)],
        )
        limits = subprocess.check_output(["pi_arm_output_limits", str(KINEMATICS_YAML)], text=True)
        expected = [list(map(float, row.split())) for row in limits.splitlines()]
        for joint, (lower, upper) in zip(joints, expected, strict=True):
            self.assertEqual(joint.attrib["type"], "revolute")
            limit = joint.find("limit")
            self.assertIsNotNone(limit)
            self.assertAlmostEqual(float(limit.attrib["lower"]), lower)
            self.assertAlmostEqual(float(limit.attrib["upper"]), upper)

    def test_gui_and_rviz_use_separate_models(self):
        from launch import LaunchContext
        from launch_ros.actions import Node

        launch = PACKAGE_ROOT / "launch/output_shaft_visualizer.launch.py"
        with patch("launch_ros.actions.Node", wraps=Node) as nodes:
            runpy.run_path(str(launch))["generate_launch_description"]()
        configs = [call.kwargs for call in nodes.call_args_list]
        self.assertFalse({"controller_manager", "pi_arm_can"} & {n["package"] for n in configs})
        gui = [n for n in configs if ("/robot_description", "/pi_arm/output_shaft_robot_description")
               in n.get("remappings", [])]
        self.assertEqual(sorted(n["executable"] for n in gui),
                         ["joint_state_publisher_gui", "robot_state_publisher"])
        context = LaunchContext()
        context.launch_configurations.update(use_gui="false", output_shaft_topic="/isolated")
        for node in gui:
            self.assertFalse(node["condition"].evaluate(context))
            self.assertEqual(dict(node["remappings"])["/joint_states"].perform(context), "/isolated")

        path = PACKAGE_ROOT / "config/output_shaft_visualizer.rviz"
        view = yaml.safe_load(path.read_text(encoding="utf-8"))["Visualization Manager"]
        self.assertEqual(view["Global Options"]["Fixed Frame"], "base_link")
        model = next(d for d in view["Displays"] if d["Class"] == "rviz_default_plugins/RobotModel")
        self.assertEqual(model["Description Topic"]["Value"], "/robot_description")


if __name__ == "__main__":
    unittest.main()
