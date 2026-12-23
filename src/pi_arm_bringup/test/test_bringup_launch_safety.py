"""Resolve model topics, controller rates and CAN polling without starting ROS nodes."""

from pathlib import Path
import runpy
import unittest
from unittest.mock import patch
import xml.etree.ElementTree as ET

import yaml


def resolve_nodes(entry, **overrides):
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument
    from launch_ros.actions import Node

    path = Path(__file__).resolve().parents[1] / "launch" / entry
    with patch("launch_ros.actions.Node", wraps=Node) as nodes:
        description = runpy.run_path(str(path))["generate_launch_description"]()
    context = LaunchContext()
    context.launch_configurations.update(can_interface="vcan0", reference_xacro_args="", **overrides)
    for action in description.entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    return context, {call.kwargs["executable"]: call.kwargs for call in nodes.call_args_list}


def poll_settings(xml):
    hardware = ET.fromstring(xml).find("ros2_control/hardware")
    return tuple(int(hardware.findtext(f"param[@name='{name}']"))
                 for name in ("state_poll_interval_ms", "status1_poll_divider"))


class BringupLaunchSafetyTest(unittest.TestCase):
    def test_model_without_launch_arguments_uses_ten_ms_polling(self):
        from ament_index_python.packages import get_package_share_directory
        import xacro

        model = Path(get_package_share_directory("pi_arm_description")) / "urdf/pi_arm.urdf.xacro"
        self.assertEqual(poll_settings(xacro.process_file(str(model)).toxml()), (10, 10))

    def test_controller_and_can_rates_match_for_default_and_overrides(self):
        for overrides, hz in (({}, 100), ({"control_rate_hz": "50"}, 50),
                              ({"control_rate_hz": "100"}, 100)):
            with self.subTest(overrides=overrides):
                ctx, nodes = resolve_nodes("bringup.launch.py", hardware_type="real", **overrides)
                config, values = nodes["ros2_control_node"]["parameters"]
                params = yaml.safe_load(Path(config.perform(ctx)).read_text(encoding="utf-8"))
                self.assertEqual(params["controller_manager"]["ros__parameters"]["update_rate"], 100)
                self.assertEqual(values["update_rate"].evaluate(ctx), hz)
                model = nodes["robot_state_publisher"]["parameters"][0]["robot_description"]
                self.assertEqual(poll_settings(model.perform(ctx)), (1000 // hz, hz // 10))

    def test_standalone_monitor_keeps_its_can_rate(self):
        ctx, nodes = resolve_nodes("monitor.launch.py")
        model = nodes["pi_arm_hardware_monitor_node"]["parameters"][0]["robot_description"]
        self.assertEqual(poll_settings(model.perform(ctx)), (20, 5))

    def test_model_topic_is_shared_only_by_matching_backend_and_interface(self):
        context, nodes = resolve_nodes("bringup.launch.py")
        endpoints = {"robot_state_publisher", "ros2_control_node"}
        targets = {
            name: dict(params["remappings"])["robot_description"]
            for name, params in nodes.items() if name in endpoints
        }
        self.assertEqual(set(targets), endpoints)
        for backend, interface in (("real", "can0"), ("real", "vcan0"), ("mock", "can0")):
            context.launch_configurations.update(hardware_type=backend, can_interface=interface)
            expected = f"/pi_arm/controller_robot_description/{backend}/{interface}"
            self.assertEqual([target.perform(context) for target in targets.values()], [expected, expected])


if __name__ == "__main__":
    unittest.main()
