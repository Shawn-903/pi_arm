"""Resolve both model topics without launching any ROS process."""

from pathlib import Path
import runpy
import unittest
from unittest.mock import patch


class BringupLaunchSafetyTest(unittest.TestCase):
    def test_model_topic_is_shared_only_by_matching_backend_and_interface(self):
        from launch import LaunchContext
        from launch_ros.actions import Node

        launch = Path(__file__).resolve().parents[1] / "launch/bringup.launch.py"
        with patch("launch_ros.actions.Node", wraps=Node) as nodes:
            runpy.run_path(str(launch))["generate_launch_description"]()
        endpoints = {"robot_state_publisher", "ros2_control_node"}
        targets = {
            call.kwargs["executable"]: dict(call.kwargs["remappings"])["robot_description"]
            for call in nodes.call_args_list if call.kwargs["executable"] in endpoints
        }
        self.assertEqual(set(targets), endpoints)
        context = LaunchContext()
        for backend, interface in (("real", "can0"), ("real", "vcan0"), ("mock", "can0")):
            context.launch_configurations.update(hardware_type=backend, can_interface=interface)
            expected = f"/pi_arm/controller_robot_description/{backend}/{interface}"
            self.assertEqual([target.perform(context) for target in targets.values()], [expected, expected])


if __name__ == "__main__":
    unittest.main()
