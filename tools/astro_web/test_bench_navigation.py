"""Run inside the Jazzy Distrobox; these tests do not start ROS nodes."""

import importlib.util
import os
import unittest
from pathlib import Path
from unittest.mock import patch

try:
    import launch
    import yaml
    from ament_index_python.packages import get_package_share_directory
except ImportError:
    launch = None

if launch is not None:
    SPEC = importlib.util.spec_from_file_location(
        "bench_navigation", Path(__file__).with_name("bench_navigation.launch.py")
    )
    navigation = importlib.util.module_from_spec(SPEC)
    SPEC.loader.exec_module(navigation)


@unittest.skipIf(launch is None, "requires a sourced Jazzy environment")
class BenchNavigationTest(unittest.TestCase):
    def test_jazzy_parameters_match_astro_frames_and_bench_limits(self):
        source = (
            Path(get_package_share_directory("nav2_bringup"))
            / "params/nav2_params.yaml"
        )
        for model, radius in (("burger", 0.15), ("waffle", 0.25)):
            with self.subTest(model=model):
                params = navigation.configured_parameters(
                    yaml.safe_load(source.read_text()), "robot_test", model
                )
                amcl = params["amcl"]["ros__parameters"]
                self.assertEqual(amcl["base_frame_id"], "robot_test/base_link")
                self.assertEqual(amcl["odom_frame_id"], "robot_test/odom")
                self.assertEqual(amcl["scan_topic"], "/robot_test/scan")
                self.assertEqual(
                    params["bt_navigator"]["ros__parameters"]["odom_topic"],
                    "/robot_test/odom",
                )
                for name in ("local_costmap", "global_costmap"):
                    costmap = params[name][name]["ros__parameters"]
                    self.assertEqual(costmap["robot_radius"], radius)
                    self.assertEqual(
                        costmap["robot_base_frame"], "robot_test/base_link"
                    )
                self.assertEqual(
                    params["local_costmap"]["local_costmap"]["ros__parameters"][
                        "global_frame"
                    ],
                    "robot_test/odom",
                )
                collision = params["collision_monitor"]["ros__parameters"]
                self.assertEqual(collision["cmd_vel_out_topic"], "/robot_test/cmd_vel")
                self.assertEqual(collision["scan"]["topic"], "/robot_test/scan")
                for name in (
                    "controller_server",
                    "behavior_server",
                    "velocity_smoother",
                    "collision_monitor",
                    "docking_server",
                ):
                    self.assertIs(
                        params[name]["ros__parameters"]["enable_stamped_cmd_vel"], False
                    )
                smoother = params["velocity_smoother"]["ros__parameters"]
                self.assertEqual(smoother["max_velocity"], [0.1, 0.0, 0.3])
                self.assertEqual(smoother["max_accel"], [0.2, 0.0, 0.5])

    def test_launch_expands_without_starting_nodes(self):
        context = launch.LaunchContext()
        context.launch_configurations.update(
            robot_namespace="robot_test",
            robot_model="waffle",
            map="/tmp/unused_map.yaml",
        )
        files = []
        real = navigation.tempfile.NamedTemporaryFile

        def capture(**kwargs):
            file = real(**kwargs)
            files.append(file.name)
            return file

        try:
            with patch.object(
                navigation.tempfile, "NamedTemporaryFile", side_effect=capture
            ):
                actions = navigation.launch_navigation(context)
            self.assertEqual(len(actions), 4)
            self.assertTrue(Path(files[0]).is_file())
        finally:
            for file in files:
                os.unlink(file)

    def test_unknown_controller_fails_closed(self):
        source = (
            Path(get_package_share_directory("nav2_bringup"))
            / "params/nav2_params.yaml"
        )
        defaults = yaml.safe_load(source.read_text())
        defaults["controller_server"]["ros__parameters"]["FollowPath"]["plugin"] = (
            "other"
        )
        with self.assertRaisesRegex(ValueError, "unsupported Jazzy Nav2 controller"):
            navigation.configured_parameters(defaults, "robot_test", "waffle")


if __name__ == "__main__":
    unittest.main()
