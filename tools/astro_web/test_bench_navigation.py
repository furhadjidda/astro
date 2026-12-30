"""Run inside the Jazzy Distrobox; these tests do not start ROS nodes."""

import ast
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
                self.assertEqual(
                    params["controller_server"]["ros__parameters"]["odom_topic"],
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
                self.assertEqual(smoother["max_accel"], [0.2, 0.0, 0.5])

    def test_navigation_speed_defaults_match_keyboard_teleop(self):
        source = (
            Path(get_package_share_directory("nav2_bringup"))
            / "params/nav2_params.yaml"
        )
        teleop = (
            Path(__file__).resolve().parents[2]
            / "ros2/src/astro_teleop_twist_joy/astro_teleop/script/teleop_keyboard.py"
        )
        constants = {}
        for node in ast.parse(teleop.read_text()).body:
            if isinstance(node, ast.Assign) and len(node.targets) == 1:
                target = node.targets[0]
                if isinstance(target, ast.Name) and target.id.endswith("_MAX_LIN_VEL"):
                    constants[target.id] = ast.literal_eval(node.value)
                elif isinstance(target, ast.Name) and target.id.endswith(
                    "_MAX_ANG_VEL"
                ):
                    constants[target.id] = ast.literal_eval(node.value)
        for model in ("burger", "waffle"):
            with self.subTest(model=model):
                linear = constants[f"{model.upper()}_MAX_LIN_VEL"]
                angular = constants[f"{model.upper()}_MAX_ANG_VEL"]
                params = navigation.configured_parameters(
                    yaml.safe_load(source.read_text()), "robot_test", model
                )
                controller = params["controller_server"]["ros__parameters"][
                    "FollowPath"
                ]
                self.assertEqual(controller["vx_max"], linear)
                self.assertEqual(controller["vx_min"], -linear)
                self.assertEqual(controller["wz_max"], angular)
                behavior = params["behavior_server"]["ros__parameters"]
                self.assertEqual(behavior["max_rotational_vel"], angular)
                smoother = params["velocity_smoother"]["ros__parameters"]
                self.assertEqual(smoother["max_velocity"], [linear, 0.0, angular])
                self.assertEqual(smoother["min_velocity"], [-linear, 0.0, -angular])
                self.assertEqual(smoother["max_accel"], [0.2, 0.0, 0.5])
                self.assertEqual(smoother["max_decel"], [-0.2, 0.0, -0.5])
                docking = params["docking_server"]["ros__parameters"]["controller"]
                self.assertLessEqual(docking["v_linear_max"], linear)

    def test_tuning_applies_to_controller_smoother_and_recovery(self):
        source = (
            Path(get_package_share_directory("nav2_bringup"))
            / "params/nav2_params.yaml"
        )
        tuning = {
            "linear_speed": 0.04,
            "angular_speed": 0.08,
            "linear_accel": 0.1,
            "angular_accel": 0.2,
            "progress_distance": 0.1,
            "progress_time": 20.0,
            "goal_distance": 0.15,
            "goal_angle": 0.3,
        }
        params = navigation.configured_parameters(
            yaml.safe_load(source.read_text()), "robot_test", "burger", tuning
        )
        controller = params["controller_server"]["ros__parameters"]
        self.assertEqual(controller["FollowPath"]["vx_max"], 0.04)
        self.assertEqual(controller["FollowPath"]["vx_min"], -0.04)
        self.assertEqual(controller["FollowPath"]["ax_max"], 0.1)
        self.assertEqual(controller["FollowPath"]["az_max"], 0.2)
        self.assertEqual(
            controller["progress_checker"]["required_movement_radius"], 0.1
        )
        self.assertEqual(
            controller["progress_checker"]["movement_time_allowance"], 20.0
        )
        self.assertEqual(controller["general_goal_checker"]["xy_goal_tolerance"], 0.15)
        self.assertEqual(controller["general_goal_checker"]["yaw_goal_tolerance"], 0.3)
        smoother = params["velocity_smoother"]["ros__parameters"]
        self.assertEqual(smoother["max_velocity"], [0.04, 0.0, 0.08])
        self.assertEqual(smoother["max_accel"], [0.1, 0.0, 0.2])
        self.assertEqual(smoother["max_decel"], [-0.1, 0.0, -0.2])
        behavior = params["behavior_server"]["ros__parameters"]
        self.assertEqual(behavior["min_rotational_vel"], 0.08)
        self.assertEqual(behavior["rotational_acc_lim"], 0.2)
        self.assertEqual(
            params["docking_server"]["ros__parameters"]["controller"]["v_linear_min"],
            0.04,
        )

    def test_launch_expands_without_starting_nodes(self):
        context = launch.LaunchContext()
        context.launch_configurations.update(
            robot_namespace="robot_test",
            robot_model="waffle",
            map="/tmp/unused_map.yaml",
            linear_speed="0.04",
            progress_time="25",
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
            params = yaml.safe_load(Path(files[0]).read_text())
            controller = params["controller_server"]["ros__parameters"]
            self.assertEqual(controller["FollowPath"]["vx_max"], 0.04)
            self.assertEqual(
                controller["progress_checker"]["movement_time_allowance"], 25
            )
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
