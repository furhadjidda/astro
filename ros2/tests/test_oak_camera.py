import importlib.util
from pathlib import Path
import unittest
from unittest.mock import patch

import yaml
from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
from launch_ros.substitutions import FindPackageShare


ROS2 = Path(__file__).resolve().parents[1]
CAMERA = ROS2 / "src/astro_oak_d_lite"
BRINGUP = ROS2 / "src/robot_bringup/launch/robot_base.launch.py"


def load_launch(path):
    spec = importlib.util.spec_from_file_location("camera_launch", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def package_share(package):
    if package == "astro_oak_d_lite":
        return str(CAMERA)
    if package == "astro_robot_description":
        return str(ROS2 / "src/astro_robot_description")
    return f"/unused/{package}"


def declare_arguments(description, context):
    for action in description.entities:
        if isinstance(action, DeclareLaunchArgument):
            if action.condition is None or action.condition.evaluate(context):
                action.execute(context)


class OakCameraTest(unittest.TestCase):
    def test_camera_modes_select_profiles_and_preserve_overrides(self):
        launch = load_launch(CAMERA / "launch/rgb_stereo_smoke.launch.py")
        with patch.object(launch, "get_package_share_directory", side_effect=package_share):
            description = launch.generate_launch_description()
        include = next(action for action in description.entities
                       if isinstance(action, IncludeLaunchDescription))
        for settings, filename in (
            ({}, "rgbd_smoke.yaml"),
            ({"camera_mode": "rgb"}, "rgb_smoke.yaml"),
            ({"camera_mode": "rgbd"}, "rgbd_smoke.yaml"),
            ({"camera_mode": "rgb", "params_file": "/custom.yaml"}, "/custom.yaml"),
        ):
            with self.subTest(settings=settings):
                context = LaunchContext()
                context.launch_configurations.update(settings)
                declare_arguments(description, context)
                arguments = {key: perform_substitutions(context, normalize_to_list_of_substitutions(value))
                             for key, value in include.launch_arguments}
                expected = filename if filename.startswith("/") else str(CAMERA / "config" / filename)
                self.assertEqual(arguments["params_file"], expected)
                self.assertEqual(arguments["use_rviz"], "False")
                self.assertEqual(arguments["pointcloud.enable"], "false")
                if filename != "/custom.yaml":
                    params = yaml.safe_load(Path(expected).read_text())["/**"]["ros__parameters"]
                    rgbd = context.launch_configurations["camera_mode"] == "rgbd"
                    self.assertEqual(params["pipeline_gen"]["i_pipeline_type"].upper(),
                                     "RGBD" if rgbd else "RGB")
                    self.assertEqual(params["pipeline_gen"]["i_enable_rgbd"], rgbd)
                    self.assertTrue(params["rgb"]["i_publish_topic"])
                    if rgbd:
                        self.assertTrue(params["stereo"]["i_publish_topic"])
                        self.assertTrue(params["rgbd"]["i_publish_topic"])
                    else:
                        self.assertFalse(params["rgb"]["i_synced"])
                        self.assertNotIn("stereo", params)
        source = include.launch_description_source
        with patch.object(source, "_get_launch_description", return_value=LaunchDescription()):
            source.get_launch_description(LaunchContext())
        self.assertEqual(source.location, "/unused/depthai_ros_driver_v3/launch/driver.launch.py")
        context = LaunchContext()
        context.launch_configurations["camera_mode"] = "invalid"
        with self.assertRaises(RuntimeError):
            declare_arguments(description, context)

    def test_bringup_is_optional_and_forwards_camera_settings(self):
        launch = load_launch(BRINGUP)
        with patch.object(launch, "get_package_share_directory", side_effect=package_share), \
                patch("os.path.exists", return_value=True):
            description = launch.generate_launch_description()
        include = next(
            action for action in description.entities
            if isinstance(action, IncludeLaunchDescription)
            and "camera_mode" in dict(action.launch_arguments)
        )
        with patch.object(FindPackageShare, "find", side_effect=package_share):
            disabled = LaunchContext()
            with patch.object(FindPackageShare, "find", side_effect=AssertionError("optional package resolved")):
                declare_arguments(description, disabled)
            self.assertFalse(include.condition.evaluate(disabled))
            for mode in ("rgb", "rgbd"):
                context = LaunchContext()
                context.launch_configurations.update({
                    "enable_oak": "true", "oak_camera_mode": mode,
                    "oak_name": "front_oak", "oak_cam_pos_x": "0.15",
                })
                declare_arguments(description, context)
                self.assertTrue(include.condition.evaluate(context))
                arguments = {key: perform_substitutions(context, normalize_to_list_of_substitutions(value))
                             for key, value in include.launch_arguments}
                self.assertEqual(arguments["camera_mode"], mode)
                self.assertEqual(arguments["name"], "front_oak")
                self.assertEqual(arguments["parent_frame"], "base_link")
                self.assertEqual(arguments["cam_pos_x"], "0.15")
                self.assertEqual(arguments["params_file"], str(CAMERA / "config" / f"{mode}_smoke.yaml"))
                context.launch_configurations["oak_params_file"] = "/custom.yaml"
                self.assertEqual(perform_substitutions(
                    context, normalize_to_list_of_substitutions(dict(include.launch_arguments)["params_file"])),
                                 "/custom.yaml")


if __name__ == "__main__":
    unittest.main()
