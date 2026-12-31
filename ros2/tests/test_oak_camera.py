"""Unit tests for OAK-D Lite launch configuration."""

import importlib.util
import os
import unittest
from pathlib import Path
from unittest.mock import patch

import yaml
from launch import LaunchContext, LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

ROS2 = Path(__file__).resolve().parents[1]
CAMERA = ROS2 / "src/astro_oak_d_lite"
BRINGUP = ROS2 / "src/robot_bringup/launch/robot_base.launch.py"


def load_launch(path):
    """Import a launch file directly from its source path."""
    spec = importlib.util.spec_from_file_location("camera_launch", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def package_share(package):
    """Return local test paths instead of requiring packages to be installed."""
    if package == "astro_oak_d_lite":
        return str(CAMERA)
    if package == "astro_robot_description":
        return str(ROS2 / "src/astro_robot_description")
    if package == "robot_bringup":
        return str(ROS2 / "src/robot_bringup")
    return f"/unused/{package}"


def declare_arguments(description, context):
    """Apply launch-argument defaults to a context, honoring each condition."""
    for action in description.entities:
        if isinstance(action, DeclareLaunchArgument):
            if action.condition is None or action.condition.evaluate(context):
                action.execute(context)


class OakCameraTest(unittest.TestCase):
    """pytest discovers these unittest-style tests.

    They inspect launch descriptions without starting ROS nodes or camera
    hardware.
    """

    def test_camera_modes_select_profiles_and_preserve_overrides(self):
        """Check standalone camera launch behavior for supported modes.

        Each case uses a fresh LaunchContext and checks resolved driver
        arguments. The packaged YAML profiles are checked against their
        RGB/RGBD settings, while an explicit params_file must override the
        profile path. The driver launch is mocked, so this does not test the
        installed driver or a running camera.
        """
        launch = load_launch(CAMERA / "launch/rgb_stereo_smoke.launch.py")
        with patch.object(
            launch, "get_package_share_directory", side_effect=package_share
        ):
            description = launch.generate_launch_description()
        include = next(
            action
            for action in description.entities
            if isinstance(action, IncludeLaunchDescription)
        )
        # Cover default RGBD, explicit RGB/RGBD, and a custom YAML path.
        for settings, filename in (
            ({}, "rgbd_smoke.yaml"),
            ({"camera_mode": "rgb"}, "rgb_smoke.yaml"),
            ({"camera_mode": "rgbd"}, "rgbd_smoke.yaml"),
            ({"camera_mode": "rgb", "params_file": "/custom.yaml"}, "/custom.yaml"),
        ):
            # Keep any failure associated with the exact argument combination.
            with self.subTest(settings=settings):
                context = LaunchContext()
                context.launch_configurations.update(settings)
                declare_arguments(description, context)
                # Resolve substitutions before arguments are passed to the driver.
                arguments = {
                    key: perform_substitutions(
                        context, normalize_to_list_of_substitutions(value)
                    )
                    for key, value in include.launch_arguments
                }
                expected = (
                    filename
                    if filename.startswith("/")
                    else str(CAMERA / "config" / filename)
                )
                self.assertEqual(arguments["params_file"], expected)
                self.assertEqual(arguments["use_rviz"], "False")
                self.assertEqual(arguments["rsp_use_composition"], "false")
                self.assertEqual(arguments["pointcloud.enable"], "false")
                if filename != "/custom.yaml":
                    # Inspect the selected YAML too; forwarding alone would not
                    # catch a profile containing the wrong pipeline settings.
                    params = yaml.safe_load(Path(expected).read_text())["/**"][
                        "ros__parameters"
                    ]
                    rgbd = context.launch_configurations["camera_mode"] == "rgbd"
                    self.assertEqual(
                        params["pipeline_gen"]["i_pipeline_type"].upper(),
                        "RGBD" if rgbd else "RGB",
                    )
                    self.assertEqual(params["pipeline_gen"]["i_enable_rgbd"], rgbd)
                    self.assertTrue(params["rgb"]["i_publish_topic"])
                    if rgbd:
                        self.assertTrue(params["stereo"]["i_publish_topic"])
                        self.assertTrue(params["rgbd"]["i_publish_topic"])
                    else:
                        self.assertFalse(params["rgb"]["i_synced"])
                        self.assertNotIn("stereo", params)
        source = include.launch_description_source
        # Verify the expected path without importing or executing the driver.
        with patch.object(
            source, "_get_launch_description", return_value=LaunchDescription()
        ):
            source.get_launch_description(LaunchContext())
        self.assertEqual(
            source.location, "/unused/depthai_ros_driver_v3/launch/driver.launch.py"
        )
        context = LaunchContext()
        context.launch_configurations["camera_mode"] = "invalid"
        # Unsupported values must be rejected when launch arguments are declared.
        with self.assertRaises(RuntimeError):
            declare_arguments(description, context)

    def test_bringup_is_optional_and_forwards_camera_settings(self):
        """Check how robot_base includes OAK when disabled and when enabled.

        With OAK disabled, the launch should not resolve its package while
        declaring arguments. With OAK enabled, both modes should forward the
        selected profile, name, parent frame, and mount position.
        """
        launch = load_launch(BRINGUP)
        with patch.object(
            launch, "get_package_share_directory", side_effect=package_share
        ), patch("os.path.exists", return_value=True):
            description = launch.generate_launch_description()
        # The camera include is nested in the robot-namespace group.
        group = next(
            action for action in description.entities if isinstance(action, GroupAction)
        )
        include = next(
            action
            for action in group.get_sub_entities()
            if isinstance(action, IncludeLaunchDescription)
            and "camera_mode" in dict(action.launch_arguments)
        )
        with patch.object(FindPackageShare, "find", side_effect=package_share):
            disabled = LaunchContext()
            # Other packages may resolve for unrelated defaults, but OAK must
            # stay unresolved when its conditional arguments are skipped.
            with patch.object(
                FindPackageShare, "find", side_effect=package_share
            ) as find_package:
                declare_arguments(description, disabled)
            resolved_packages = [call.args[0] for call in find_package.call_args_list]
            self.assertNotIn("astro_oak_d_lite", resolved_packages)
            self.assertFalse(include.condition.evaluate(disabled))
            # Use a fresh context per mode so launch settings cannot leak.
            for mode in ("rgb", "rgbd"):
                context = LaunchContext()
                context.launch_configurations.update(
                    {
                        "enable_oak": "true",
                        "oak_camera_mode": mode,
                        "oak_name": "front_oak",
                        "oak_cam_pos_x": "0.15",
                        "robot_namespace": "robot1",
                    }
                )
                declare_arguments(description, context)
                self.assertTrue(include.condition.evaluate(context))
                arguments = {
                    key: perform_substitutions(
                        context, normalize_to_list_of_substitutions(value)
                    )
                    for key, value in include.launch_arguments
                }
                self.assertEqual(arguments["camera_mode"], mode)
                self.assertEqual(arguments["name"], "front_oak")
                self.assertEqual(arguments["parent_frame"], "robot1/base_link")
                self.assertEqual(arguments["cam_pos_x"], "0.15")
                self.assertEqual(
                    arguments["params_file"],
                    str(CAMERA / "config" / f"{mode}_smoke.yaml"),
                )
                context.launch_configurations["oak_params_file"] = "/custom.yaml"
                self.assertEqual(
                    perform_substitutions(
                        context,
                        normalize_to_list_of_substitutions(
                            dict(include.launch_arguments)["params_file"]
                        ),
                    ),
                    "/custom.yaml",
                )

    def test_realsense_rgbd_profile_is_opt_in_and_aligned(self):
        """Check the D455 RGB-D profile without starting camera hardware."""
        launch = load_launch(BRINGUP)
        with patch.object(
            launch, "get_package_share_directory", side_effect=package_share
        ), patch("os.path.exists", return_value=True):
            description = launch.generate_launch_description()
        group = next(
            action for action in description.entities if isinstance(action, GroupAction)
        )
        include = next(
            action
            for action in group.get_sub_entities()
            if isinstance(action, IncludeLaunchDescription)
            and "align_depth.enable" in dict(action.launch_arguments)
        )

        for mode, expected in (
            ("rgb", ("False", "False", "False")),
            ("rgbd", ("True", "True", "True")),
        ):
            with self.subTest(mode=mode):
                context = LaunchContext()
                context.launch_configurations.update(
                    {"enable_realsense": "true", "realsense_camera_mode": mode}
                )
                with patch.object(FindPackageShare, "find", side_effect=package_share):
                    declare_arguments(description, context)
                arguments = {
                    key: perform_substitutions(
                        context, normalize_to_list_of_substitutions(value)
                    )
                    for key, value in include.launch_arguments
                }
                self.assertEqual(
                    (
                        arguments["enable_depth"],
                        arguments["enable_sync"],
                        arguments["align_depth.enable"],
                    ),
                    expected,
                )
                self.assertEqual(arguments["depth_module.depth_profile"], "480x270x15")
                self.assertTrue(Path(arguments["config_file"]).is_file())

    def test_realsense_mount_connects_driver_frame_only_when_enabled(self):
        for model in ("burger", "waffle"):
            with self.subTest(model=model):
                launch = load_launch(BRINGUP)
                mounts = []

                def capture_node(**kwargs):
                    node = Node(**kwargs)
                    if kwargs.get("name") == "realsense_mount_tf":
                        mounts.append((node, kwargs))
                    return node

                with patch.dict(os.environ, {"ASTRO_ROBOT_MODEL": model}), patch.object(
                    launch, "get_package_share_directory", side_effect=package_share
                ), patch("os.path.exists", return_value=True), patch.object(
                    launch, "Node", side_effect=capture_node
                ):
                    description = launch.generate_launch_description()
                self.assertEqual(len(mounts), 1)
                node, mount = mounts[0]
                group = next(
                    action
                    for action in description.entities
                    if isinstance(action, GroupAction)
                )
                self.assertIn(node, group.get_sub_entities())
                self.assertEqual(mount["package"], "tf2_ros")
                self.assertEqual(mount["executable"], "static_transform_publisher")
                disabled = LaunchContext()
                disabled.launch_configurations["enable_realsense"] = "false"
                with patch.object(FindPackageShare, "find", side_effect=package_share):
                    declare_arguments(description, disabled)
                self.assertFalse(mount["condition"].evaluate(disabled))

                for overrides, expected in (
                    ({}, ["0.0"] * 6),
                    (
                        {
                            "realsense_cam_pos_x": "0.12",
                            "realsense_cam_pos_y": "-0.03",
                            "realsense_cam_pos_z": "0.2",
                            "realsense_cam_roll": "0.1",
                            "realsense_cam_pitch": "0.2",
                            "realsense_cam_yaw": "-0.3",
                        },
                        ["0.12", "-0.03", "0.2", "0.1", "0.2", "-0.3"],
                    ),
                ):
                    context = LaunchContext()
                    context.launch_configurations.update(
                        {
                            "enable_realsense": "true",
                            "robot_namespace": "robot2",
                            **overrides,
                        }
                    )
                    with patch.object(
                        FindPackageShare, "find", side_effect=package_share
                    ):
                        declare_arguments(description, context)
                    self.assertTrue(mount["condition"].evaluate(context))
                    arguments = [
                        perform_substitutions(
                            context, normalize_to_list_of_substitutions(arg)
                        )
                        for arg in mount["arguments"]
                    ]
                    self.assertEqual(arguments[1:12:2], expected)
                    self.assertEqual(
                        arguments[0:12:2],
                        ["--x", "--y", "--z", "--roll", "--pitch", "--yaw"],
                    )
                    self.assertEqual(
                        arguments[-4:],
                        [
                            "--frame-id",
                            "robot2/base_link",
                            "--child-frame-id",
                            "camera_link",
                        ],
                    )


if __name__ == "__main__":
    unittest.main()
