"""Unit tests for the workstation RTAB-Map launch configuration."""

import importlib.util
import os
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from launch import LaunchContext
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.utilities import (
    normalize_to_list_of_substitutions,
    perform_substitutions,
)

LAUNCH_FILE = (
    Path(__file__).resolve().parents[1] / "src/astro_slam/launch/rtabmap_rgbd.launch.py"
)


def load_launch():
    """Load the launch file directly from the source tree."""
    spec = importlib.util.spec_from_file_location("rtabmap_rgbd_launch", LAUNCH_FILE)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def prepare_context(description, **overrides):
    """Evaluate launch-argument defaults with optional test overrides."""
    context = LaunchContext()
    context.launch_configurations.update(overrides)
    for action in description.entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    return context


class RtabmapLaunchTest(unittest.TestCase):
    """Inspect launch actions without running RTAB-Map or hardware."""

    def test_profiles_namespace_odometry_and_persistent_database(self):
        """Check the D455 profile and preserve an existing database."""
        launch = load_launch()
        description = launch.generate_launch_description()
        with tempfile.TemporaryDirectory() as temporary_directory:
            database = Path(temporary_directory) / "existing" / "session.db"
            database.parent.mkdir()
            database.write_text("keep this database")
            context = prepare_context(
                description,
                robot_namespace="robot2",
                camera_profile="d455",
                odometry_mode="wheel",
                database_path=str(database),
            )
            callback = next(
                action
                for action in description.entities
                if isinstance(action, OpaqueFunction)
            )
            actions = callback.execute(context)
            include = next(
                action
                for action in actions
                if isinstance(action, IncludeLaunchDescription)
            )
            arguments = dict(include.launch_arguments)
            resolved = {
                name: perform_substitutions(
                    context, normalize_to_list_of_substitutions(value)
                )
                for name, value in arguments.items()
            }

            self.assertEqual(
                resolved["rgb_topic"], "/robot2/camera/camera/color/image_raw"
            )
            self.assertEqual(
                resolved["depth_topic"],
                "/robot2/camera/camera/aligned_depth_to_color/image_raw",
            )
            self.assertEqual(
                resolved["camera_info_topic"],
                "/robot2/camera/camera/color/camera_info",
            )
            self.assertEqual(resolved["frame_id"], "robot2/base_link")
            self.assertEqual(resolved["odom_topic"], "/robot2/odom")
            self.assertEqual(resolved["visual_odometry"], "false")
            self.assertEqual(resolved["publish_tf_map"], "true")
            self.assertEqual(resolved["compressed"], "false")
            self.assertEqual(resolved["database_path"], str(database))
            self.assertEqual(database.read_text(), "keep this database")

    def test_oak_rgbd_odometry_and_session_defaults(self):
        """Check OAK profile defaults and RGB-D visual odometry selection."""
        launch = load_launch()
        description = launch.generate_launch_description()
        with tempfile.TemporaryDirectory() as temporary_directory:
            with patch.dict(os.environ, {"HOME": temporary_directory}):
                context = prepare_context(
                    description,
                    robot_namespace="robot3",
                    camera_profile="oak",
                    odometry_mode="rgbd",
                )
                callback = next(
                    action
                    for action in description.entities
                    if isinstance(action, OpaqueFunction)
                )
                actions = callback.execute(context)

            include = next(
                action
                for action in actions
                if isinstance(action, IncludeLaunchDescription)
            )
            arguments = dict(include.launch_arguments)
            resolved = {
                name: perform_substitutions(
                    context, normalize_to_list_of_substitutions(value)
                )
                for name, value in arguments.items()
            }
            database = Path(temporary_directory) / ".ros/rtabmap/robot3_session.db"
            self.assertEqual(resolved["rgb_topic"], "/robot3/oak/rgb/image_raw")
            self.assertEqual(resolved["depth_topic"], "/robot3/oak/stereo/image_raw")
            self.assertEqual(resolved["visual_odometry"], "true")
            self.assertEqual(resolved["odom_topic"], "/robot3/visual_odom")
            self.assertEqual(resolved["vo_frame_id"], "robot3/odom")
            self.assertEqual(resolved["frame_id"], "robot3/base_footprint")
            self.assertEqual(resolved["publish_tf_odom"], "true")
            self.assertEqual(resolved["database_path"], str(database))
            self.assertTrue(database.parent.is_dir())

    def test_visual_odometry_topic_and_frame_overrides(self):
        launch = load_launch()
        description = launch.generate_launch_description()
        callback = next(
            action
            for action in description.entities
            if isinstance(action, OpaqueFunction)
        )
        with tempfile.TemporaryDirectory() as temporary_directory:
            overrides = {
                "robot_namespace": "robot2",
                "odometry_mode": "rgbd",
                "odom_topic": "/robot2/wheels",
                "visual_odom_topic": "/robot2/vo",
                "base_frame": "custom/base_footprint",
                "database_path": str(Path(temporary_directory) / "session.db"),
            }
            context = prepare_context(description, **overrides)
            include = callback.execute(context)[-1]
            resolved = {
                name: perform_substitutions(
                    context, normalize_to_list_of_substitutions(value)
                )
                for name, value in dict(include.launch_arguments).items()
            }
            self.assertEqual(resolved["odom_topic"], "/robot2/vo")
            self.assertEqual(resolved["frame_id"], "custom/base_footprint")
            overrides["visual_odom_topic"] = "robot2/wheels"
            context = prepare_context(description, **overrides)
            with self.assertRaisesRegex(ValueError, "must differ"):
                callback.execute(context)

    def test_compressed_inputs_use_local_relays_and_sensor_qos(self):
        launch = load_launch()
        description = launch.generate_launch_description()
        with tempfile.TemporaryDirectory() as temporary_directory:
            context = prepare_context(
                description,
                robot_namespace="robot2",
                camera_profile="d455",
                image_transport="compressed",
                database_path=str(Path(temporary_directory) / "session.db"),
            )
            callback = next(
                action
                for action in description.entities
                if isinstance(action, OpaqueFunction)
            )
            with patch.object(launch, "get_package_prefix") as package, patch.object(
                launch, "Node"
            ) as node:
                actions = callback.execute(context)
            self.assertEqual(package.call_count, 3)
            rgb, depth = [call.kwargs for call in node.call_args_list]
            rgb_source = "/robot2/camera/camera/color/image_raw/compressed"
            depth_source = (
                "/robot2/camera/camera/aligned_depth_to_color/image_raw/"
                "compressedDepth"
            )
            self.assertIn(("in/compressed", rgb_source), rgb["remappings"])
            self.assertIn(("in/compressedDepth", depth_source), depth["remappings"])
            self.assertEqual(rgb["parameters"][0]["in_transport"], "compressed")
            self.assertEqual(depth["parameters"][0]["in_transport"], "compressedDepth")
            for relay, source in ((rgb, rgb_source), (depth, depth_source)):
                self.assertEqual(
                    relay["parameters"][0][
                        f"qos_overrides.{source}.subscription.reliability"
                    ],
                    "best_effort",
                )
            include = next(
                action
                for action in actions
                if isinstance(action, IncludeLaunchDescription)
            )
            arguments = dict(include.launch_arguments)
            resolved = {
                name: perform_substitutions(
                    context, normalize_to_list_of_substitutions(value)
                )
                for name, value in arguments.items()
            }
            self.assertEqual(
                resolved["rgb_topic"], "/robot2/astro_rtabmap/rgb/image_raw"
            )
            self.assertEqual(
                resolved["depth_topic"], "/robot2/astro_rtabmap/depth/image_raw"
            )
            self.assertEqual(resolved["compressed"], "false")

    def test_compressed_mode_reports_missing_plugins(self):
        launch = load_launch()
        description = launch.generate_launch_description()
        with tempfile.TemporaryDirectory() as temporary_directory:
            context = prepare_context(
                description,
                image_transport="compressed",
                database_path=str(Path(temporary_directory) / "session.db"),
            )
            callback = next(
                action
                for action in description.entities
                if isinstance(action, OpaqueFunction)
            )
            with patch.object(
                launch, "get_package_prefix", side_effect=LookupError("missing plugin")
            ), self.assertRaisesRegex(LookupError, "missing plugin"):
                callback.execute(context)

    def test_compressed_relays_respect_topic_overrides_and_qos(self):
        launch = load_launch()
        description = launch.generate_launch_description()
        callback = next(
            action
            for action in description.entities
            if isinstance(action, OpaqueFunction)
        )
        with tempfile.TemporaryDirectory() as temporary_directory:
            for qos, reliability in (("0", None), ("1", "reliable")):
                with self.subTest(qos=qos):
                    context = prepare_context(
                        description,
                        image_transport="compressed",
                        rgb_topic="/custom/rgb",
                        depth_topic="/custom/depth",
                        qos=qos,
                        database_path=str(Path(temporary_directory) / "session.db"),
                    )
                    with patch.object(launch, "get_package_prefix"), patch.object(
                        launch, "Node"
                    ) as node:
                        callback.execute(context)
                    for relay, transport, source in (
                        (node.call_args_list[0].kwargs, "compressed", "/custom/rgb"),
                        (
                            node.call_args_list[1].kwargs,
                            "compressedDepth",
                            "/custom/depth",
                        ),
                    ):
                        compressed = f"{source}/{transport}"
                        self.assertIn(
                            (f"in/{transport}", compressed), relay["remappings"]
                        )
                        key = f"qos_overrides.{compressed}.subscription.reliability"
                        self.assertEqual(relay["parameters"][0].get(key), reliability)


if __name__ == "__main__":
    unittest.main()
