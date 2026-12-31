"""Tests for robot model, ROS launch, and Pi deployment configuration."""

import hashlib
import importlib.util
import math
import os
import shutil
import subprocess
import sys
import tempfile
import types
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path
from unittest.mock import patch

import yaml

ROS2 = Path(__file__).resolve().parents[1]
DESCRIPTION = ROS2 / "src/astro_robot_description"
NAVIGATION = ROS2 / "src/astro_navigation"
DESCRIPTION_LAUNCHES = (
    ROS2 / "src/robot_bringup/launch/robot_base.launch.py",
    DESCRIPTION / "launch/astro_robot_description.launch.py",
)
SLAM_LAUNCHES = (
    ROS2 / "src/astro_cartographer/launch/cartographer.launch.py",
    ROS2 / "src/astro_slam/launch/astro_slam.launch.py",
)


class Action:
    def __init__(self, *args, **kwargs):
        self.args = args
        self.kwargs = kwargs


class LaunchConfiguration(Action):
    def perform(self, overrides):
        if self.args[0] in overrides:
            return overrides[self.args[0]]
        default = self.kwargs["default"]
        return default.perform(overrides) if isinstance(default, Action) else default


class PythonExpression(Action):
    def perform(self, overrides):
        expression = "".join(
            part.perform(overrides) if isinstance(part, Action) else part
            for part in self.args[0]
        )
        return str(eval(expression, {"__builtins__": {}}))


class LaunchDescription:
    def __init__(self, actions=None):
        self.actions = actions or []

    def add_action(self, action):
        self.actions.append(action)


def module(name, **attributes):
    result = types.ModuleType(name)
    result.__dict__.update(attributes)
    return result


class RobotModelTest(unittest.TestCase):
    """Inspect robot launch descriptions using lightweight ROS API stand-ins."""

    def setUp(self):
        modules = {
            "launch": module("launch", LaunchDescription=LaunchDescription),
            "launch.actions": module(
                "launch.actions",
                DeclareLaunchArgument=Action,
                GroupAction=Action,
                IncludeLaunchDescription=Action,
                LogInfo=Action,
            ),
            "launch_ros": module("launch_ros"),
            "launch_ros.actions": module(
                "launch_ros.actions", Node=Action, PushRosNamespace=Action
            ),
            "launch_ros.parameter_descriptions": module(
                "launch_ros.parameter_descriptions", ParameterValue=Action
            ),
            "launch_ros.substitutions": module(
                "launch_ros.substitutions", FindPackageShare=Action
            ),
            "launch.substitutions": module(
                "launch.substitutions",
                LaunchConfiguration=LaunchConfiguration,
                PathJoinSubstitution=Action,
                PythonExpression=PythonExpression,
                ThisLaunchFileDir=Action,
            ),
            "launch.launch_description_sources": module(
                "launch.launch_description_sources",
                FrontendLaunchDescriptionSource=Action,
                PythonLaunchDescriptionSource=Action,
            ),
            "launch.conditions": module(
                "launch.conditions", IfCondition=Action, UnlessCondition=Action
            ),
            "ament_index_python": module("ament_index_python"),
            "ament_index_python.packages": module(
                "ament_index_python.packages",
                get_package_share_directory=lambda package: str(
                    NAVIGATION if package == "astro_navigation2" else DESCRIPTION
                ),
            ),
        }
        self.modules = patch.dict(sys.modules, modules)
        self.modules.start()
        self.addCleanup(self.modules.stop)

    def load_launch(self, path):
        spec = importlib.util.spec_from_file_location("robot_launch", path)
        launch = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(launch)
        return launch

    @staticmethod
    def actions(description):
        result = []
        for action in description.actions:
            result.append(action)
            if isinstance(action, Action):
                result.extend(action.kwargs.get("actions", []))
        return result

    def test_selected_model_is_published(self):
        """Check default and explicit models select the matching robot URDF."""
        for path in DESCRIPTION_LAUNCHES:
            for value, expected in (
                (None, "waffle"),
                ("waffle", "waffle"),
                ("burger", "burger"),
            ):
                with self.subTest(path=path, value=value), patch.dict(
                    os.environ, {}, clear=True
                ):
                    if value is not None:
                        os.environ["ASTRO_ROBOT_MODEL"] = value
                    with patch("os.path.exists", return_value=True):
                        description = self.load_launch(
                            path
                        ).generate_launch_description()
                    publisher = next(
                        action
                        for action in self.actions(description)
                        if action.kwargs.get("name") == "robot_state_publisher"
                    )
                    urdf = DESCRIPTION / "urdf" / f"{expected}.urdf"
                    self.assertEqual(publisher.kwargs["arguments"], [str(urdf)])
                    self.assertEqual(
                        publisher.kwargs["parameters"][0]["robot_description"],
                        urdf.read_text(),
                    )

    def test_navigation_selects_model_and_preserves_override(self):
        """Check navigation selects each model's YAML and forwards its argument."""
        path = NAVIGATION / "launch/navigation2.launch.py"
        for value, expected in (
            (None, "waffle"),
            ("waffle", "waffle"),
            ("burger", "burger"),
        ):
            with self.subTest(value=value), patch.dict(os.environ, {}, clear=True):
                if value is not None:
                    os.environ["ASTRO_ROBOT_MODEL"] = value
                description = self.load_launch(path).generate_launch_description()
                argument = next(
                    action
                    for action in self.actions(description)
                    if action.args and action.args[0] == "params_file"
                )
                config = argument.kwargs["default_value"]
                self.assertEqual(config.args[0], "params_file")
                self.assertEqual(
                    config.kwargs["default"],
                    str(NAVIGATION / "param" / f"{expected}.yaml"),
                )
                include = next(
                    action
                    for action in self.actions(description)
                    if "launch_arguments" in action.kwargs
                )
                self.assertIs(
                    dict(include.kwargs["launch_arguments"])["params_file"], config
                )

    def test_bringup_selects_lidar_defaults_independently_of_robot_model(self):
        """Check lidar defaults do not depend on Burger versus Waffle.

        The lidar model chooses its default baud rate and scan mode, while
        explicit launch overrides must still take precedence.
        """
        path = DESCRIPTION_LAUNCHES[0]
        for model in (None, "waffle", "burger"):
            with self.subTest(model=model), patch.dict(os.environ, {}, clear=True):
                if model is not None:
                    os.environ["ASTRO_ROBOT_MODEL"] = model
                with patch("os.path.exists", return_value=True):
                    description = self.load_launch(path).generate_launch_description()
                lidar = next(
                    action
                    for action in self.actions(description)
                    if action.kwargs.get("name") == "sllidar_node"
                )
                model_argument = next(
                    action
                    for action in self.actions(description)
                    if action.args and action.args[0] == "lidar_model"
                )
                self.assertEqual(model_argument.kwargs["default_value"], "c1")
                self.assertEqual(model_argument.kwargs["choices"], ["a1", "c1"])
                for selected, baud, scan in (
                    (None, "460800", "Standard"),
                    ("c1", "460800", "Standard"),
                    ("a1", "115200", ""),
                ):
                    overrides = {} if selected is None else {"lidar_model": selected}
                    with self.subTest(lidar_model=selected):
                        for name, expected in (
                            ("serial_baudrate", baud),
                            ("scan_mode", scan),
                        ):
                            argument = next(
                                action
                                for action in self.actions(description)
                                if action.args and action.args[0] == name
                            )
                            config = argument.kwargs["default_value"]
                            self.assertEqual(config.args[0], name)
                            self.assertEqual(config.perform(overrides), expected)
                            self.assertIs(lidar.kwargs["parameters"][0][name], config)
                            self.assertEqual(
                                config.perform({**overrides, name: "custom"}),
                                "custom",
                            )

    def test_bringup_uses_robot_namespace_for_group_and_frames(self):
        """Check the configured namespace is applied to the group and TF frames."""
        with patch.dict(
            os.environ,
            {"ASTRO_ROBOT_NAMESPACE": "robot2"},
            clear=True,
        ), patch("os.path.exists", return_value=True):
            description = self.load_launch(
                DESCRIPTION_LAUNCHES[0]
            ).generate_launch_description()
        group = next(
            action for action in description.actions if action.kwargs.get("actions")
        )
        namespace_action = group.kwargs["actions"][0]
        self.assertEqual(namespace_action.args[0].perform({}), "robot2")
        static_frames = []
        for action in group.kwargs["actions"]:
            if action.kwargs.get("package") != "tf2_ros":
                continue
            arguments = action.kwargs["arguments"]
            if "--frame-id" in arguments:
                frames = [
                    arguments[arguments.index("--frame-id") + 1],
                    arguments[arguments.index("--child-frame-id") + 1],
                ]
            else:
                frames = arguments[-2:]
            static_frames.append(
                [
                    frame.perform({}) if isinstance(frame, Action) else frame
                    for frame in frames
                ]
            )
        self.assertIn(["robot2/base_link", "robot2/laser"], static_frames)
        self.assertIn(["robot2/base_link", "camera_link"], static_frames)
        # The URDF and odometry own these parents; a second one breaks the TF tree.
        for _, child in static_frames:
            self.assertNotIn(child, ("robot2/base_link", "robot2/base_footprint"))

    def test_bringup_forwards_odom_tf_switch_to_both_odom_sources(self):
        with patch.dict(os.environ, {}, clear=True), patch(
            "os.path.exists", return_value=True
        ):
            description = self.load_launch(
                DESCRIPTION_LAUNCHES[0]
            ).generate_launch_description()
        actions = self.actions(description)
        argument = next(
            action
            for action in actions
            if action.args and action.args[0] == "publish_odom_tf"
        )
        self.assertEqual(argument.kwargs["default_value"], "true")
        for package in ("astro_dynamixel_odometry", "astro_odometry_tf_broadcaster"):
            node = next(
                action for action in actions if action.kwargs.get("package") == package
            )
            parameters = node.kwargs["parameters"]
            tf_parameter = next(
                item["publish_odom_tf"]
                for item in parameters
                if isinstance(item, dict) and "publish_odom_tf" in item
            )
            self.assertEqual(tf_parameter.kwargs["value_type"], bool)
            self.assertEqual(tf_parameter.args[0].args[0], "publish_odom_tf")

    def test_slam_launches_share_robot_namespace_and_lua_frame_prefix(self):
        """Check both SLAM launchers namespace nodes and Cartographer frames."""
        with patch.dict(
            os.environ,
            {"ASTRO_ROBOT_NAMESPACE": "robot2"},
            clear=True,
        ):
            for path in SLAM_LAUNCHES:
                with self.subTest(path=path):
                    description = self.load_launch(path).generate_launch_description()
                    group = next(
                        action
                        for action in description.actions
                        if action.kwargs.get("actions")
                    )
                    namespace_action = group.kwargs["actions"][0]
                    self.assertEqual(
                        namespace_action.args[0].perform({}),
                        "robot2",
                    )
                    cartographer = next(
                        action
                        for action in group.kwargs["actions"]
                        if action.kwargs.get("package") == "cartographer_ros"
                    )
                    self.assertEqual(
                        cartographer.kwargs["additional_env"][
                            "ASTRO_ROBOT_NAMESPACE"
                        ].perform({}),
                        "robot2",
                    )
                    lua_config = path.parent.parent / "config/astro_lds_2d.lua"
                    self.assertIn(
                        'os.getenv("ASTRO_ROBOT_NAMESPACE")',
                        lua_config.read_text(),
                    )

    def test_slam_launch_connects_filtered_imu_to_cartographer(self):
        """Check the filtered IMU output is connected to Cartographer."""
        path = SLAM_LAUNCHES[1]
        description = self.load_launch(path).generate_launch_description()
        group = next(
            action for action in description.actions if action.kwargs.get("actions")
        )
        cartographer = next(
            action
            for action in group.kwargs["actions"]
            if action.kwargs.get("package") == "cartographer_ros"
        )
        self.assertIn(("imu", "imu/data"), cartographer.kwargs["remappings"])
        lua_config = path.parent.parent / "config/astro_lds_2d.lua"
        self.assertIn(
            "TRAJECTORY_BUILDER_2D.use_imu_data = true",
            lua_config.read_text(),
        )

    def test_bringup_selects_the_configured_microros_agent(self):
        """Check the selected micro-ROS transport enables only its matching agent."""
        with patch.dict(os.environ, {}, clear=True), patch(
            "os.path.exists", return_value=True
        ):
            description = self.load_launch(
                DESCRIPTION_LAUNCHES[0]
            ).generate_launch_description()
        agents = {
            action.kwargs["name"]: action
            for action in self.actions(description)
            if action.kwargs.get("name")
            in ("micro_ros_agent_udp", "micro_ros_agent_serial")
        }
        udp = agents["micro_ros_agent_udp"]
        self.assertEqual(udp.kwargs["arguments"][:2], ["udp4", "--port"])
        self.assertEqual(
            udp.kwargs["arguments"][2].perform({"microros_udp_port": "8888"}), "8888"
        )
        self.assertEqual(udp.kwargs["output"], "screen")
        for enabled, transport, selected in (
            ("true", "udp", "micro_ros_agent_udp"),
            ("true", "serial", "micro_ros_agent_serial"),
            ("false", "udp", None),
        ):
            settings = {"enable_microros": enabled, "microros_transport": transport}
            for name, agent in agents.items():
                expression = agent.kwargs["condition"].args[0]
                self.assertEqual(
                    expression.perform(settings) == "True", name == selected
                )

    def test_foxglove_is_optional_and_outside_robot_namespace(self):
        """Check Foxglove defaults off and its bridge include is outside the robot group."""
        with patch.dict(os.environ, {}, clear=True), patch(
            "os.path.exists", return_value=True
        ):
            description = self.load_launch(
                DESCRIPTION_LAUNCHES[0]
            ).generate_launch_description()
        argument = next(
            action
            for action in description.actions
            if action.args and action.args[0] == "enable_foxglove"
        )
        self.assertEqual(argument.kwargs["default_value"], "false")
        include = next(
            action
            for action in description.actions
            if dict(action.kwargs.get("launch_arguments", []))
            == {"address": "127.0.0.1", "port": "8765"}
        )
        self.assertEqual(include.kwargs["condition"].args[0].args[0], "enable_foxglove")
        path = include.args[0].args[0].args[0]
        self.assertEqual(path[0].args[0], "foxglove_bridge")
        self.assertEqual(path[1:], ["launch", "foxglove_bridge_launch.xml"])

    def test_invalid_model_is_rejected(self):
        """Reject an unsupported robot model in every supported launch entry point."""
        paths = (*DESCRIPTION_LAUNCHES, NAVIGATION / "launch/navigation2.launch.py")
        for path in paths:
            with self.subTest(path=path), patch.dict(
                os.environ, {"ASTRO_ROBOT_MODEL": "../burger"}
            ):
                with self.assertRaisesRegex(ValueError, "Unsupported robot model"):
                    self.load_launch(path).generate_launch_description()

    def test_burger_meshes_resolve_in_description_package(self):
        """Check Burger mesh URIs point to files inside the description package."""
        root = ET.parse(DESCRIPTION / "urdf/burger.urdf").getroot()
        meshes = root.findall(".//mesh")
        self.assertTrue(meshes)
        for mesh in meshes:
            uri = mesh.attrib["filename"]
            prefix = "package://astro_robot_description/"
            self.assertTrue(uri.startswith(prefix), uri)
            self.assertTrue((DESCRIPTION / uri[len(prefix) :]).is_file(), uri)

    def test_burger_costmaps_cover_documented_dimensions(self):
        """Check the Burger costmap radius covers the robot footprint and margin."""
        params = yaml.safe_load((NAVIGATION / "param/burger.yaml").read_text())
        local = params["local_costmap"]["local_costmap"]["ros__parameters"][
            "robot_radius"
        ]
        global_radius = params["global_costmap"]["global_costmap"]["ros__parameters"][
            "robot_radius"
        ]
        self.assertEqual(local, global_radius)
        self.assertGreaterEqual(local, math.hypot(0.138 / 2 + 0.032, 0.178 / 2))

    def test_waffle_costmaps_cover_urdf_base_collision_box(self):
        params = yaml.safe_load((NAVIGATION / "param/waffle.yaml").read_text())
        urdf = ET.parse(ROS2 / "src/robot_bringup/urdf/waffle.urdf.xacro")
        collision = urdf.find("./link[@name='base_link']/collision")
        origin = [float(value) for value in collision.find("origin").get("xyz").split()]
        size = [
            float(value) for value in collision.find("geometry/box").get("size").split()
        ]
        corner_radius = math.hypot(
            abs(origin[0]) + size[0] / 2, abs(origin[1]) + size[1] / 2
        )
        for costmap in ("local_costmap", "global_costmap"):
            with self.subTest(costmap=costmap):
                radius = params[costmap][costmap]["ros__parameters"]["robot_radius"]
                self.assertGreaterEqual(radius, corner_radius)


class PiMicroRosTest(unittest.TestCase):
    """Check deployment configuration and scripts without deploying to a robot."""

    @unittest.skipUnless(
        shutil.which("docker") and shutil.which("make"),
        "Docker Compose and make required",
    )
    def test_foxglove_deployment_option(self):
        """Check Foxglove defaults, opt-in forwarding, and invalid-value rejection."""
        if subprocess.run(
            ["docker", "compose", "version"], capture_output=True
        ).returncode:
            self.skipTest("Docker Compose plugin required")
        env = os.environ.copy()
        env.pop("ENABLE_FOXGLOVE", None)
        for overrides, enabled in (
            ({}, "false"),
            ({"ENABLE_FOXGLOVE": "true"}, "true"),
        ):
            settings = {**env, **overrides}
            config = subprocess.run(
                ["docker", "compose", "-f", str(ROS2 / "docker-compose.yml"), "config"],
                env=settings,
                capture_output=True,
                text=True,
                check=True,
            )
            service = yaml.safe_load(config.stdout)["services"]["ros"]
            self.assertEqual(service["network_mode"], "host")
            self.assertIn(f"enable_foxglove:={enabled}", service["command"])
            command = subprocess.run(
                ["make", "-C", str(ROS2), "-n", "deploy", "PI=pi.local"],
                env=settings,
                capture_output=True,
                text=True,
                check=True,
            )
            self.assertIn(f"ENABLE_FOXGLOVE='{enabled}'", command.stdout)
        result = subprocess.run(
            [
                "make",
                "-C",
                str(ROS2),
                "-n",
                "deploy",
                "PI=pi.local",
                "ENABLE_FOXGLOVE=maybe",
            ],
            env=env,
            capture_output=True,
            text=True,
        )
        self.assertNotEqual(result.returncode, 0)

    @unittest.skipUnless(
        shutil.which("docker") and shutil.which("make"),
        "Docker Compose and make required",
    )
    def test_deployment_defaults_and_serial_override(self):
        """Check default UDP settings and explicit serial/port overrides."""
        if subprocess.run(
            ["docker", "compose", "version"], capture_output=True
        ).returncode:
            self.skipTest("Docker Compose plugin required")
        env = os.environ.copy()
        env.pop("MICROROS_TRANSPORT", None)
        env.pop("MICROROS_UDP_PORT", None)
        for overrides, transport, port in (
            ({}, "udp", "8888"),
            (
                {"MICROROS_TRANSPORT": "serial", "MICROROS_UDP_PORT": "9999"},
                "serial",
                "9999",
            ),
        ):
            with self.subTest(transport=transport):
                settings = {**env, **overrides}
                config = subprocess.run(
                    [
                        "docker",
                        "compose",
                        "-f",
                        str(ROS2 / "docker-compose.yml"),
                        "config",
                    ],
                    env=settings,
                    capture_output=True,
                    text=True,
                    check=True,
                )
                service = yaml.safe_load(config.stdout)["services"]["ros"]
                self.assertEqual(service["network_mode"], "host")
                self.assertIn(f"microros_transport:={transport}", service["command"])
                self.assertIn(f"microros_udp_port:={port}", service["command"])
                command = subprocess.run(
                    ["make", "-C", str(ROS2), "-n", "logs", "PI=pi.local"],
                    env=settings,
                    capture_output=True,
                    text=True,
                    check=True,
                )
                self.assertIn(f"MICROROS_TRANSPORT='{transport}'", command.stdout)
                self.assertIn(f"MICROROS_UDP_PORT='{port}'", command.stdout)

    @unittest.skipUnless(
        shutil.which("docker") and shutil.which("make"),
        "Docker Compose and make required",
    )
    def test_realsense_deployment_for_both_models_and_camera_combinations(self):
        """Check RealSense settings for both robots and OAK enablement combinations."""
        if subprocess.run(
            ["docker", "compose", "version"], capture_output=True
        ).returncode:
            self.skipTest("Docker Compose plugin required")
        env = os.environ.copy()
        env.pop("ENABLE_REALSENSE", None)
        env.pop("REALSENSE_CAMERA_MODE", None)
        for model in ("burger", "waffle"):
            for enabled in (None, "false", "true"):
                for oak in ("false", "true"):
                    with self.subTest(model=model, enabled=enabled, oak=oak):
                        settings = {
                            **env,
                            "ASTRO_ROBOT_MODEL": model,
                            "ENABLE_OAK": oak,
                        }
                        if enabled is not None:
                            settings["ENABLE_REALSENSE"] = enabled
                        config = subprocess.run(
                            [
                                "docker",
                                "compose",
                                "-f",
                                str(ROS2 / "docker-compose.yml"),
                                "config",
                            ],
                            env=settings,
                            capture_output=True,
                            text=True,
                            check=True,
                        )
                        service = yaml.safe_load(config.stdout)["services"]["ros"]
                        self.assertEqual(
                            service["environment"]["ASTRO_ROBOT_MODEL"], model
                        )
                        self.assertIn(
                            f"enable_realsense:={enabled or 'false'}",
                            service["command"],
                        )
                        self.assertIn(f"enable_oak:={oak}", service["command"])
                        self.assertIn("realsense_camera_mode:=rgb", service["command"])
        config = subprocess.run(
            ["docker", "compose", "-f", str(ROS2 / "docker-compose.yml"), "config"],
            env={**env, "REALSENSE_CAMERA_MODE": "rgbd"},
            capture_output=True,
            text=True,
            check=True,
        )
        self.assertIn(
            "realsense_camera_mode:=rgbd",
            yaml.safe_load(config.stdout)["services"]["ros"]["command"],
        )

    @unittest.skipUnless(shutil.which("docker"), "Docker Compose required")
    def test_compose_odom_tf_setting_defaults_on_and_can_be_disabled(self):
        if subprocess.run(
            ["docker", "compose", "version"], capture_output=True
        ).returncode:
            self.skipTest("Docker Compose plugin required")
        env = os.environ.copy()
        env.pop("PUBLISH_ODOM_TF", None)
        for value in (None, "false"):
            settings = {**env}
            if value is not None:
                settings["PUBLISH_ODOM_TF"] = value
            config = subprocess.run(
                ["docker", "compose", "-f", str(ROS2 / "docker-compose.yml"), "config"],
                env=settings,
                capture_output=True,
                text=True,
                check=True,
            )
            command = yaml.safe_load(config.stdout)["services"]["ros"]["command"]
            self.assertIn(f"publish_odom_tf:={value or 'true'}", command)

    @unittest.skipUnless(shutil.which("make"), "make required")
    def test_make_forwards_and_validates_odom_tf_setting(self):
        for target in (
            "deploy",
            "logs",
            "overlay-init",
            "overlay-deploy",
            "overlay-reset",
        ):
            command = subprocess.run(
                [
                    "make",
                    "-C",
                    str(ROS2),
                    "-n",
                    target,
                    "PI=pi.local",
                    "PUBLISH_ODOM_TF=false",
                ],
                capture_output=True,
                text=True,
                check=True,
            )
            self.assertRegex(command.stdout, r"""PUBLISH_ODOM_TF=['"]false['"]""")
        invalid = subprocess.run(
            [
                "make",
                "-C",
                str(ROS2),
                "-n",
                "logs",
                "PI=pi.local",
                "PUBLISH_ODOM_TF=no",
            ],
            capture_output=True,
            text=True,
        )
        self.assertNotEqual(invalid.returncode, 0)
        self.assertIn("PUBLISH_ODOM_TF must be true or false", invalid.stderr)

    @unittest.skipUnless(shutil.which("make"), "make required")
    def test_realsense_make_forwarding_and_validation(self):
        """Check Make targets forward RealSense settings and reject invalid values.

        Commands run with make's dry-run flag, so this does not deploy or flash.
        """
        env = os.environ.copy()
        env.pop("ENABLE_REALSENSE", None)
        env.pop("REALSENSE_CAMERA_MODE", None)
        with tempfile.TemporaryDirectory() as directory:
            venv = Path(directory)
            (venv / "bin").mkdir()
            (venv / "bin/activate").touch()
            for enabled in (None, "false", "true"):
                for target in (
                    "deploy",
                    "logs",
                    "overlay-init",
                    "overlay-deploy",
                    "overlay-reset",
                ):
                    for flash in (False, True) if target == "deploy" else (False,):
                        with self.subTest(enabled=enabled, target=target, flash=flash):
                            args = [
                                "make",
                                "-C",
                                str(ROS2),
                                "-n",
                                target,
                                "PI=pi.local",
                            ]
                            if enabled is not None:
                                args.append(f"ENABLE_REALSENSE={enabled}")
                            if flash:
                                args.extend(
                                    [
                                        "FLASH_FIRMWARE=1",
                                        f"ZEPHYR_VENV={venv}",
                                        f"ZEPHYR_SDK_INSTALL_DIR={venv}",
                                    ]
                                )
                            result = subprocess.run(
                                args,
                                env=env,
                                capture_output=True,
                                text=True,
                                check=True,
                            )
                            quote = (
                                "'"
                                if target == "logs"
                                or (target == "deploy" and not flash)
                                else '"'
                            )
                            self.assertIn(
                                f"ENABLE_REALSENSE={quote}{enabled or 'false'}{quote}",
                                result.stdout,
                            )
                            self.assertIn(
                                f"REALSENSE_CAMERA_MODE={quote}rgb{quote}",
                                result.stdout,
                            )
                            args.append("REALSENSE_CAMERA_MODE=rgbd")
                            selected = subprocess.run(
                                args,
                                env=env,
                                capture_output=True,
                                text=True,
                                check=True,
                            )
                            self.assertIn(
                                f"REALSENSE_CAMERA_MODE={quote}rgbd{quote}",
                                selected.stdout,
                            )
        invalid = subprocess.run(
            [
                "make",
                "-C",
                str(ROS2),
                "-n",
                "deploy",
                "PI=pi.local",
                "ENABLE_REALSENSE=maybe",
            ],
            env=env,
            capture_output=True,
            text=True,
        )
        self.assertNotEqual(invalid.returncode, 0)
        self.assertIn("ENABLE_REALSENSE must be true or false", invalid.stderr)
        invalid_mode = subprocess.run(
            [
                "make",
                "-C",
                str(ROS2),
                "-n",
                "deploy",
                "PI=pi.local",
                "REALSENSE_CAMERA_MODE=invalid",
            ],
            env=env,
            capture_output=True,
            text=True,
        )
        self.assertNotEqual(invalid_mode.returncode, 0)
        self.assertIn("REALSENSE_CAMERA_MODE must be rgb or rgbd", invalid_mode.stderr)

    @unittest.skipUnless(
        shutil.which("docker") and shutil.which("make"),
        "Docker Compose and make required",
    )
    def test_oak_deployment_defaults_and_modes(self):
        """Check OAK deployment defaults, RGB/RGBD selection, and validation."""
        if subprocess.run(
            ["docker", "compose", "version"], capture_output=True
        ).returncode:
            self.skipTest("Docker Compose plugin required")
        env = os.environ.copy()
        env.pop("ENABLE_OAK", None)
        env.pop("OAK_CAMERA_MODE", None)
        for overrides, enabled, mode in (
            ({}, "false", "rgb"),
            ({"ENABLE_OAK": "true", "OAK_CAMERA_MODE": "rgb"}, "true", "rgb"),
            ({"ENABLE_OAK": "true", "OAK_CAMERA_MODE": "rgbd"}, "true", "rgbd"),
        ):
            with self.subTest(enabled=enabled, mode=mode):
                settings = {**env, **overrides}
                config = subprocess.run(
                    [
                        "docker",
                        "compose",
                        "-f",
                        str(ROS2 / "docker-compose.yml"),
                        "config",
                    ],
                    env=settings,
                    capture_output=True,
                    text=True,
                    check=True,
                )
                command = yaml.safe_load(config.stdout)["services"]["ros"]["command"]
                self.assertIn(f"enable_oak:={enabled}", command)
                self.assertIn(f"oak_camera_mode:={mode}", command)
                dry_run = subprocess.run(
                    ["make", "-C", str(ROS2), "-n", "deploy", "PI=pi.local"],
                    env=settings,
                    capture_output=True,
                    text=True,
                    check=True,
                )
                self.assertIn(f"ENABLE_OAK='{enabled}'", dry_run.stdout)
                self.assertIn(f"OAK_CAMERA_MODE='{mode}'", dry_run.stdout)
        for setting in ("ENABLE_OAK=maybe", "OAK_CAMERA_MODE=bad"):
            result = subprocess.run(
                ["make", "-C", str(ROS2), "-n", "deploy", "PI=pi.local", setting],
                env=env,
                capture_output=True,
                text=True,
            )
            self.assertNotEqual(result.returncode, 0)

    def test_overlay_baseline_checks_flat_and_multiarch_realsense_libraries(self):
        stage = (
            (ROS2 / "DockerFile")
            .read_text()
            .split("FROM builder AS overlay-baseline-check\n", 1)[1]
            .split("\nFROM ", 1)[0]
        )
        check = (
            stage.split("\nRUN ", 1)[1].replace("\\\n", "").split("&& dpkg-query", 1)[0]
        )
        for layout, case in (
            ("", "matching"),
            ("aarch64-linux-gnu", "matching"),
            ("aarch64-linux-gnu", "mismatch"),
            ("aarch64-linux-gnu", "broken-link"),
            ("aarch64-linux-gnu", "missing"),
        ):
            with self.subTest(
                layout=layout, case=case
            ), tempfile.TemporaryDirectory() as directory:
                root = Path(directory)
                for path in (
                    "install",
                    "baseline-install",
                    "runtime-lib",
                    "baseline-lib",
                ):
                    (root / path).mkdir()
                if case != "missing":
                    for path in ("runtime-lib", "baseline-lib"):
                        libs = root / path / layout
                        libs.mkdir(exist_ok=True)
                        (libs / "librealsense2.so.2").write_text(
                            "different"
                            if case == "mismatch" and path == "runtime-lib"
                            else "sdk"
                        )
                        (libs / "librealsense2.so").symlink_to(
                            "missing"
                            if case == "broken-link" and path == "baseline-lib"
                            else "librealsense2.so.2"
                        )
                command = check
                for original, replacement in (
                    ("/ws/install", "install"),
                    ("/baseline-install", "baseline-install"),
                    ("/baseline-runtime-lib", "baseline-lib"),
                    ("/opt/ros/jazzy/lib", "runtime-lib"),
                ):
                    command = command.replace(original, str(root / replacement))
                result = subprocess.run(
                    ["bash", "-o", "pipefail", "-c", command],
                    capture_output=True,
                    text=True,
                )
                if case == "matching":
                    self.assertEqual(result.returncode, 0, result.stderr)
                else:
                    self.assertNotEqual(result.returncode, 0)
                    self.assertIn(
                        {
                            "mismatch": "differs from baseline",
                            "broken-link": "Missing or broken",
                            "missing": "missing from the baseline",
                        }[case],
                        result.stderr,
                    )

    def test_remote_firmware_and_overlay_scripts_apply_realsense_selection(self):
        """Check remote scripts pass RealSense/model settings to Docker.

        A temporary fake Docker executable records calls; no remote host or
        physical firmware is accessed.
        """
        for model in ("burger", "waffle"):
            for enabled in ("false", "true"):
                for script in ("flash-on-pi.sh", "overlay-apply-on-pi.sh"):
                    with self.subTest(
                        model=model, enabled=enabled, script=script
                    ), tempfile.TemporaryDirectory() as directory:
                        root = Path(directory)
                        compose = root / "docker-compose.yml"
                        compose.write_text("services: {}\n")
                        (root / "docker-compose.test-build.yml").write_text(
                            compose.read_text()
                        )
                        docker = root / "docker"
                        docker.write_text(
                            "#!/bin/bash\n"
                            'printf "%s %s %s %s\\n" "$ENABLE_REALSENSE" "$REALSENSE_CAMERA_MODE" "$ASTRO_ROBOT_MODEL" "$*" >> "$DOCKER_LOG"\n'
                            'case "$*" in\n'
                            '  "image inspect "*|"inspect "*) echo expected-image ;;\n'
                            "  *--check) echo test-build ;;\n"
                            '  *" ps -q ros"|*" ps -aq ros") echo test-container ;;\n'
                            "esac\n"
                        )
                        docker.chmod(0o755)
                        if script == "flash-on-pi.sh":
                            args = [
                                str(root),
                                "test-image",
                                "test-flasher",
                                "test-build",
                                "10",
                                "rmw_cyclonedds_cpp",
                                model,
                                "8888",
                                "/dev/null",
                                "false",
                                "rgb",
                                "robot1",
                                "false",
                                enabled,
                                "rgbd",
                            ]
                        else:
                            args = [
                                str(root),
                                "test-image",
                                "10",
                                "rmw_cyclonedds_cpp",
                                model,
                                "udp",
                                "8888",
                                "expected-image",
                                hashlib.sha256(compose.read_bytes()).hexdigest(),
                                "reset",
                                "false",
                                "rgb",
                                "robot1",
                                "false",
                                enabled,
                                "rgbd",
                            ]
                        env = {
                            **os.environ,
                            "HOME": str(root),
                            "PATH": f"{root}:{os.environ['PATH']}",
                            "DOCKER_LOG": str(root / "docker.log"),
                            "ENABLE_REALSENSE": "not-the-selected-value",
                            "REALSENSE_CAMERA_MODE": "not-the-selected-mode",
                        }
                        subprocess.run(
                            ["bash", str(ROS2 / "scripts" / script), *args],
                            env=env,
                            capture_output=True,
                            text=True,
                            check=True,
                        )
                        calls = (root / "docker.log").read_text().splitlines()
                        startup = [call for call in calls if " up -d" in call]
                        self.assertEqual(len(startup), 1)
                        self.assertTrue(
                            startup[0].startswith(f"{enabled} rgbd {model} compose ")
                        )


if __name__ == "__main__":
    unittest.main()
