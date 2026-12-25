"""Tests for firmware bundling, flashing, health, and version utilities."""

import importlib.util
import io
import json
import os
import sys
import tempfile
import types
import unittest
from pathlib import Path
from unittest.mock import MagicMock, patch

import yaml

ROOT = Path(__file__).resolve().parents[1]


def load(name, file):
    spec = importlib.util.spec_from_file_location(name, file)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


build = load("firmware_build", ROOT / "firmware-flasher" / "build.py")
flash = load("firmware_flash", ROOT / "firmware-flasher" / "flash.py")
BUILD_ID = "0123456789abcdef0123456789abcdef"


class FirmwareBundleTests(unittest.TestCase):
    """Test firmware bundling and flashing with temporary build files."""

    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.root = Path(self.temp.name)
        self.build = self.root / "build"
        self.build.mkdir()
        (self.build / "build_info.yml").write_text(
            yaml.safe_dump(
                {
                    "cmake": {
                        "board": {"name": "rak3112", "qualifiers": "esp32s3/procpu"}
                    }
                }
            )
        )
        (self.build / "domains.yaml").write_text(
            yaml.safe_dump(
                {
                    "default": "astro_mcu_software",
                    "build_dir": str(self.build),
                    "domains": [
                        {"name": name, "build_dir": str(self.build / name)}
                        for name in ("astro_mcu_software", "mcuboot")
                    ],
                    "flash_order": ["mcuboot", "astro_mcu_software"],
                }
            )
        )
        for domain, address in [("mcuboot", "0x0"), ("astro_mcu_software", "0x20000")]:
            directory = self.build / domain / "zephyr"
            directory.mkdir(parents=True)
            (directory.parent / "CMakeCache.txt").write_text(
                f"APPLICATION_BINARY_DIR:PATH={directory.parent}\n"
            )
            (directory / ".config").write_text(
                'CONFIG_BOARD_TARGET="rak3112/esp32s3/procpu"\n'
            )
            (directory / "firmware.bin").write_bytes(
                b"bootloader" if domain == "mcuboot" else BUILD_ID.encode()
            )
            (directory / "runners.yaml").write_text(
                yaml.safe_dump(
                    {
                        "flash-runner": "esp32",
                        "config": {"bin_file": "firmware.bin"},
                        "args": {
                            "esp32": [
                                f"--esp-app-address={address}",
                                "--esp-flash-mode=dio",
                                "--esp-flash-freq=80m",
                                "--esp-flash-size=16MB",
                            ]
                        },
                    }
                )
            )
        with (self.build / "astro_mcu_software" / "zephyr" / ".config").open(
            "a"
        ) as config:
            config.write(
                'CONFIG_MICROROS_TRANSPORT_UDP=y\nCONFIG_MICROROS_AGENT_PORT="8888"\n'
            )

    def tearDown(self):
        self.temp.cleanup()

    def bundle(self):
        """Create a manifest and packaged images for the test build."""
        destination = self.root / "bundle"
        destination.mkdir()
        manifest = build.make_manifest(self.build, destination, BUILD_ID, "8888")
        (destination / "manifest.json").write_text(json.dumps(manifest))
        return destination, manifest

    def test_bundle_and_flash_in_sysbuild_order(self):
        """Check bundle image order and the west command used to flash it.

        The subprocess is mocked, so this verifies the command without flashing
        a physical board.
        """
        destination, manifest = self.bundle()
        self.assertEqual([i["address"] for i in manifest["images"]], ["0x0", "0x20000"])
        with patch.object(
            flash, "__file__", str(destination / "flash.py")
        ), patch.object(sys, "argv", ["flash.py", "--flash"]), patch.dict(
            os.environ, {"FIRMWARE_DEVICE": "/dev/ttyACM0"}
        ), patch.object(flash.subprocess, "run") as run:
            self.assertEqual(flash.main(), 0)
        run.assert_called_once_with(
            [
                "west",
                "flash",
                "--no-rebuild",
                "--esp-device",
                "/dev/ttyACM0",
                "--build-dir",
                str(destination / "build" / "astro_mcu_software"),
            ],
            cwd=destination,
            check=True,
        )

    def test_missing_device_stops_before_flashing(self):
        """Reject an empty device setting before invoking west flash."""
        destination, _ = self.bundle()
        with patch.object(
            flash, "__file__", str(destination / "flash.py")
        ), patch.object(sys, "argv", ["flash.py", "--flash"]), patch.dict(
            os.environ, {"FIRMWARE_DEVICE": ""}
        ), patch.object(flash.subprocess, "run") as run:
            with self.assertRaisesRegex(ValueError, "Set FIRMWARE_DEVICE"):
                flash.main()
        run.assert_not_called()

    def test_corruption_stops_before_flashing(self):
        """Detect an image changed after bundling and stop before invoking west."""
        destination, _ = self.bundle()
        (
            destination
            / "build/astro_mcu_software/astro_mcu_software/zephyr/firmware.bin"
        ).write_bytes(b"corrupt")
        with patch.object(
            flash, "__file__", str(destination / "flash.py")
        ), patch.object(sys, "argv", ["flash.py", "--flash"]), patch.object(
            flash.subprocess, "run"
        ) as run:
            with self.assertRaisesRegex(ValueError, "hash mismatch"):
                flash.main()
        run.assert_not_called()

    def test_workspace_relocates_sysbuild_paths(self):
        """Check relocated sysbuild paths and packaged image files.

        The flash workspace must point to its runtime location rather than the
        temporary build directory used to create the bundle.
        """
        destination, manifest = self.bundle()
        zephyr = self.root / "source" / "zephyr"
        for path in (
            "scripts/west-commands.yml",
            "boards/rakwireless/rak3112/board.yml",
            "soc/espressif/soc.yml",
        ):
            file = zephyr / path
            file.parent.mkdir(parents=True, exist_ok=True)
            file.write_text("test\n")
        runtime = Path("/firmware")
        with patch.object(build, "ZEPHYR", self.root / "source"):
            build.prepare_flash_workspace(self.build, destination, runtime)
        relocated = runtime / "build/astro_mcu_software"
        domains = yaml.safe_load(
            (destination / "build/astro_mcu_software/domains.yaml").read_text()
        )
        self.assertEqual(domains["flash_order"], ["mcuboot", "astro_mcu_software"])
        self.assertEqual(domains["build_dir"], str(relocated))
        for domain in domains["domains"]:
            self.assertEqual(domain["build_dir"], str(relocated / domain["name"]))
            cache = (
                destination
                / "build/astro_mcu_software"
                / domain["name"]
                / "CMakeCache.txt"
            )
            self.assertIn(str(relocated / domain["name"]), cache.read_text())
        for image in manifest["images"]:
            self.assertTrue((destination / image["file"]).is_file())

    def test_rejects_wrong_port_and_missing_identity(self):
        """Reject a wrong micro-ROS port and an image missing its build ID."""
        with self.assertRaisesRegex(ValueError, "UDP"):
            build.make_manifest(self.build, self.root / "wrong-port", BUILD_ID, "8889")
        (self.build / "astro_mcu_software" / "zephyr" / "firmware.bin").write_bytes(
            b"old"
        )
        destination = self.root / "missing-id"
        destination.mkdir()
        with self.assertRaisesRegex(ValueError, "build ID"):
            build.make_manifest(self.build, destination, BUILD_ID, "8888")

    def test_rejects_unexpected_order(self):
        """Reject a manifest that would flash the application before MCUBoot."""
        (self.build / "domains.yaml").write_text(
            yaml.safe_dump({"flash_order": ["astro_mcu_software", "mcuboot"]})
        )
        with self.assertRaisesRegex(ValueError, "flash order"):
            build.make_manifest(self.build, self.root, BUILD_ID, "8888")


class FirmwareHealthTests(unittest.TestCase):
    """Test firmware health checks using mocked ROS APIs and messages."""

    def setUp(self):
        node = MagicMock()
        ros = types.ModuleType("rclpy")
        ros.init = MagicMock()
        ros.try_shutdown = MagicMock()
        ros.spin_once = MagicMock()
        executors = types.ModuleType("rclpy.executors")
        executors.ExternalShutdownException = type(
            "ExternalShutdownException", (Exception,), {}
        )
        node_module = types.ModuleType("rclpy.node")
        node_module.Node = MagicMock(return_value=node)
        messages = types.ModuleType("std_msgs.msg")
        messages.String = type("String", (), {})
        std_msgs = types.ModuleType("std_msgs")
        std_msgs.msg = messages
        modules = {
            "rclpy": ros,
            "rclpy.node": node_module,
            "rclpy.executors": executors,
            "std_msgs": std_msgs,
            "std_msgs.msg": messages,
        }
        self.module_patch = patch.dict(sys.modules, modules)
        self.module_patch.start()
        self.addCleanup(self.module_patch.stop)
        self.health = load(
            "firmware_health", ROOT / "firmware-flasher" / "check_health.py"
        )
        self.node = node
        self.ros = ros
        self.interrupted = executors.ExternalShutdownException

    def test_only_matching_build_id_is_accepted(self):
        """Fail on a mismatched build ID, but pass when the expected ID arrives."""
        with patch.object(sys, "argv", ["check_health.py", BUILD_ID]), patch.dict(
            os.environ, {"ASTRO_ROBOT_NAMESPACE": "robot1"}
        ):
            with patch.object(
                self.health.time, "monotonic", side_effect=[0, 0, 0, 181]
            ):
                self.ros.spin_once.side_effect = (
                    lambda *args,
                    **kwargs: self.node.create_subscription.call_args.args[2](
                        types.SimpleNamespace(data="wrong")
                    )
                )
                self.assertEqual(self.health.main(), 1)
            self.node.reset_mock()
            with patch.object(self.health.time, "monotonic", side_effect=[0, 0, 0]):
                self.ros.spin_once.side_effect = (
                    lambda *args,
                    **kwargs: self.node.create_subscription.call_args.args[2](
                        types.SimpleNamespace(data=BUILD_ID)
                    )
                )
                self.assertEqual(self.health.main(), 0)

    def test_subscribes_to_the_configured_robot_namespace(self):
        """Build the firmware-health topic from each configured robot namespace."""
        for namespace, model, device in (
            ("robot1", "burger", "/dev/rak_wireless_esp32s3"),
            ("robot2", "waffle", "/dev/rak_19007_esp32s3"),
        ):
            with self.subTest(namespace=namespace), patch.dict(
                os.environ,
                {
                    "ASTRO_ROBOT_NAMESPACE": namespace,
                    "ASTRO_ROBOT_MODEL": model,
                    "FIRMWARE_DEVICE": device,
                },
            ), patch.object(sys, "argv", ["check_health.py", BUILD_ID]), patch.object(
                self.health.time, "monotonic", side_effect=[0, 0, 0]
            ):
                self.ros.spin_once.side_effect = (
                    lambda *args,
                    **kwargs: self.node.create_subscription.call_args.args[2](
                        types.SimpleNamespace(data=BUILD_ID)
                    )
                )
                self.assertEqual(self.health.main(), 0)
                self.assertEqual(
                    self.node.create_subscription.call_args.args[1],
                    f"/{namespace}/astro/firmware_build_id",
                )

    def test_defaults_to_robot1_without_namespace(self):
        """Use robot1's health topic when no robot namespace is configured."""
        with patch.dict(os.environ, {}, clear=True), patch.object(
            sys, "argv", ["check_health.py", BUILD_ID]
        ), patch.object(self.health.time, "monotonic", side_effect=[0, 0, 0]):
            self.ros.spin_once.side_effect = (
                lambda *args, **kwargs: self.node.create_subscription.call_args.args[2](
                    types.SimpleNamespace(data=BUILD_ID)
                )
            )
            self.assertEqual(self.health.main(), 0)
            self.assertEqual(
                self.node.create_subscription.call_args.args[1],
                "/robot1/astro/firmware_build_id",
            )

    def test_rejects_invalid_namespace_before_starting_ros(self):
        """Reject empty or malformed namespaces before initializing ROS."""
        for namespace in ("", "robot/2", "2robot"):
            with self.subTest(namespace=namespace), patch.dict(
                os.environ, {"ASTRO_ROBOT_NAMESPACE": namespace}
            ), patch.object(sys, "argv", ["check_health.py", BUILD_ID]), patch(
                "sys.stderr"
            ):
                self.assertEqual(self.health.main(), 1)
                self.ros.init.assert_not_called()

    def test_external_shutdown_reports_failure_and_cleans_up(self):
        """Report an external ROS shutdown as failure and release ROS resources."""
        self.ros.spin_once.side_effect = self.interrupted()
        with patch.object(sys, "argv", ["check_health.py", BUILD_ID]), patch(
            "sys.stderr"
        ) as stderr:
            self.assertEqual(self.health.main(), 1)
        self.assertIn("interrupted", stderr.write.call_args_list[0].args[0])
        self.node.destroy_node.assert_called_once()
        self.ros.try_shutdown.assert_called_once()


class FirmwareVersionTests(unittest.TestCase):
    """Test firmware-version reads with a mocked ROS node and publisher."""

    def setUp(self):
        self.node = MagicMock()
        self.node.count_publishers.return_value = 1
        self.ros = types.ModuleType("rclpy")
        self.ros.init = MagicMock()
        self.ros.try_shutdown = MagicMock()
        self.ros.spin_once = MagicMock()
        node_module = types.ModuleType("rclpy.node")
        node_module.Node = MagicMock(return_value=self.node)
        messages = types.ModuleType("std_msgs.msg")
        messages.String = type("String", (), {})
        std_msgs = types.ModuleType("std_msgs")
        std_msgs.msg = messages
        modules = {
            "rclpy": self.ros,
            "rclpy.node": node_module,
            "std_msgs": std_msgs,
            "std_msgs.msg": messages,
        }
        self.module_patch = patch.dict(sys.modules, modules)
        self.module_patch.start()
        self.addCleanup(self.module_patch.stop)
        self.reader = load(
            "firmware_version", ROOT / "firmware-flasher" / "read_version.py"
        )

    def test_reads_fresh_version_from_running_robot_namespace(self):
        """Read and emit a fresh version from the configured robot's topic."""
        self.ros.spin_once.side_effect = (
            lambda *args, **kwargs: self.node.create_subscription.call_args.args[2](
                types.SimpleNamespace(data="1.2.3")
            )
        )
        with patch.dict(os.environ, {"ASTRO_ROBOT_NAMESPACE": "robot2"}), patch(
            "sys.stdout", new_callable=io.StringIO
        ) as output:
            self.reader.main()
        self.assertEqual(
            json.loads(output.getvalue()), {"version": "1.2.3", "detail": None}
        )
        self.assertEqual(
            self.node.create_subscription.call_args.args[1],
            "/robot2/astro/firmware_version",
        )
        self.node.destroy_node.assert_called_once()

    def test_timeout_and_multiple_publishers_return_unknown(self):
        """Return an unknown version when the read times out or has many publishers."""
        with patch.object(self.reader.time, "monotonic", side_effect=[0, 7]), patch(
            "sys.stdout", new_callable=io.StringIO
        ) as output:
            self.reader.main()
        self.assertIsNone(json.loads(output.getvalue())["version"])
        self.node.count_publishers.return_value = 2
        self.ros.spin_once.side_effect = (
            lambda *args, **kwargs: self.node.create_subscription.call_args.args[2](
                types.SimpleNamespace(data="1.2.3")
            )
        )
        with patch("sys.stdout", new_callable=io.StringIO) as output:
            self.reader.main()
        result = json.loads(output.getvalue())
        self.assertIsNone(result["version"])
        self.assertIn("Multiple firmware publishers", result["detail"])


if __name__ == "__main__":
    unittest.main()
