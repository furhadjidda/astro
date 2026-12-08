import importlib.util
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
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.root = Path(self.temp.name)
        self.build = self.root / "build"
        self.build.mkdir()
        (self.build / "build_info.yml").write_text(yaml.safe_dump({
            "cmake": {"board": {"name": "rak3112", "qualifiers": "esp32s3/procpu"}}
        }))
        (self.build / "domains.yaml").write_text(yaml.safe_dump({
            "default": "app_microros_node",
            "build_dir": str(self.build),
            "domains": [
                {"name": name, "build_dir": str(self.build / name)}
                for name in ("app_microros_node", "mcuboot")
            ],
            "flash_order": ["mcuboot", "app_microros_node"],
        }))
        for domain, address in [("mcuboot", "0x0"), ("app_microros_node", "0x20000")]:
            directory = self.build / domain / "zephyr"
            directory.mkdir(parents=True)
            (directory.parent / "CMakeCache.txt").write_text(
                f"APPLICATION_BINARY_DIR:PATH={directory.parent}\n"
            )
            (directory / ".config").write_text('CONFIG_BOARD_TARGET="rak3112/esp32s3/procpu"\n')
            (directory / "firmware.bin").write_bytes(
                b"bootloader" if domain == "mcuboot" else BUILD_ID.encode()
            )
            (directory / "runners.yaml").write_text(yaml.safe_dump({
                "flash-runner": "esp32", "config": {"bin_file": "firmware.bin"},
                "args": {"esp32": [
                    f"--esp-app-address={address}", "--esp-flash-mode=dio",
                    "--esp-flash-freq=80m", "--esp-flash-size=16MB",
                ]},
            }))
        with (self.build / "app_microros_node" / "zephyr" / ".config").open("a") as config:
            config.write(
                'CONFIG_MICROROS_TRANSPORT_UDP=y\nCONFIG_MICROROS_AGENT_PORT="8888"\n'
            )

    def tearDown(self):
        self.temp.cleanup()

    def bundle(self):
        destination = self.root / "bundle"
        destination.mkdir()
        manifest = build.make_manifest(self.build, destination, BUILD_ID, "8888")
        (destination / "manifest.json").write_text(json.dumps(manifest))
        return destination, manifest

    def test_bundle_and_flash_in_sysbuild_order(self):
        destination, manifest = self.bundle()
        self.assertEqual([i["address"] for i in manifest["images"]], ["0x0", "0x20000"])
        with patch.object(flash, "__file__", str(destination / "flash.py")), \
             patch.object(sys, "argv", ["flash.py", "--flash"]), \
             patch.dict(os.environ, {"FIRMWARE_DEVICE": "/dev/ttyACM0"}), \
             patch.object(flash.subprocess, "run") as run:
            self.assertEqual(flash.main(), 0)
        run.assert_called_once_with(
            ["west", "flash", "--no-rebuild", "--esp-device", "/dev/ttyACM0",
             "--build-dir", str(destination / "build" / "app_microros_node")],
            cwd=destination, check=True,
        )

    def test_missing_device_stops_before_flashing(self):
        destination, _ = self.bundle()
        with patch.object(flash, "__file__", str(destination / "flash.py")), \
             patch.object(sys, "argv", ["flash.py", "--flash"]), \
             patch.dict(os.environ, {"FIRMWARE_DEVICE": ""}), \
             patch.object(flash.subprocess, "run") as run:
            with self.assertRaisesRegex(ValueError, "Set FIRMWARE_DEVICE"):
                flash.main()
        run.assert_not_called()

    def test_corruption_stops_before_flashing(self):
        destination, _ = self.bundle()
        (destination / "build/app_microros_node/app_microros_node/zephyr/firmware.bin").write_bytes(b"corrupt")
        with patch.object(flash, "__file__", str(destination / "flash.py")), \
             patch.object(sys, "argv", ["flash.py", "--flash"]), \
             patch.object(flash.subprocess, "run") as run:
            with self.assertRaisesRegex(ValueError, "hash mismatch"):
                flash.main()
        run.assert_not_called()

    def test_workspace_relocates_sysbuild_paths(self):
        destination, manifest = self.bundle()
        zephyr = self.root / "source" / "zephyr"
        for path in ("scripts/west-commands.yml", "boards/rakwireless/rak3112/board.yml",
                     "soc/espressif/soc.yml"):
            file = zephyr / path
            file.parent.mkdir(parents=True, exist_ok=True)
            file.write_text("test\n")
        runtime = Path("/firmware")
        with patch.object(build, "ZEPHYR", self.root / "source"):
            build.prepare_flash_workspace(self.build, destination, runtime)
        relocated = runtime / "build/app_microros_node"
        domains = yaml.safe_load((destination / "build/app_microros_node/domains.yaml").read_text())
        self.assertEqual(domains["flash_order"], ["mcuboot", "app_microros_node"])
        self.assertEqual(domains["build_dir"], str(relocated))
        for domain in domains["domains"]:
            self.assertEqual(domain["build_dir"], str(relocated / domain["name"]))
            cache = destination / "build/app_microros_node" / domain["name"] / "CMakeCache.txt"
            self.assertIn(str(relocated / domain["name"]), cache.read_text())
        for image in manifest["images"]:
            self.assertTrue((destination / image["file"]).is_file())

    def test_rejects_wrong_port_and_missing_identity(self):
        with self.assertRaisesRegex(ValueError, "UDP"):
            build.make_manifest(self.build, self.root / "wrong-port", BUILD_ID, "8889")
        (self.build / "app_microros_node" / "zephyr" / "firmware.bin").write_bytes(b"old")
        destination = self.root / "missing-id"
        destination.mkdir()
        with self.assertRaisesRegex(ValueError, "build ID"):
            build.make_manifest(self.build, destination, BUILD_ID, "8888")

    def test_rejects_unexpected_order(self):
        (self.build / "domains.yaml").write_text(yaml.safe_dump({
            "flash_order": ["app_microros_node", "mcuboot"]
        }))
        with self.assertRaisesRegex(ValueError, "flash order"):
            build.make_manifest(self.build, self.root, BUILD_ID, "8888")


class FirmwareHealthTests(unittest.TestCase):
    def test_only_matching_build_id_is_accepted(self):
        node = MagicMock()
        ros = types.ModuleType("rclpy")
        ros.init = MagicMock()
        ros.shutdown = MagicMock()
        ros.spin_once = MagicMock()
        node_module = types.ModuleType("rclpy.node")
        node_module.Node = MagicMock(return_value=node)
        messages = types.ModuleType("std_msgs.msg")
        messages.String = type("String", (), {})
        std_msgs = types.ModuleType("std_msgs")
        std_msgs.msg = messages
        modules = {"rclpy": ros, "rclpy.node": node_module, "std_msgs": std_msgs, "std_msgs.msg": messages}
        with patch.dict(sys.modules, modules):
            health = load("firmware_health", ROOT / "firmware-flasher" / "check_health.py")
            with patch.object(sys, "argv", ["check_health.py", BUILD_ID]), \
                 patch.object(health.time, "monotonic", side_effect=[0, 0, 0, 91]):
                ros.spin_once.side_effect = lambda *args, **kwargs: node.create_subscription.call_args.args[2](
                    types.SimpleNamespace(data="wrong")
                )
                self.assertEqual(health.main(), 1)
            node.reset_mock()
            with patch.object(sys, "argv", ["check_health.py", BUILD_ID]), \
                 patch.object(health.time, "monotonic", side_effect=[0, 0, 0]):
                ros.spin_once.side_effect = lambda *args, **kwargs: node.create_subscription.call_args.args[2](
                    types.SimpleNamespace(data=BUILD_ID)
                )
                self.assertEqual(health.main(), 0)


if __name__ == "__main__":
    unittest.main()
