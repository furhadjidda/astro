import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import AsyncMock, patch

from fastapi import HTTPException

import app


class HardwareImageTest(unittest.TestCase):
    def test_only_requested_hardware_images_are_served(self):
        for name in ("burger.png", "waffle.png", "rak19001.png", "rak19007.png"):
            with self.subTest(name=name):
                response = app.hardware_image(name)
                self.assertEqual(response.path, app.REPO_ROOT / "images" / name)
                self.assertTrue(response.path.is_file())
                self.assertEqual(response.media_type, "image/png")
        with self.assertRaises(HTTPException) as raised:
            app.hardware_image("settings.json")
        self.assertEqual(raised.exception.status_code, 404)


class FoxgloveDeploymentTest(unittest.TestCase):
    def test_existing_profile_defaults_off_and_saves_changes(self):
        with tempfile.TemporaryDirectory() as directory:
            config = Path(directory) / "settings.json"
            config.write_text('{"model": "burger"}')
            with patch.object(app, "CFG", config):
                self.assertIs(app.get_settings()["foxglove"], False)
                self.assertIs(app.put_settings({"foxglove": True})["foxglove"], True)
                self.assertIs(json.loads(config.read_text())["foxglove"], True)
                self.assertIs(app.put_settings({"foxglove": False})["foxglove"], False)

    def test_deploy_passes_selected_option_with_or_without_firmware(self):
        for enabled in (False, True):
            for flash in (False, True):
                with self.subTest(enabled=enabled, flash=flash):
                    settings = {**app.DEFAULTS, "foxglove": enabled, "flash": flash}
                    args = app.COMMANDS["deploy"][1](settings)
                    self.assertIn(f"ENABLE_FOXGLOVE={str(enabled).lower()}", args)
                    self.assertEqual("FLASH_FIRMWARE=1" in args, flash)

    def test_invalid_or_conflicting_option_is_rejected(self):
        with tempfile.TemporaryDirectory() as directory:
            with patch.object(app, "CFG", Path(directory) / "settings.json"):
                for body in ({"foxglove": "false"}, {"extra_make": "ENABLE_FOXGLOVE=true"}):
                    with self.subTest(body=body):
                        with self.assertRaises(HTTPException) as raised:
                            app.put_settings(body)
                        self.assertEqual(raised.exception.status_code, 400)


class RealSenseDeploymentTest(unittest.TestCase):
    def test_existing_profile_defaults_off_and_saves_changes(self):
        with tempfile.TemporaryDirectory() as directory:
            config = Path(directory) / "settings.json"
            config.write_text('{"model": "burger", "oak": true}')
            with patch.object(app, "CFG", config):
                self.assertIs(app.get_settings()["realsense"], False)
                self.assertIs(app.put_settings({"realsense": True})["realsense"], True)
                self.assertIs(json.loads(config.read_text())["realsense"], True)
                self.assertIs(app.get_settings()["oak"], True)
                self.assertIs(app.put_settings({"realsense": False})["realsense"], False)

    def test_deploy_passes_option_for_both_models_with_or_without_firmware(self):
        for model in ("burger", "waffle"):
            for enabled in (False, True):
                for flash in (False, True):
                    with self.subTest(model=model, enabled=enabled, flash=flash):
                        settings = {
                            **app.DEFAULTS, "model": model,
                            "realsense": enabled, "flash": flash,
                        }
                        args = app.COMMANDS["deploy"][1](settings)
                        self.assertIn(f"ENABLE_REALSENSE={str(enabled).lower()}", args)
                        self.assertIn(f"ROBOT_MODEL={model}", args)
                        self.assertEqual("FLASH_FIRMWARE=1" in args, flash)

    def test_invalid_or_conflicting_option_is_rejected(self):
        with tempfile.TemporaryDirectory() as directory:
            with patch.object(app, "CFG", Path(directory) / "settings.json"):
                for body in (
                    {"realsense": "false"}, {"realsense": 1},
                    {"extra_make": "ENABLE_REALSENSE=true"},
                ):
                    with self.subTest(body=body):
                        with self.assertRaises(HTTPException) as raised:
                            app.put_settings(body)
                        self.assertEqual(raised.exception.status_code, 400)


class FirmwareDeviceTest(unittest.TestCase):
    def test_selected_device_is_used_by_deploy_and_usb_flash(self):
        for device in app.FIRMWARE_DEVICES:
            for model in ("burger", "waffle"):
                with self.subTest(device=device, model=model):
                    settings = {
                        **app.DEFAULTS,
                        "firmware_device": device,
                        "model": model,
                        "extra_make": "BUILD_JOBS=2",
                        "flash": True,
                    }

                    deploy_args = app.COMMANDS["deploy"][1](settings)
                    flash_args = app.COMMANDS["flash-usb"][1](settings)

                    self.assertIn(f"FIRMWARE_DEVICE={device}", deploy_args)
                    self.assertIn(f"ROBOT_MODEL={model}", deploy_args)
                    self.assertIn("FLASH_FIRMWARE=1", deploy_args)
                    self.assertEqual(flash_args, [
                        "env", f"ROBOT_MODEL={model}", "ASTRO_ROBOT_NAMESPACE=robot1", "just",
                        "zephyr-microros-rak", device,
                    ])

    def test_settings_reject_unknown_firmware_device(self):
        with patch.object(app, "load", return_value=dict(app.DEFAULTS)):
            with self.assertRaises(HTTPException) as raised:
                app.put_settings({"firmware_device": "/dev/ttyACM0"})
        self.assertEqual(raised.exception.detail, "invalid firmware device")

    def test_settings_reject_conflicting_firmware_selection(self):
        for value in ("ROBOT_MODEL=waffle", "FLASH_FIRMWARE=0"):
            with self.subTest(value=value), patch.object(app, "load", return_value=dict(app.DEFAULTS)):
                with self.assertRaises(HTTPException) as raised:
                    app.put_settings({"model": "burger", "extra_make": value})
                self.assertEqual(raised.exception.status_code, 400)
                self.assertIn("deployment profile", raised.exception.detail)

    def test_settings_reject_invalid_robot_model(self):
        with patch.object(app, "load", return_value=dict(app.DEFAULTS)):
            with self.assertRaises(HTTPException) as raised:
                app.put_settings({"model": "unknown"})
        self.assertEqual(raised.exception.detail, "robot model must be burger or waffle")


class FirmwareActionTest(unittest.IsolatedAsyncioTestCase):
    async def test_saved_conflicting_model_cannot_start_firmware_actions(self):
        settings = {**app.DEFAULTS, "model": "burger", "extra_make": "ROBOT_MODEL=waffle"}
        for action in ("deploy", "flash-usb"):
            with self.subTest(action=action), patch.object(app, "load", return_value=settings), \
                 patch.dict(app.jobs, {}, clear=True):
                with self.assertRaises(HTTPException) as raised:
                    await app.run(action)
                self.assertEqual(raised.exception.status_code, 400)


class VersionQueryTest(unittest.IsolatedAsyncioTestCase):
    async def test_reports_running_versions_independently(self):
        async def fake_ssh(command, timeout):
            if "read_firmware_version.py" in command:
                return '{"version": "2.3.4", "detail": null}'
            if "ASTRO_ROBOT_MODEL" in command:
                return "burger\n"
            return "1.2.3\n"

        with patch.object(app, "ssh", side_effect=fake_ssh), \
             patch.object(app, "load", return_value={**app.DEFAULTS, "model": "waffle"}):
            result = await app.versions()
        self.assertEqual(result["pi"], {"version": "1.2.3", "detail": None})
        self.assertEqual(result["rak"], {"version": "2.3.4", "detail": None})
        self.assertEqual(result["model"], {"value": "burger", "detail": None})

    async def test_unavailable_firmware_does_not_hide_pi_version(self):
        async def fake_ssh(command, timeout):
            if "read_firmware_version.py" in command:
                raise HTTPException(502, "ROS container unavailable")
            if "ASTRO_ROBOT_MODEL" in command:
                return "waffle\n"
            return "1.2.3\n"

        with patch.object(app, "ssh", side_effect=fake_ssh):
            result = await app.versions()
        self.assertEqual(result["pi"]["version"], "1.2.3")
        self.assertEqual(result["rak"], {"version": None, "detail": "ROS container unavailable"})
        self.assertEqual(result["model"]["value"], "waffle")

    async def test_overlay_and_invalid_or_missing_firmware_are_unknown(self):
        cases = [
            ('{"version": null, "detail": "No firmware version received"}', "No firmware version received"),
            ('{"version": "not-a-version"}', "Invalid software version"),
            ("not json", "Invalid firmware version response"),
        ]
        for response, detail in cases:
            async def fake_ssh(command, timeout):
                if "read_firmware_version.py" in command:
                    return response
                if "ASTRO_ROBOT_MODEL" in command:
                    return "waffle\n"
                return "overlay\n"

            with self.subTest(response=response), patch.object(app, "ssh", side_effect=fake_ssh):
                result = await app.versions()
                self.assertIsNone(result["pi"]["version"])
                self.assertIn("overlay", result["pi"]["detail"])
                self.assertEqual(result["rak"], {"version": None, "detail": detail})

    async def test_missing_invalid_or_unreachable_model_is_unknown(self):
        for response, detail in (
            ("", "Robot model is not set in the running container"),
            ("unsupported", "Unsupported robot model"),
            (HTTPException(502, "Container unavailable"), "Container unavailable"),
        ):
            with self.subTest(response=response), patch.object(app, "ssh", new=AsyncMock(side_effect=[response])):
                result = await app.model_query()
                self.assertIsNone(result["value"])
                self.assertIn(detail, result["detail"])


if __name__ == "__main__":
    unittest.main()
