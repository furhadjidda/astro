import unittest
from unittest.mock import patch

from fastapi import HTTPException

import app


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
                        "env", f"ROBOT_MODEL={model}", "just",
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


if __name__ == "__main__":
    unittest.main()
