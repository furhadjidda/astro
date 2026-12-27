import asyncio
import contextlib
import io
import json
import runpy
import sys
import tempfile
import types
import unittest
from pathlib import Path
from unittest.mock import AsyncMock, patch

import app
from fastapi import BackgroundTasks, HTTPException


class DiagnosticsDashboardTest(unittest.IsolatedAsyncioTestCase):
    async def test_snapshot_serializes_ros_byte_severity(self):
        class FakeNode:
            def __init__(self, _name):
                self.callback = None

            def create_subscription(self, _type, _topic, callback, _qos):
                self.callback = callback

            def destroy_node(self):
                pass

        statuses = [
            types.SimpleNamespace(
                name="robot1/cpu",
                hardware_id="pi",
                level=b"\x02",
                message="Error",
                values=[],
            ),
            types.SimpleNamespace(
                name="robot2/cpu",
                hardware_id="pi",
                level=1,
                message="Warning",
                values=[],
            ),
        ]
        rclpy = types.ModuleType("rclpy")
        rclpy.init = lambda: None
        rclpy.ok = lambda: True
        rclpy.shutdown = lambda: None
        rclpy.spin_once = lambda node, timeout_sec: node.callback(
            types.SimpleNamespace(status=statuses)
        )
        node_module = types.ModuleType("rclpy.node")
        node_module.Node = FakeNode
        qos_module = types.ModuleType("rclpy.qos")
        qos_module.qos_profile_sensor_data = object()
        messages = types.ModuleType("diagnostic_msgs.msg")
        messages.DiagnosticArray = object
        modules = {
            "rclpy": rclpy,
            "rclpy.node": node_module,
            "rclpy.qos": qos_module,
            "diagnostic_msgs": types.ModuleType("diagnostic_msgs"),
            "diagnostic_msgs.msg": messages,
        }
        output = io.StringIO()
        with patch.dict(sys.modules, modules), patch(
            "time.monotonic", side_effect=[0, 0, 6]
        ), contextlib.redirect_stdout(output):
            runpy.run_path(
                str(app.ROOT / "ros_diagnostics_snapshot.py"), run_name="__main__"
            )
        self.assertEqual(
            [status["level"] for status in json.loads(output.getvalue())], [2, 1]
        )

    async def test_diagnostics_queries_the_running_jazzy_container(self):
        response = [{"name": "robot1/motors/left", "values": []}]
        with patch.object(
            app, "ssh", new=AsyncMock(return_value=json.dumps(response))
        ) as ssh:
            result = await app.diagnostics()
        self.assertEqual(result, response)
        command = ssh.await_args.args[0]
        self.assertIn("/opt/ros/jazzy/setup.bash", command)
        self.assertIn("astro_web_diagnostics_reader", command)
        self.assertIn("/diagnostics", command)

    async def test_invalid_diagnostics_response_is_reported(self):
        for response in ("not json", "{}"):
            with self.subTest(response=response), patch.object(
                app, "ssh", new=AsyncMock(return_value=response)
            ):
                with self.assertRaises(HTTPException) as raised:
                    await app.diagnostics()
                self.assertEqual(raised.exception.status_code, 502)

    async def test_exit_refuses_running_jobs_and_signals_after_response(self):
        tasks = BackgroundTasks()
        with patch.dict(app.jobs, {"test": {"done": False}}, clear=True):
            with self.assertRaises(HTTPException) as raised:
                await app.exit_console(tasks)
            self.assertEqual(raised.exception.status_code, 409)
            self.assertEqual(len(tasks.tasks), 0)
        with patch.dict(app.jobs, {}, clear=True), patch.object(app.os, "kill") as kill:
            result = await app.exit_console(tasks)
            self.assertEqual(result, {"ok": True})
            kill.assert_not_called()
            await tasks()
            kill.assert_called_once_with(app.os.getpid(), app.signal.SIGINT)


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


class NamedProfilesTest(unittest.TestCase):
    def test_legacy_fields_survive_loading_and_overwriting_profiles(self):
        with tempfile.TemporaryDirectory() as directory:
            profiles_file = Path(directory) / "profiles.json"
            original = {
                "id": "legacy",
                "name": "Legacy",
                "settings": {**app.DEFAULTS, "foxglove": True, "video_port": 9876},
            }
            profiles_file.write_text(json.dumps([original]))
            with patch.object(app, "PROFILES", profiles_file):
                self.assertEqual(app.get_profiles()[0], original)
                self.assertEqual(json.loads(profiles_file.read_text()), [original])
                settings = {
                    k: v
                    for k, v in app.DEFAULTS.items()
                    if k not in app.LEGACY_SETTINGS
                }
                settings["host"] = "new.local"
                updated = app.save_profile(
                    {"name": "Legacy", "settings": settings, "overwrite": True}
                )
                self.assertEqual(updated["id"], "legacy")
                self.assertEqual(updated["settings"]["host"], "new.local")
                self.assertIs(updated["settings"]["foxglove"], True)
                self.assertEqual(updated["settings"]["video_port"], 9876)
                self.assertEqual(json.loads(profiles_file.read_text())[0], updated)

    def test_profiles_round_trip_and_are_separate_from_active_settings(self):
        with tempfile.TemporaryDirectory() as directory:
            config = Path(directory) / "settings.json"
            profiles_file = Path(directory) / "profiles.json"
            with patch.object(app, "CFG", config), patch.object(
                app, "PROFILES", profiles_file
            ):
                active = app.put_settings({"host": "active.local"})
                burger = {
                    **app.DEFAULTS,
                    "model": "burger",
                    "namespace": "robot_burger_2",
                    "host": "burger.local",
                    "realsense": True,
                }
                waffle = {
                    **app.DEFAULTS,
                    "namespace": "robot_waffle_3",
                    "host": "waffle.local",
                }
                first = app.save_profile({"name": " Lab ", "settings": burger})
                second = app.save_profile({"name": "Lab", "settings": waffle})
                self.assertEqual(app.get_settings(), active)
                self.assertEqual(
                    [p["name"] for p in app.get_profiles()], ["Lab", "Lab"]
                )
                self.assertNotEqual(first["id"], second["id"])
                self.assertEqual(app.put_settings(first["settings"]), burger)
                self.assertEqual(app.put_settings(second["settings"]), waffle)
                self.assertEqual(
                    json.loads(profiles_file.read_text())[0]["settings"], burger
                )

    def test_older_profile_gets_defaults_not_current_settings(self):
        with tempfile.TemporaryDirectory() as directory:
            config = Path(directory) / "settings.json"
            profiles_file = Path(directory) / "profiles.json"
            config.write_text('{"realsense": true}')
            profiles_file.write_text(
                json.dumps(
                    [{"id": "1", "name": "old", "settings": {"model": "burger"}}]
                )
            )
            with patch.object(app, "CFG", config), patch.object(
                app, "PROFILES", profiles_file
            ):
                settings = app.get_profiles()[0]["settings"]
                self.assertIs(app.put_settings(settings)["realsense"], False)

    def test_duplicate_requires_explicit_overwrite_and_invalid_profiles_are_rejected(
        self,
    ):
        with tempfile.TemporaryDirectory() as directory:
            with patch.object(app, "PROFILES", Path(directory) / "profiles.json"):
                settings = dict(app.DEFAULTS)
                first = app.save_profile({"name": "robot", "settings": settings})
                changed = {**settings, "host": "new.local"}
                with self.assertRaises(HTTPException) as raised:
                    app.save_profile({"name": "robot", "settings": changed})
                self.assertEqual(raised.exception.status_code, 409)
                self.assertEqual(app.get_profiles()[0]["settings"], settings)
                updated = app.save_profile(
                    {"name": "robot", "settings": changed, "overwrite": True}
                )
                self.assertEqual(updated["id"], first["id"])
                self.assertEqual(app.get_profiles()[0]["settings"], changed)
                for body in (
                    {"name": " ", "settings": settings},
                    {"name": "robot", "settings": {"model": "burger"}},
                    {
                        "name": "robot",
                        "settings": {**settings, "namespace": "invalid namespace"},
                    },
                    {"name": "robot", "settings": settings, "overwrite": "false"},
                ):
                    with self.subTest(body=body), self.assertRaises(HTTPException):
                        app.save_profile(body)
                self.assertEqual(app.get_profiles(), [updated])


class FirmwareProfileTest(unittest.IsolatedAsyncioTestCase):
    async def test_loading_legacy_profile_keeps_removed_settings(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            settings = {**app.DEFAULTS, "foxglove": True, "video_port": 4321}
            profile = {"id": "legacy", "name": "Legacy", "settings": settings}
            profiles_file = root / "profiles.json"
            profiles_file.write_text(json.dumps([profile]))
            with patch.object(app, "PROFILES", profiles_file), patch.object(
                app, "CFG", root / "settings.json"
            ):
                result = await app.load_profile("legacy")
                self.assertIsNone(result["firmware"])
                self.assertIs(result["settings"]["foxglove"], True)
                self.assertEqual(
                    app.put_settings({"host": "new.local"})["video_port"], 4321
                )
                self.assertEqual(json.loads(profiles_file.read_text()), [profile])

    async def test_saved_firmware_restores_for_each_profile_and_restricts_permissions(
        self,
    ):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            profiles_file, config = root / "profiles.json", root / "settings.json"
            firmware_dir = root / "firmware"
            firmware_dir.mkdir()
            (firmware_dir / "local.conf.example").write_text(
                'CONFIG_MICROROS_WIFI_PASSWORD="default"\n'
            )
            settings = {**app.DEFAULTS, "fw_dir": str(firmware_dir)}
            first_items = [
                {
                    "key": "CONFIG_MICROROS_WIFI_PASSWORD",
                    "value": "first",
                    "quoted": True,
                    "comment": "Wi-Fi",
                }
            ]
            second_items = [
                {
                    "key": "CONFIG_MICROROS_WIFI_PASSWORD",
                    "value": "second",
                    "quoted": True,
                    "comment": "Wi-Fi",
                }
            ]
            with patch.object(app, "CFG", config), patch.object(
                app, "PROFILES", profiles_file
            ):
                first = app.save_profile(
                    {"name": "first", "settings": settings, "firmware": first_items}
                )
                second = app.save_profile(
                    {"name": "second", "settings": settings, "firmware": second_items}
                )
                self.assertEqual(profiles_file.stat().st_mode & 0o777, 0o600)
                self.assertFalse((firmware_dir / "local.conf").exists())
                await app.load_profile(first["id"])
                self.assertEqual(app.get_conf()["items"][0]["value"], "first")
                await app.load_profile(second["id"])
                self.assertEqual(app.get_conf()["items"][0]["value"], "second")
                self.assertEqual(
                    app.parse_conf(firmware_dir / "local.conf.bak")[0]["value"], "first"
                )
                self.assertEqual(app.get_settings()["fw_dir"], str(firmware_dir))

    async def test_old_profile_does_not_replace_firmware_and_invalid_snapshot_is_rejected(
        self,
    ):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            firmware_dir = root / "firmware"
            firmware_dir.mkdir()
            local = firmware_dir / "local.conf"
            local.write_text('CONFIG_EXAMPLE="original"\n')
            settings = {**app.DEFAULTS, "fw_dir": str(firmware_dir)}
            with patch.object(app, "CFG", root / "settings.json"), patch.object(
                app, "PROFILES", root / "profiles.json"
            ):
                old = app.save_profile({"name": "old", "settings": settings})
                result = await app.load_profile(old["id"])
                self.assertIsNone(result["firmware"])
                self.assertEqual(local.read_text(), 'CONFIG_EXAMPLE="original"\n')
                with self.assertRaises(HTTPException):
                    app.save_profile(
                        {
                            "name": "bad",
                            "settings": settings,
                            "firmware": [
                                {
                                    "key": "CONFIG_EXAMPLE",
                                    "value": "bad\nCONFIG_OTHER=y",
                                }
                            ],
                        }
                    )
                self.assertEqual(len(app.get_profiles()), 1)

    async def test_profile_reads_the_selected_firmware_path(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            for name in ("active", "selected"):
                target = root / name
                target.mkdir()
                (target / "local.conf.example").write_text(f'CONFIG_EXAMPLE="{name}"\n')
            settings = {**app.DEFAULTS, "fw_dir": str(root / "selected")}
            with patch.object(app, "CFG", root / "settings.json"):
                app.put_settings({"fw_dir": str(root / "active")})
                self.assertEqual(
                    app.read_conf_for_profile({"settings": settings})["items"][0][
                        "value"
                    ],
                    "selected",
                )
                self.assertEqual(app.get_settings()["fw_dir"], str(root / "active"))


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

    def test_deploy_disables_legacy_foxglove_with_or_without_firmware(self):
        for enabled in (False, True):
            for flash in (False, True):
                with self.subTest(enabled=enabled, flash=flash):
                    settings = {**app.DEFAULTS, "foxglove": enabled, "flash": flash}
                    args = app.COMMANDS["deploy"][1](settings)
                    self.assertIn("ENABLE_FOXGLOVE=false", args)
                    self.assertEqual("FLASH_FIRMWARE=1" in args, flash)

    def test_conflicting_option_is_rejected(self):
        with tempfile.TemporaryDirectory() as directory:
            with patch.object(app, "CFG", Path(directory) / "settings.json"):
                for body in ({"extra_make": "ENABLE_FOXGLOVE=true"},):
                    with self.subTest(body=body):
                        with self.assertRaises(HTTPException) as raised:
                            app.put_settings(body)
                        self.assertEqual(raised.exception.status_code, 400)


class ConsoleVersionTest(unittest.TestCase):
    def test_version_and_errors(self):
        with tempfile.TemporaryDirectory() as directory:
            version = Path(directory) / "VERSION"
            with patch.object(app, "VERSION", version):
                with self.assertRaises(HTTPException):
                    app.console_version()
                version.write_text("invalid\n")
                with self.assertRaises(HTTPException):
                    app.console_version()
                version.write_text("1.2.3\n")
                self.assertEqual(app.console_version(), {"version": "1.2.3"})


class DeploymentTimerTest(unittest.IsolatedAsyncioTestCase):
    async def test_terminal_stream_keeps_final_elapsed_and_other_actions_omit_it(self):
        for action, rc in (
            ("deploy", 0),
            ("deploy", 1),
            ("deploy", -15),
            ("flash-usb", 0),
        ):
            job = {
                "log": [],
                "pct": 100,
                "phase": "Done",
                "done": True,
                "rc": rc,
                "action": action,
                "t": 100,
                "ended": 3766,
            }
            with patch.dict(app.jobs, {"test": job}, clear=True):
                response = await app.stream("test")
                event = await response.body_iterator.__anext__()
                state = json.loads(event.split("data: ", 1)[1])
                if action == "deploy":
                    self.assertEqual(state["elapsed"], 3666)
                else:
                    self.assertNotIn("elapsed", state)

    async def test_spawn_failure_freezes_elapsed(self):
        job = {
            "log": [],
            "pct": None,
            "phase": "Starting",
            "done": False,
            "rc": None,
            "action": "deploy",
            "t": app.time.monotonic(),
        }
        with patch.object(
            app.asyncio, "create_subprocess_exec", side_effect=OSError("failed")
        ):
            await app.run_job(job, ["missing"], ".")
        self.assertTrue(job["done"])
        self.assertEqual(job["rc"], 127)
        self.assertGreaterEqual(job["ended"], job["t"])
        with patch.dict(app.jobs, {"test": job}, clear=True):
            response = await app.stream("test")
            await response.body_iterator.__anext__()
            await response.body_iterator.__anext__()
            state = json.loads(
                (await response.body_iterator.__anext__()).split("data: ", 1)[1]
            )
            self.assertAlmostEqual(state["elapsed"], job["ended"] - job["t"])

    async def test_cancelled_job_records_its_end_time(self):
        stopped = asyncio.Event()

        class Process:
            returncode = None

            def __init__(self):
                self.stdout = self

            async def read(self, _size):
                await stopped.wait()
                return b""

            def terminate(self):
                stopped.set()

            async def wait(self):
                self.returncode = -15
                return self.returncode

        job = {
            "log": [],
            "pct": None,
            "phase": "Starting",
            "done": False,
            "rc": None,
            "action": "deploy",
            "t": app.time.monotonic(),
        }
        with patch.object(
            app.asyncio, "create_subprocess_exec", new=AsyncMock(return_value=Process())
        ), patch.dict(app.jobs, {"test": job}, clear=True):
            task = asyncio.create_task(app.run_job(job, ["fake"], "."))
            await asyncio.sleep(0)
            await app.cancel("test")
            await task
            self.assertTrue(job["done"])
            self.assertEqual(job["rc"], -15)
            self.assertGreaterEqual(job["ended"], job["t"])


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
                self.assertIs(
                    app.put_settings({"realsense": False})["realsense"], False
                )

    def test_deploy_passes_option_for_both_models_with_or_without_firmware(self):
        for model in ("burger", "waffle"):
            for enabled in (False, True):
                for flash in (False, True):
                    with self.subTest(model=model, enabled=enabled, flash=flash):
                        settings = {
                            **app.DEFAULTS,
                            "model": model,
                            "realsense": enabled,
                            "flash": flash,
                        }
                        args = app.COMMANDS["deploy"][1](settings)
                        self.assertIn(f"ENABLE_REALSENSE={str(enabled).lower()}", args)
                        self.assertIn(f"ROBOT_MODEL={model}", args)
                        self.assertEqual("FLASH_FIRMWARE=1" in args, flash)

    def test_invalid_or_conflicting_option_is_rejected(self):
        with tempfile.TemporaryDirectory() as directory:
            with patch.object(app, "CFG", Path(directory) / "settings.json"):
                for body in (
                    {"realsense": "false"},
                    {"realsense": 1},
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
                    self.assertEqual(
                        flash_args,
                        [
                            "env",
                            f"ROBOT_MODEL={model}",
                            f"ASTRO_ROBOT_NAMESPACE={settings['namespace']}",
                            "just",
                            "zephyr-microros-rak",
                            device,
                        ],
                    )

    def test_settings_reject_unknown_firmware_device(self):
        with patch.object(app, "load", return_value=dict(app.DEFAULTS)):
            with self.assertRaises(HTTPException) as raised:
                app.put_settings({"firmware_device": "/dev/ttyACM0"})
        self.assertEqual(raised.exception.detail, "invalid firmware device")

    def test_settings_reject_conflicting_firmware_selection(self):
        for value in ("ROBOT_MODEL=waffle", "FLASH_FIRMWARE=0"):
            with self.subTest(value=value), patch.object(
                app, "load", return_value=dict(app.DEFAULTS)
            ):
                with self.assertRaises(HTTPException) as raised:
                    app.put_settings({"model": "burger", "extra_make": value})
                self.assertEqual(raised.exception.status_code, 400)
                self.assertIn("deployment profile", raised.exception.detail)

    def test_settings_reject_invalid_robot_model(self):
        with patch.object(app, "load", return_value=dict(app.DEFAULTS)):
            with self.assertRaises(HTTPException) as raised:
                app.put_settings({"model": "unknown"})
        self.assertEqual(
            raised.exception.detail, "robot model must be burger or waffle"
        )


class FirmwareActionTest(unittest.IsolatedAsyncioTestCase):
    async def test_saved_conflicting_model_cannot_start_firmware_actions(self):
        settings = {
            **app.DEFAULTS,
            "model": "burger",
            "extra_make": "ROBOT_MODEL=waffle",
        }
        for action in ("deploy", "flash-usb"):
            with self.subTest(action=action), patch.object(
                app, "load", return_value=settings
            ), patch.dict(app.jobs, {}, clear=True):
                with self.assertRaises(HTTPException) as raised:
                    await app.run(action)
                self.assertEqual(raised.exception.status_code, 400)


class VersionQueryTest(unittest.IsolatedAsyncioTestCase):
    async def test_ssh_timeout_is_reported_as_http_error(self):
        process = types.SimpleNamespace(
            returncode=None,
            kill=lambda: None,
            wait=AsyncMock(),
            communicate=lambda: None,
        )
        with patch.object(
            app.asyncio,
            "create_subprocess_exec",
            new=AsyncMock(return_value=process),
        ), patch.object(
            app.asyncio,
            "wait_for",
            new=AsyncMock(side_effect=app.asyncio.TimeoutError),
        ):
            with self.assertRaises(HTTPException) as raised:
                await app.ssh("docker compose ps")
        self.assertEqual(raised.exception.status_code, 504)

    async def test_reports_running_versions_independently(self):
        async def fake_ssh(command, timeout):
            if "read_firmware_version.py" in command:
                return '{"version": "2.3.4", "detail": null}'
            if "ASTRO_ROBOT_MODEL" in command:
                return "burger\n"
            return "1.2.3\n"

        with patch.object(app, "ssh", side_effect=fake_ssh), patch.object(
            app, "load", return_value={**app.DEFAULTS, "model": "waffle"}
        ):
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
        self.assertEqual(
            result["rak"], {"version": None, "detail": "ROS container unavailable"}
        )
        self.assertEqual(result["model"]["value"], "waffle")

    async def test_overlay_and_invalid_or_missing_firmware_are_unknown(self):
        cases = [
            (
                '{"version": null, "detail": "No firmware version received"}',
                "No firmware version received",
            ),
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

            with self.subTest(response=response), patch.object(
                app, "ssh", side_effect=fake_ssh
            ):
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
            with self.subTest(response=response), patch.object(
                app, "ssh", new=AsyncMock(side_effect=[response])
            ):
                result = await app.model_query()
                self.assertIsNone(result["value"])
                self.assertIn(detail, result["detail"])


if __name__ == "__main__":
    unittest.main()
