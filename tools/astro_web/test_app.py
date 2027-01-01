import asyncio
import contextlib
import io
import json
import os
import runpy
import shlex
import signal
import subprocess
import sys
import tempfile
import termios
import types
import unittest
from pathlib import Path
from unittest.mock import AsyncMock, patch

import app
from fastapi import BackgroundTasks, HTTPException


class RobotSessionTest(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        app.robot_sessions.clear()

    async def asyncTearDown(self):
        app.robot_sessions.clear()

    async def test_manual_connections_capture_distinct_targets(self):
        first = {
            "host": "burger.local",
            "user": "astro",
            "model": "burger",
            "namespace": "robot_burger_1",
            "domain_id": 10,
            "firmware_device": "/dev/rak_19001_esp32s3",
        }
        second = {**first, "host": "waffle.local", "model": "waffle"}
        with patch.object(app, "ssh", new=AsyncMock(return_value="")) as ssh:
            burger = await app.connect_robot({"name": "Burger", "settings": first})
            waffle = await app.connect_robot({"name": "Waffle", "settings": second})
        self.assertNotEqual(burger["id"], waffle["id"])
        self.assertEqual(
            ssh.await_args_list[0].kwargs["settings"]["host"], "burger.local"
        )
        self.assertEqual(
            ssh.await_args_list[1].kwargs["settings"]["host"], "waffle.local"
        )
        self.assertEqual(len(await app.connected_robots()), 2)

    async def test_profile_connect_does_not_load_or_restore_profile(self):
        profile = {"id": "p1", "name": "Burger", "settings": dict(app.DEFAULTS)}
        with patch.object(app, "read_profiles", return_value=[profile]), patch.object(
            app, "ssh", new=AsyncMock(return_value="")
        ), patch.object(app, "load_profile", new_callable=AsyncMock) as load_profile:
            result = await app.connect_robot({"profile_id": "p1"})
        self.assertEqual(result["name"], "Burger")
        load_profile.assert_not_awaited()

    async def test_failed_or_duplicate_connection_does_not_create_session(self):
        target = {key: app.DEFAULTS[key] for key in app.ROBOT_TARGET_FIELDS}
        with patch.object(app, "ssh", new=AsyncMock(return_value="")) as ssh:
            ssh.side_effect = HTTPException(502, "unreachable")
            with self.assertRaises(HTTPException):
                await app.connect_robot({"name": "first", "settings": target})
            self.assertEqual(await app.connected_robots(), [])
            ssh.side_effect = None
            await app.connect_robot({"name": "first", "settings": target})
            with self.assertRaises(HTTPException) as duplicate:
                await app.connect_robot({"name": "second", "settings": target})
            self.assertEqual(duplicate.exception.status_code, 409)

    async def test_ros_queries_use_the_session_snapshot(self):
        target = {key: app.DEFAULTS[key] for key in app.ROBOT_TARGET_FIELDS}
        with patch.object(app, "ssh", new=AsyncMock(return_value="")) as ssh:
            first = await app.connect_robot({"name": "first", "settings": target})
            second = await app.connect_robot(
                {"name": "second", "settings": {**target, "host": "other.local"}}
            )
            ssh.reset_mock()
            ssh.return_value = "/robot/node\n"
            self.assertEqual(
                await app.connected_robot_nodes(first["id"]), ["/robot/node"]
            )
            self.assertEqual(
                await app.connected_robot_nodes(second["id"]), ["/robot/node"]
            )
        self.assertEqual(
            ssh.await_args_list[0].kwargs["settings"]["host"], target["host"]
        )
        self.assertEqual(
            ssh.await_args_list[1].kwargs["settings"]["host"], "other.local"
        )
        self.assertIn("/opt/ros/jazzy/setup.bash", ssh.await_args_list[0].args[0])

    async def test_same_pi_or_host_in_progress_is_rejected_without_blocking_others(
        self,
    ):
        target = {key: app.DEFAULTS[key] for key in app.ROBOT_TARGET_FIELDS}
        release = asyncio.Event()

        async def ssh(_command, timeout, settings):
            if settings["host"] == "slow.local":
                await release.wait()
                raise HTTPException(504, "ssh timeout")
            return "serial-1\0"

        with patch.object(app, "ssh", side_effect=ssh):
            slow = asyncio.create_task(
                app.connect_robot(
                    {"name": "slow", "settings": {**target, "host": "slow.local"}}
                )
            )
            await asyncio.sleep(0)
            first = await app.connect_robot({"name": "first", "settings": target})
            for host, detail in (
                ("SLOW.local.", "in progress"),
                ("alias.local", "same Raspberry Pi as first"),
            ):
                with self.assertRaises(HTTPException) as raised:
                    await app.connect_robot(
                        {"name": "again", "settings": {**target, "host": host}}
                    )
                self.assertEqual(raised.exception.status_code, 409)
                self.assertIn(detail, raised.exception.detail)
            release.set()
            with self.assertRaises(HTTPException) as failed:
                await slow
        self.assertEqual(failed.exception.status_code, 504)
        self.assertEqual(
            [robot["id"] for robot in await app.connected_robots()], [first["id"]]
        )
        self.assertFalse(app.connecting_hosts)

    async def test_disconnect_and_unscoped_api_respect_the_mode_owner(self):
        target = {key: app.DEFAULTS[key] for key in app.ROBOT_TARGET_FIELDS}
        manager = app.modes.ModeManager()
        with patch.object(app, "ssh", new=AsyncMock(return_value="")), patch.object(
            app, "workstation_modes", manager
        ):
            owner = await app.connect_robot({"name": "Burger", "settings": target})
            other = await app.connect_robot(
                {"name": "Waffle", "settings": {**target, "host": "other.local"}}
            )
            manager.owner = {"id": owner["id"], "name": "Burger"}
            manager.state, manager.mode, manager.log = "running", "map", "private"
            manager.process = object()
            status = await app.robot_mode_status(other["id"])
            self.assertEqual((status["state"], status["log"]), ("idle", ""))
            self.assertEqual(status["blocked_by"]["owner"]["name"], "Burger")
            self.assertEqual(
                (await app.robot_mode_status(owner["id"]))["log"], "private"
            )
            for action in (
                app.stop_robot_mode(other["id"]),
                app.save_robot_map(other["id"], {"name": "lab"}),
                app.start_robot_mode(other["id"], {"mode": "map"}),
                app.stop_mode(),
                app.save_map({"name": "lab"}),
                app.disconnect_robot(owner["id"]),
            ):
                with self.assertRaises(HTTPException) as raised:
                    await action
                self.assertEqual(raised.exception.status_code, 409)
            await app.disconnect_robot(other["id"])
            manager.state, manager.process = "idle", None
            await app.disconnect_robot(owner["id"])
        self.assertEqual(await app.connected_robots(), [])

    async def test_page_close_releases_robots_but_retains_a_mode_owner(self):
        target = {key: app.DEFAULTS[key] for key in app.ROBOT_TARGET_FIELDS}
        manager = app.modes.ModeManager()

        async def open_page():
            events = (await app.robot_events()).body_iterator
            return events, json.loads(await events.__anext__())["client_id"]

        with patch.object(app, "ssh", new=AsyncMock(return_value="")), patch.object(
            app, "workstation_modes", manager
        ):
            page, client = await open_page()
            other_page, other_client = await open_page()
            owner, idle, elsewhere = [
                await app.connect_robot(
                    {
                        "name": name,
                        "settings": {**target, "host": f"{name}.local"},
                        "client_id": client_id,
                    }
                )
                for name, client_id in (
                    ("owner", client),
                    ("idle", client),
                    ("elsewhere", other_client),
                )
            ]
            manager.owner = {"id": owner["id"], "name": "owner"}
            manager.state, manager.mode, manager.process = "running", "map", object()
            await page.aclose()
            await asyncio.gather(*app.release_tasks)
            remaining = {robot["id"]: robot for robot in await app.connected_robots()}
            self.assertEqual(set(remaining), {owner["id"], elsewhere["id"]})
            self.assertIsNone(remaining[owner["id"]]["client_id"])
            self.assertEqual(
                remaining[owner["id"]]["mode"], {"state": "running", "mode": "map"}
            )
            with self.assertRaises(HTTPException) as closed:
                await app.start_robot_container(owner["id"])
            self.assertEqual(closed.exception.status_code, 409)
            with self.assertRaises(HTTPException):
                await app.attach_robot(owner["id"], {"client_id": client})
            attached = await app.attach_robot(owner["id"], {"client_id": other_client})
            self.assertEqual(attached["client_id"], other_client)
            await other_page.aclose()
            await asyncio.gather(*app.release_tasks)
            self.assertEqual(
                [robot["id"] for robot in await app.connected_robots()], [owner["id"]]
            )

    async def test_disconnect_invalidates_only_that_session(self):
        target = {key: app.DEFAULTS[key] for key in app.ROBOT_TARGET_FIELDS}
        with patch.object(app, "ssh", new=AsyncMock(return_value="")):
            first = await app.connect_robot({"name": "first", "settings": target})
            second = await app.connect_robot(
                {"name": "second", "settings": {**target, "host": "other.local"}}
            )
        await app.disconnect_robot(first["id"])
        with self.assertRaises(HTTPException) as missing:
            await app.connected_robot_status(first["id"])
        self.assertEqual(missing.exception.status_code, 404)
        self.assertEqual(app.robot_session(second["id"])["name"], "second")

    async def test_version_queries_share_the_selected_robot_snapshot(self):
        target = {key: app.DEFAULTS[key] for key in app.ROBOT_TARGET_FIELDS}
        with patch.object(app, "ssh", new=AsyncMock(return_value="")) as ssh:
            robot = await app.connect_robot({"name": "first", "settings": target})
            ssh.reset_mock()
            ssh.side_effect = ["1.2.3", '{"version": "2.3.4"}', "waffle"]
            result = await app.connected_robot_versions(robot["id"])
        self.assertEqual(result["pi"]["version"], "1.2.3")
        self.assertEqual(result["rak"]["version"], "2.3.4")
        self.assertEqual(result["model"]["value"], "waffle")
        self.assertEqual(
            [call.kwargs["settings"]["host"] for call in ssh.await_args_list],
            [target["host"]] * 3,
        )


class WorkstationUiTest(unittest.IsolatedAsyncioTestCase):
    async def test_console_page_and_scripts_disable_browser_caching(self):
        for endpoint in (
            app.index,
            app.dashboard_script,
            app.serial_script,
            app.modes_script,
            app.robots_script,
        ):
            with self.subTest(endpoint=endpoint.__name__):
                self.assertEqual(endpoint().headers.get("cache-control"), "no-store")

    async def test_rtabmap_stop_targets_only_rtabmap(self):
        manager = types.SimpleNamespace(stop=AsyncMock(return_value={"state": "idle"}))
        with patch.object(app, "workstation_modes", manager):
            self.assertEqual(await app.stop_rtabmap(), {"state": "idle"})
        manager.stop.assert_awaited_once_with(expected_mode="rtabmap", owner_id=None)

    async def test_saved_map_preview_and_incomplete_map_rejection(self):
        with tempfile.TemporaryDirectory() as temp:
            maps = Path(temp)
            directory = maps / "lab"
            directory.mkdir()
            (directory / "lab.yaml").write_text("image: lab.pgm")
            (directory / "lab.pgm").write_bytes(b"P5\n2 2\n255\n\x00\x7f\xfe\xff")
            with patch.object(app.modes, "MAPS", maps):
                with self.assertRaises(HTTPException) as incomplete:
                    app.map_preview("lab")
                self.assertEqual(incomplete.exception.status_code, 404)
                (directory / ".complete").touch()
                response = app.map_preview("lab")
                self.assertEqual(response.media_type, "image/png")
                with app.Image.open(io.BytesIO(response.body)) as image:
                    self.assertEqual(list(image.getdata()), [0, 127, 254, 255])
                with self.assertRaises(HTTPException):
                    app.map_preview("../lab")
                (directory / "lab.pgm").write_bytes(b"not an image")
                with self.assertRaises(HTTPException) as invalid:
                    app.map_preview("lab")
                self.assertEqual(invalid.exception.status_code, 422)

    async def test_mode_log_listing_and_download(self):
        with tempfile.TemporaryDirectory() as temp:
            data = Path(temp)
            directory = data / "mode_logs"
            directory.mkdir()
            name = "20261230T010203123456Z_0123456789abcdef0123456789abcdef.log"
            (directory / name).write_text("mode output")
            (directory / "unrelated.txt").write_text("ignore")
            with patch.object(app.modes, "DATA", data):
                self.assertEqual(app.mode_logs(), [{"name": name, "bytes": 11}])
                self.assertEqual(
                    Path(app.mode_log_download(name).path), directory / name
                )
                with self.assertRaises(HTTPException):
                    app.mode_log_download("../unrelated.txt")

    async def test_parameters_are_bound_to_saved_model(self):
        with tempfile.TemporaryDirectory() as temp, patch.object(
            app.modes, "DATA", Path(temp)
        ), patch.object(app, "load", return_value={"model": "burger"}):
            result = await app.mode_parameters_get()
            self.assertEqual(result["parameters"]["linear_speed"], 0.22)
            with self.assertRaises(HTTPException) as mismatch:
                await app.mode_parameters_put(
                    {"model": "waffle", "parameters": result["parameters"]}
                )
            self.assertEqual(mismatch.exception.status_code, 409)


class LocalSecurityTest(unittest.IsolatedAsyncioTestCase):
    async def request(self, method, path, headers, client="127.0.0.1", body=b""):
        scope = {
            "type": "http",
            "asgi": {"version": "3.0"},
            "http_version": "1.1",
            "method": method,
            "scheme": "http",
            "path": path,
            "raw_path": path.encode(),
            "query_string": b"",
            "root_path": "",
            "server": ("127.0.0.1", 8000),
            "client": (client, 12345),
            "headers": [(k.lower().encode(), v.encode()) for k, v in headers.items()],
        }
        sent = []
        delivered = False

        async def receive():
            nonlocal delivered
            if not delivered:
                delivered = True
                return {"type": "http.request", "body": body, "more_body": False}
            await asyncio.Event().wait()

        async def send(message):
            sent.append(message)

        await app.app(scope, receive, send)
        return next(
            message["status"]
            for message in sent
            if message["type"] == "http.response.start"
        )

    async def test_only_local_same_origin_mutations_with_header_are_accepted(self):
        host = {"host": "127.0.0.1:8000"}
        self.assertEqual(await self.request("POST", "/api/run/deploy", host), 403)
        self.assertEqual(
            await self.request(
                "POST",
                "/api/run/deploy",
                {**host, "origin": "https://attacker.example", "x-astro-request": "1"},
            ),
            403,
        )
        self.assertEqual(
            await self.request(
                "POST",
                "/api/run/deploy",
                {"host": "attacker.example:8000", "x-astro-request": "1"},
            ),
            403,
        )
        self.assertEqual(
            await self.request(
                "POST",
                "/api/nonexistent",
                {**host, "origin": "http://127.0.0.1:8000", "x-astro-request": "1"},
            ),
            404,
        )
        self.assertEqual(
            await self.request(
                "POST", "/api/nonexistent", {**host, "x-astro-request": "1"}
            ),
            404,
        )
        self.assertEqual(await self.request("GET", "/api/version", host), 200)
        self.assertEqual(
            await self.request("GET", "/api/version", host, client="192.0.2.1"),
            403,
        )

    async def test_mode_parameters_http_route_enforces_active_mode_lock(self):
        manager = app.modes.ModeManager()
        settings = {"model": "burger"}
        parameters = app.mode_parameters.defaults("burger")
        body = json.dumps({"model": "burger", "parameters": parameters}).encode()
        headers = {
            "host": "127.0.0.1:8000",
            "content-type": "application/json",
            "x-astro-request": "1",
        }
        with tempfile.TemporaryDirectory() as temp, patch.object(
            app.modes, "DATA", Path(temp)
        ), patch.object(app, "workstation_modes", manager), patch.object(
            app, "load", return_value=settings
        ):
            manager.state = "running"
            self.assertEqual(
                await self.request("PUT", "/api/modes/parameters", headers, body=body),
                409,
            )
            manager.state = "idle"
            self.assertEqual(
                await self.request("PUT", "/api/modes/parameters", headers, body=body),
                200,
            )
            self.assertEqual(
                await self.request("GET", "/api/modes/parameters", headers), 200
            )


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

    async def test_stream_keeps_the_captured_target_and_compose_path(self):
        old = {**app.DEFAULTS, "host": "old.local", "remote_dir": "old-robot"}
        new = {**app.DEFAULTS, "host": "new.local", "remote_dir": "new-robot"}
        process = types.SimpleNamespace(
            stdout=types.SimpleNamespace(readline=AsyncMock(return_value=b"")),
            returncode=0,
            wait=AsyncMock(),
        )
        with patch.object(app, "load", side_effect=[old, new]), patch.object(
            app.asyncio, "create_subprocess_exec", new=AsyncMock(return_value=process)
        ) as spawn:
            response = await app.diagnostics_stream()
            first = await response.body_iterator.__anext__()
            self.assertIn("ubuntu@old.local", first)
            with self.assertRaises(StopAsyncIteration):
                await response.body_iterator.__anext__()
            args = spawn.await_args.args
            self.assertIn("ubuntu@old.local", args)
            self.assertIn("old-robot/docker-compose.yml", args[-1])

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

    async def test_exit_keeps_console_open_if_mode_shutdown_warns(self):
        tasks = BackgroundTasks()
        warning = HTTPException(503, "zero-velocity request failed")
        with patch.dict(app.jobs, {}, clear=True), patch.object(
            app.workstation_modes, "stop", new=AsyncMock(side_effect=warning)
        ):
            with self.assertRaises(HTTPException) as raised:
                await app.exit_console(tasks)
        self.assertEqual(raised.exception.status_code, 503)
        self.assertEqual(len(tasks.tasks), 0)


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
    def test_legacy_fixed_options_are_warned_and_other_snapshots_are_preserved(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            settings_file = root / "settings.json"
            profiles_file = root / "profiles.json"
            old_settings = {
                **app.DEFAULTS,
                "repo": "/old/checkout",
                "fw_dir": "/old/firmware",
                "remote_dir": "old-robot",
                "extra_make": "BUILD_JOBS=2",
            }
            old_profile = {"id": "old", "name": "Old", "settings": old_settings}
            settings_file.write_text(json.dumps(old_settings))
            profiles_file.write_text(json.dumps([old_profile]))
            with patch.object(app, "CFG", settings_file), patch.object(
                app, "PROFILES", profiles_file
            ):
                current = app.get_settings()
                self.assertEqual(current["_ignored_options"], list(app.FIXED_SETTINGS))
                for key, value in app.FIXED_SETTINGS.items():
                    self.assertEqual(current[key], value)
                self.assertEqual(app.get_profiles()[0]["settings"], current)
                app.save_profile({"name": "New", "settings": dict(app.DEFAULTS)})
                self.assertEqual(json.loads(profiles_file.read_text())[0], old_profile)
                for key in app.FIXED_SETTINGS:
                    with self.subTest(key=key), self.assertRaises(HTTPException):
                        app.put_settings({key: old_settings[key]})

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

    def test_deleting_profile_preserves_other_profiles_and_active_settings(self):
        with tempfile.TemporaryDirectory() as directory:
            config = Path(directory) / "settings.json"
            profiles_file = Path(directory) / "profiles.json"
            with patch.object(app, "CFG", config), patch.object(
                app, "PROFILES", profiles_file
            ):
                active = app.put_settings({"host": "active.local"})
                first = app.save_profile(
                    {"name": "first", "settings": dict(app.DEFAULTS)}
                )
                second = app.save_profile(
                    {
                        "name": "second",
                        "settings": {**app.DEFAULTS, "host": "other.local"},
                    }
                )

                self.assertEqual(app.delete_profile(first["id"]), {"deleted": True})
                self.assertEqual([p["id"] for p in app.get_profiles()], [second["id"]])
                self.assertEqual(app.get_settings(), active)
                with self.assertRaises(HTTPException) as missing:
                    app.delete_profile(first["id"])
                self.assertEqual(missing.exception.status_code, 404)
                self.assertEqual([p["id"] for p in app.get_profiles()], [second["id"]])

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
    async def test_legacy_profile_restores_only_to_current_checkout(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            checkout = root / "checkout"
            target = checkout / app.DEFAULTS["fw_dir"]
            target.mkdir(parents=True)
            other = root / "old-firmware"
            other.mkdir()
            (other / "local.conf").write_text('CONFIG_EXAMPLE="old"\n')
            profile = {
                "id": "old",
                "name": "Old",
                "settings": {**app.DEFAULTS, "fw_dir": str(other)},
                "firmware": [{"key": "CONFIG_EXAMPLE", "value": "snapshot"}],
            }
            profiles_file = root / "profiles.json"
            profiles_file.write_text(json.dumps([profile]))
            with patch.object(app, "REPO_ROOT", checkout), patch.object(
                app, "PROFILES", profiles_file
            ), patch.object(app, "CFG", root / "settings.json"):
                result = await app.load_profile("old")
            self.assertEqual(result["settings"]["_ignored_options"], ["fw_dir"])
            self.assertEqual(
                app.parse_conf(target / "local.conf")[0]["value"], "snapshot"
            )
            self.assertEqual(app.parse_conf(other / "local.conf")[0]["value"], "old")
            self.assertEqual(json.loads(profiles_file.read_text()), [profile])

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
            settings = dict(app.DEFAULTS)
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
            ), patch.object(app, "firmware_path", return_value=firmware_dir):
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
                self.assertEqual(app.get_settings()["fw_dir"], app.DEFAULTS["fw_dir"])
                self.assertEqual(
                    (firmware_dir / "local.conf").stat().st_mode & 0o777, 0o600
                )
                self.assertEqual(
                    (firmware_dir / "local.conf.bak").stat().st_mode & 0o777, 0o600
                )

    async def test_existing_firmware_and_backup_are_made_private(self):
        with tempfile.TemporaryDirectory() as directory:
            firmware_dir = Path(directory)
            local = firmware_dir / "local.conf"
            backup = firmware_dir / "local.conf.bak"
            local.write_text('CONFIG_EXAMPLE="old"\n')
            backup.write_text('CONFIG_EXAMPLE="older"\n')
            local.chmod(0o644)
            backup.chmod(0o644)
            settings = {**app.DEFAULTS, "fw_dir": str(firmware_dir)}
            await app.write_conf(settings, [{"key": "CONFIG_EXAMPLE", "value": "new"}])
            self.assertEqual(local.stat().st_mode & 0o777, 0o600)
            self.assertEqual(backup.stat().st_mode & 0o777, 0o600)
            self.assertEqual(app.parse_conf(backup)[0]["value"], "old")

    def test_backup_is_git_ignored(self):
        result = subprocess.run(
            [
                "git",
                "check-ignore",
                "-q",
                "--no-index",
                "firmware/zephyr/astro_mcu_software/local.conf.bak",
            ],
            cwd=app.REPO_ROOT,
            check=False,
        )
        self.assertEqual(result.returncode, 0)

    async def test_ignore_warning_checks_the_backup_as_well(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            subprocess.run(
                ["git", "init", "-q", str(root)],
                check=True,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.PIPE,
            )
            (root / ".gitignore").write_text("local.conf\n")
            settings = {**app.DEFAULTS, "fw_dir": str(root)}
            items = [{"key": "CONFIG_EXAMPLE", "value": "test"}]
            self.assertFalse((await app.write_conf(settings, items))["gitignored"])
            (root / ".gitignore").write_text("local.conf\nlocal.conf.bak\n")
            self.assertTrue((await app.write_conf(settings, items))["gitignored"])

    async def test_old_profile_does_not_replace_firmware_and_invalid_snapshot_is_rejected(
        self,
    ):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            firmware_dir = root / "firmware"
            firmware_dir.mkdir()
            local = firmware_dir / "local.conf"
            local.write_text('CONFIG_EXAMPLE="original"\n')
            settings = dict(app.DEFAULTS)
            with patch.object(app, "CFG", root / "settings.json"), patch.object(
                app, "PROFILES", root / "profiles.json"
            ), patch.object(app, "firmware_path", return_value=firmware_dir):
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

    async def test_profile_read_uses_this_checkout_and_rejects_other_paths(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            target = root / app.DEFAULTS["fw_dir"]
            target.mkdir(parents=True)
            (target / "local.conf.example").write_text('CONFIG_EXAMPLE="checkout"\n')
            settings = {
                key: value
                for key, value in app.DEFAULTS.items()
                if key not in app.FIXED_SETTINGS
            }
            with patch.object(app, "REPO_ROOT", root):
                self.assertEqual(
                    app.read_conf_for_profile({"settings": settings})["items"][0][
                        "value"
                    ],
                    "checkout",
                )
                with self.assertRaises(HTTPException):
                    app.read_conf_for_profile(
                        {"settings": {**settings, "fw_dir": str(root / "other")}}
                    )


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


class QuickDeployTest(unittest.IsolatedAsyncioTestCase):
    async def test_quick_deploy_runs_only_for_a_local_package(self):
        with tempfile.TemporaryDirectory() as directory:
            src = Path(directory) / "ros2/src"
            for folder, name in (("demo", "demo"), ("external/vendor", "vendor")):
                (src / folder).mkdir(parents=True)
                (src / folder / "package.xml").write_text(
                    f"<package><name>{name}</name></package>"
                )
            settings = {**app.DEFAULTS, "repo": directory, "flash": True}
            with patch.object(app, "load", return_value=settings), patch.object(
                app, "run_job", new=AsyncMock()
            ) as run_job, patch.dict(app.jobs, {}, clear=True):
                self.assertEqual(app.overlay_state()["packages"], ["demo"])
                self.assertIsNone(app.overlay_state()["baseline"])
                self.assertEqual(app.overlay_state()["status"], "not_initialized")
                for package in ("", "vendor", "demo FLASH_FIRMWARE=1"):
                    with self.assertRaises(HTTPException) as raised:
                        await app.run("overlay-deploy", package)
                    self.assertEqual(raised.exception.status_code, 400)
                await app.run("overlay-deploy", "demo")
                await asyncio.sleep(0)
                argv = run_job.await_args.args[1]
                self.assertEqual(argv[:2], ["make", "overlay-deploy"])
                self.assertEqual(argv[-1], "PACKAGE=demo")
                self.assertNotIn("FLASH_FIRMWARE=1", argv)

    def test_overlay_commands_share_deployment_settings_without_flashing(self):
        settings = {**app.DEFAULTS, "flash": True, "oak": True, "domain_id": 42}
        for action in ("overlay-init", "overlay-deploy", "overlay-reset"):
            with self.subTest(action=action):
                argv = app.COMMANDS[action][1](settings)
                self.assertEqual(argv, ["make", action, *app.deployment_args(settings)])
                self.assertNotIn("FLASH_FIRMWARE=1", argv)

    def test_baseline_status_and_incomplete_baseline_error(self):
        with tempfile.TemporaryDirectory() as directory:
            overlay = Path(directory) / "ros2/.overlay"
            baseline = overlay / "baseline.test"
            baseline.mkdir(parents=True)
            (overlay / "current").write_text(str(baseline))
            (baseline / "packages").write_text("robot_bringup\n")
            with patch.object(
                app, "load", return_value={**app.DEFAULTS, "repo": directory}
            ):
                self.assertEqual(app.overlay_state()["status"], "incomplete")
                (baseline / "expected").mkdir()
                for name in (
                    "image-id",
                    "image-fingerprint",
                    "manifests",
                    "expected/packages.txt",
                ):
                    (baseline / name).write_text("test")
                state = app.overlay_state()
                self.assertEqual(state["deployed"], ["robot_bringup"])
                self.assertIsNotNone(state["baseline"])
                self.assertEqual(state["status"], "ready")
                # A fresh console process must rediscover setup without any job history.
                command = (
                    "import json, app; "
                    f"app.load = lambda: {{**app.DEFAULTS, 'repo': {directory!r}}}; "
                    "print(json.dumps(app.overlay_state()))"
                )
                reopened = json.loads(
                    subprocess.check_output(
                        [sys.executable, "-c", command], cwd=app.ROOT, text=True
                    )
                )
                self.assertEqual(reopened, state)

    def test_unfinished_setup_is_not_reported_as_never_initialized(self):
        with tempfile.TemporaryDirectory() as directory:
            baseline = Path(directory) / "ros2/.overlay/baseline.partial"
            baseline.mkdir(parents=True)
            (baseline / "image-id").write_text("test")
            with patch.object(
                app, "load", return_value={**app.DEFAULTS, "repo": directory}
            ):
                state = app.overlay_state()
                self.assertEqual(state["status"], "incomplete")
                self.assertIsNone(state["baseline"])
                self.assertIn("did not finish", state["message"])
                self.assertFalse((baseline.parent / "current").exists())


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
            ("overlay-init", 0),
            ("overlay-deploy", 1),
            ("overlay-reset", 0),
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
                if action == "deploy" or action.startswith("overlay-"):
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
            pid = 123456

            def __init__(self):
                self.stdout = self

            async def read(self, _size):
                await stopped.wait()
                return b""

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

        def fake_killpg(_pid, sig):
            if sig == signal.SIGTERM:
                stopped.set()
            else:
                raise ProcessLookupError

        with patch.object(app.os, "killpg", side_effect=fake_killpg), patch.object(
            app.asyncio, "create_subprocess_exec", new=AsyncMock(return_value=Process())
        ), patch.dict(app.jobs, {"test": job}, clear=True):
            task = asyncio.create_task(app.run_job(job, ["fake"], "."))
            await asyncio.sleep(0)
            await app.cancel("test")
            await task
            self.assertTrue(job["done"])
            self.assertEqual(job["rc"], -15)
            self.assertGreaterEqual(job["ended"], job["t"])

    async def test_cancel_before_spawn_does_not_start_a_command(self):
        job = {"log": [], "done": False, "phase": "Starting"}
        with patch.dict(app.jobs, {"test": job}, clear=True), patch.object(
            app.asyncio, "create_subprocess_exec", new=AsyncMock()
        ) as spawn:
            await app.cancel("test")
            await app.run_job(job, ["fake"], ".")
            spawn.assert_not_awaited()
            self.assertTrue(job["done"])
            self.assertEqual(job["phase"], "Cancelled")

    async def test_cancel_during_spawn_stops_the_started_process(self):
        spawning = asyncio.Event()
        release = asyncio.Event()
        stopped = asyncio.Event()

        class Process:
            pid = 123456
            returncode = None

            def __init__(self):
                self.stdout = self

            async def read(self, _size):
                await stopped.wait()
                return b""

            async def wait(self):
                return -signal.SIGTERM

        async def spawn(*_args, **_kwargs):
            spawning.set()
            await release.wait()
            return Process()

        def fake_killpg(_pid, sig):
            if sig == signal.SIGTERM:
                stopped.set()
            else:
                raise ProcessLookupError

        job = {"log": [], "done": False, "phase": "Starting"}
        with patch.dict(app.jobs, {"test": job}, clear=True), patch.object(
            app.asyncio, "create_subprocess_exec", side_effect=spawn
        ), patch.object(app.os, "killpg", side_effect=fake_killpg):
            task = asyncio.create_task(app.run_job(job, ["fake"], "."))
            await spawning.wait()
            await app.cancel("test")
            release.set()
            await task
            self.assertTrue(stopped.is_set())
            self.assertEqual(job["phase"], "Cancelled")

    async def test_cancel_stops_a_child_that_ignores_termination(self):
        code = (
            "import subprocess,sys,time; "
            "subprocess.Popen([sys.executable,'-c',"
            "'import signal,time; signal.signal(signal.SIGTERM,signal.SIG_IGN); "
            'print("child ready",flush=True); time.sleep(60)\']); time.sleep(60)'
        )
        job = {
            "log": [],
            "pct": None,
            "phase": "Starting",
            "done": False,
            "rc": None,
            "action": "deploy",
            "t": app.time.monotonic(),
        }
        with patch.dict(app.jobs, {"test": job}, clear=True):
            task = asyncio.create_task(
                app.run_job(job, [sys.executable, "-c", code], ".")
            )
            try:
                deadline = app.time.monotonic() + 5
                while "child ready" not in job["log"]:
                    if task.done() or app.time.monotonic() > deadline:
                        self.fail(f"child did not start: {job['log']}")
                    await asyncio.sleep(0.01)
                await app.cancel("test")
                await asyncio.wait_for(task, timeout=8)
                self.assertEqual(job["phase"], "Cancelled")
                self.assertTrue(job["done"])
            finally:
                if not task.done():
                    os.killpg(job["proc"].pid, signal.SIGKILL)
                    await task


class RealSenseDeploymentTest(unittest.TestCase):
    def test_existing_profile_defaults_off_and_saves_changes(self):
        with tempfile.TemporaryDirectory() as directory:
            config = Path(directory) / "settings.json"
            config.write_text('{"model": "burger", "oak": true}')
            with patch.object(app, "CFG", config):
                self.assertIs(app.get_settings()["realsense"], False)
                self.assertEqual(app.get_settings()["realsense_mode"], "rgb")
                self.assertIs(app.put_settings({"realsense": True})["realsense"], True)
                self.assertEqual(
                    app.put_settings({"realsense_mode": "rgbd"})["realsense_mode"],
                    "rgbd",
                )
                self.assertEqual(
                    json.loads(config.read_text())["realsense_mode"], "rgbd"
                )
                self.assertIs(json.loads(config.read_text())["realsense"], True)
                self.assertIs(app.get_settings()["oak"], True)
                self.assertIs(
                    app.put_settings({"realsense": False})["realsense"], False
                )

    def test_deploy_passes_option_for_both_models_with_or_without_firmware(self):
        for model in ("burger", "waffle"):
            for enabled in (False, True):
                for flash in (False, True):
                    for mode in ("rgb", "rgbd"):
                        with self.subTest(
                            model=model, enabled=enabled, flash=flash, mode=mode
                        ):
                            settings = {
                                **app.DEFAULTS,
                                "model": model,
                                "realsense": enabled,
                                "realsense_mode": mode,
                                "flash": flash,
                            }
                            args = app.COMMANDS["deploy"][1](settings)
                            self.assertIn(
                                f"ENABLE_REALSENSE={str(enabled).lower()}", args
                            )
                            self.assertIn(f"REALSENSE_CAMERA_MODE={mode}", args)
                            self.assertIn(f"ROBOT_MODEL={model}", args)
                            self.assertEqual("FLASH_FIRMWARE=1" in args, flash)

    def test_invalid_or_conflicting_option_is_rejected(self):
        with tempfile.TemporaryDirectory() as directory:
            with patch.object(app, "CFG", Path(directory) / "settings.json"):
                for body in (
                    {"realsense": "false"},
                    {"realsense": 1},
                    {"realsense_mode": "depth"},
                    {"realsense_mode": None},
                    {"extra_make": "ENABLE_REALSENSE=true"},
                ):
                    with self.subTest(body=body):
                        with self.assertRaises(HTTPException) as raised:
                            app.put_settings(body)
                        self.assertEqual(raised.exception.status_code, 400)


class OdometryTfDeploymentTest(unittest.TestCase):
    def test_existing_profile_defaults_on_and_option_is_passed_to_deploy(self):
        with tempfile.TemporaryDirectory() as directory:
            config = Path(directory) / "settings.json"
            config.write_text('{"model": "waffle"}')
            with patch.object(app, "CFG", config):
                self.assertIs(app.get_settings()["publish_odom_tf"], True)
                self.assertIs(
                    app.put_settings({"publish_odom_tf": False})["publish_odom_tf"],
                    False,
                )
                self.assertIn(
                    "PUBLISH_ODOM_TF=false", app.COMMANDS["deploy"][1](app.load())
                )
                with self.assertRaises(HTTPException):
                    app.put_settings({"publish_odom_tf": "false"})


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
                self.assertIn("fixed by the console", raised.exception.detail)

    def test_settings_reject_invalid_robot_model(self):
        with patch.object(app, "load", return_value=dict(app.DEFAULTS)):
            with self.assertRaises(HTTPException) as raised:
                app.put_settings({"model": "unknown"})
        self.assertEqual(
            raised.exception.detail, "robot model must be burger or waffle"
        )


class FirmwareActionTest(unittest.IsolatedAsyncioTestCase):
    async def test_flash_actions_reject_a_different_firmware_path(self):
        settings = {**app.DEFAULTS, "fw_dir": "/tmp/other-firmware", "flash": True}
        for action in ("deploy", "flash-usb"):
            with self.subTest(action=action), patch.object(
                app, "load", return_value=settings
            ), patch.dict(app.jobs, {}, clear=True):
                with self.assertRaises(HTTPException) as raised:
                    await app.run(action)
                self.assertIn("firmware app path", raised.exception.detail)
        app.validate_flash_path(dict(app.DEFAULTS))

    async def test_old_build_options_are_not_passed_to_deploy(self):
        settings = app.normalize_settings(
            {**app.DEFAULTS, "extra_make": "ROBOT_MODEL=waffle BUILD_JOBS=2"}
        )
        args = app.COMMANDS["deploy"][1](settings)
        self.assertNotIn("BUILD_JOBS=2", args)
        self.assertEqual(settings["_ignored_options"], ["extra_make"])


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


class SerialMonitorTest(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.log_temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.log_temp.cleanup)
        self.log_dir = Path(self.log_temp.name) / "serial_logs"
        self.log_patch = patch.object(app, "SERIAL_LOG_DIR", self.log_dir)
        self.log_patch.start()
        self.addCleanup(self.log_patch.stop)
        self.container_log_dir = Path(self.log_temp.name) / "ros_logs"
        self.container_log_patch = patch.object(
            app, "CONTAINER_LOG_DIR", self.container_log_dir
        )
        self.container_log_patch.start()
        self.addCleanup(self.container_log_patch.stop)
        self.master, self.slave = os.openpty()
        self.device = os.ttyname(self.slave)
        self.original = termios.tcgetattr(self.slave)
        self.spawn = asyncio.create_subprocess_exec
        self.processes = []

    async def asyncTearDown(self):
        await asyncio.gather(app.stop_serial_session(), app.stop_container_session())
        os.close(self.master)
        os.close(self.slave)

    async def start_monitor(self, saved=True):
        async def local_ssh(*args, **kwargs):
            process = await self.spawn(*shlex.split(args[-1]), **kwargs)
            self.processes.append(process)
            return process

        with patch.object(app, "load", return_value=app.DEFAULTS.copy()), patch.object(
            app.asyncio, "create_subprocess_exec", side_effect=local_ssh
        ):
            response = await app.serial_stream({"device": self.device, "baud": 115200})
            iterator = response.body_iterator
            connecting = json.loads(await asyncio.wait_for(iterator.__anext__(), 3))
            log_event = json.loads(await asyncio.wait_for(iterator.__anext__(), 3))
            connected = json.loads(await asyncio.wait_for(iterator.__anext__(), 3))
        self.assertIn("ubuntu@pi.local", connecting["value"])
        self.assertEqual(log_event["type"], "log")
        if saved:
            self.assertTrue((self.log_dir / log_event["value"]).exists())
        self.assertEqual(connected["type"], "status", connected)
        self.assertIn(self.device, connected["value"])
        return iterator

    async def test_streams_output_and_stop_releases_port_and_restores_settings(self):
        iterator = await self.start_monitor()
        with self.assertRaises(OSError):
            os.open(self.device, os.O_RDONLY | os.O_NOCTTY)
        os.write(self.master, b"RAK hello\n")
        message = json.loads(await asyncio.wait_for(iterator.__anext__(), 3))
        self.assertEqual(message, {"type": "data", "value": "RAK hello\n"})
        logs = app.serial_logs()
        self.assertEqual(len(logs), 1)
        path = self.log_dir / logs[0]["name"]
        self.assertTrue(path.read_text().endswith("RAK hello\n"))
        self.assertIn(f"# Device: {self.device}; baud: 115200", path.read_text())
        self.assertEqual(path.stat().st_mode & 0o777, 0o600)
        self.assertEqual(self.log_dir.stat().st_mode & 0o777, 0o700)
        await asyncio.wait_for(app.serial_stop(), 6)
        self.assertEqual(json.loads(await iterator.__anext__())["type"], "end")
        await iterator.aclose()
        self.assertEqual(self.processes[0].returncode, 0)
        self.assertEqual(termios.tcgetattr(self.slave), self.original)
        fd = os.open(self.device, os.O_RDONLY | os.O_NOCTTY)
        os.close(fd)
        response = app.serial_log_download(path.name)
        self.assertEqual(response.path, path)
        sent = []

        async def send(message):
            sent.append(message)

        await response(
            {"type": "http", "method": "GET", "headers": []}, AsyncMock(), send
        )
        downloaded = b"".join(message.get("body", b"") for message in sent)
        self.assertEqual(downloaded.decode(), path.read_text())
        self.assertEqual(app.serial_logs()[0]["bytes"], len(downloaded))

    async def test_browser_disconnect_and_console_exit_stop_the_reader(self):
        iterator = await self.start_monitor()
        session = app.profile_viewers.get("serial")
        await iterator.aclose()
        await asyncio.wait_for(session["task"], 6)
        self.assertEqual(self.processes[-1].returncode, 0)
        self.assertEqual(termios.tcgetattr(self.slave), self.original)

        iterator = await self.start_monitor()
        tasks = BackgroundTasks()
        with patch.dict(app.jobs, {}, clear=True):
            await asyncio.wait_for(app.exit_console(tasks), 6)
        self.assertEqual(self.processes[-1].returncode, 0)
        self.assertEqual(termios.tcgetattr(self.slave), self.original)
        await iterator.aclose()

    async def test_http_disconnect_closes_the_remote_reader(self):
        async def local_ssh(*args, **kwargs):
            process = await self.spawn(*shlex.split(args[-1]), **kwargs)
            self.processes.append(process)
            return process

        incoming, outgoing = asyncio.Queue(), asyncio.Queue()
        body = json.dumps({"device": self.device, "baud": 115200}).encode()
        incoming.put_nowait({"type": "http.request", "body": body, "more_body": False})
        scope = {
            "type": "http",
            "asgi": {"version": "3.0"},
            "http_version": "1.1",
            "method": "POST",
            "scheme": "http",
            "path": "/api/serial/stream",
            "raw_path": b"/api/serial/stream",
            "query_string": b"",
            "root_path": "",
            "server": ("127.0.0.1", 8000),
            "client": ("127.0.0.1", 12345),
            "headers": [
                (b"host", b"127.0.0.1:8000"),
                (b"content-type", b"application/json"),
                (b"x-astro-request", b"1"),
            ],
        }
        with patch.object(app, "load", return_value=app.DEFAULTS.copy()), patch.object(
            app.asyncio, "create_subprocess_exec", side_effect=local_ssh
        ):
            request = asyncio.create_task(app.app(scope, incoming.get, outgoing.put))
            while True:
                message = await asyncio.wait_for(outgoing.get(), 3)
                if b"Listening on" in message.get("body", b""):
                    break
            session = app.profile_viewers.get("serial")
            incoming.put_nowait({"type": "http.disconnect"})
            await asyncio.wait_for(request, 3)
            await asyncio.wait_for(session["task"], 6)
        self.assertEqual(self.processes[0].returncode, 0)
        self.assertEqual(termios.tcgetattr(self.slave), self.original)

    async def test_rejects_bad_inputs_and_a_second_monitor(self):
        for body in (
            {"device": "/dev/../etc/passwd", "baud": 115200},
            {"device": "/dev/ttyUSB0;echo bad", "baud": 115200},
            {"device": "/dev/ttyUSB0", "baud": True},
            {"device": "/dev/ttyUSB0", "baud": 12345},
        ):
            with self.subTest(body=body), self.assertRaises(HTTPException) as raised:
                await app.serial_stream(body)
            self.assertEqual(raised.exception.status_code, 400)
        iterator = await self.start_monitor()
        with self.assertRaises(HTTPException) as raised:
            await app.serial_stream({"device": self.device, "baud": 115200})
        self.assertEqual(raised.exception.status_code, 409)
        await iterator.aclose()

    async def test_remote_open_failure_is_reported(self):
        async def local_ssh(*args, **kwargs):
            process = await self.spawn(*shlex.split(args[-1]), **kwargs)
            self.processes.append(process)
            return process

        with patch.object(app, "load", return_value=app.DEFAULTS.copy()), patch.object(
            app.asyncio, "create_subprocess_exec", side_effect=local_ssh
        ):
            response = await app.serial_stream(
                {"device": "/dev/astro-serial-not-present", "baud": 115200}
            )
            iterator = response.body_iterator
            messages = [
                json.loads(await asyncio.wait_for(iterator.__anext__(), 3))
                for _ in range(4)
            ]
        self.assertEqual(
            [message["type"] for message in messages], ["status", "log", "error", "end"]
        )
        self.assertIn("astro-serial-not-present", messages[2]["value"])
        self.assertIsNone(app.profile_viewers.get("serial"))
        await iterator.aclose()

    async def test_log_creation_failure_does_not_open_serial_port(self):
        with patch.object(app, "load", return_value=app.DEFAULTS.copy()), patch.object(
            app, "create_monitor_log", side_effect=OSError("Disk full")
        ), patch.object(
            app.asyncio, "create_subprocess_exec", new=AsyncMock()
        ) as spawn:
            response = await app.serial_stream({"device": self.device, "baud": 115200})
            messages = [
                json.loads(
                    await asyncio.wait_for(response.body_iterator.__anext__(), 3)
                )
                for _ in range(3)
            ]
        spawn.assert_not_called()
        self.assertEqual(
            [message["type"] for message in messages], ["status", "error", "end"]
        )
        self.assertIn("Disk full", messages[1]["value"])
        self.assertIsNone(app.profile_viewers.get("serial"))
        await response.body_iterator.aclose()

    async def test_log_write_failure_stops_and_closes_reader(self):
        class FailingLog:
            closed = False

            def write(self, _value):
                raise OSError("Disk full during write")

            def flush(self):
                pass

            def close(self):
                self.closed = True

        log = FailingLog()
        with patch.object(app, "create_monitor_log", return_value=("failed.log", log)):
            iterator = await self.start_monitor(saved=False)
            os.write(self.master, b"RAK output\n")
            error = json.loads(await asyncio.wait_for(iterator.__anext__(), 3))
            end = json.loads(await asyncio.wait_for(iterator.__anext__(), 6))
        self.assertEqual(error["type"], "error")
        self.assertIn("Disk full during write", error["value"])
        self.assertEqual(end["type"], "end")
        self.assertTrue(log.closed)
        self.assertEqual(self.processes[0].returncode, 0)
        self.assertEqual(termios.tcgetattr(self.slave), self.original)
        await iterator.aclose()

    async def start_container_monitor(self, failure=False):
        docker = Path(self.log_temp.name) / "docker"
        docker.write_text(
            "#!/usr/bin/env python3\n"
            "import json, os, sys, time\n"
            "print(json.dumps(sys.argv[1:]), flush=True)\n"
            "print(f'pid={os.getpid()}', flush=True)\n"
            + (
                "print('Docker unavailable', flush=True)\nsys.exit(3)\n"
                if failure
                else "print('[INFO] ROS ready', flush=True)\ntime.sleep(60)\n"
            )
        )
        docker.chmod(0o700)

        async def local_ssh(*args, **kwargs):
            env = {**os.environ, "PATH": self.log_temp.name + ":" + os.environ["PATH"]}
            process = await self.spawn(*shlex.split(args[-1]), env=env, **kwargs)
            self.processes.append(process)
            return process

        with patch.object(app, "load", return_value=app.DEFAULTS.copy()), patch.object(
            app.asyncio, "create_subprocess_exec", side_effect=local_ssh
        ):
            response = await app.container_stream()
            iterator = response.body_iterator
            messages = [
                json.loads(await asyncio.wait_for(iterator.__anext__(), 3))
                for _ in range(3)
            ]
        self.assertEqual(
            [message["type"] for message in messages], ["status", "log", "status"]
        )
        return iterator

    async def test_container_logs_save_and_stop_only_the_viewer(self):
        serial_iterator = await self.start_monitor()
        serial = app.profile_viewers.get("serial")
        iterator = await self.start_container_monitor()
        output = ""
        while "[INFO] ROS ready\n" not in output:
            event = json.loads(await asyncio.wait_for(iterator.__anext__(), 3))
            self.assertEqual(event["type"], "data", event)
            output += event["value"]
        lines = output.splitlines()
        args = json.loads(lines[0])
        self.assertEqual(args[:4], ["compose", "-p", "astro", "-f"])
        self.assertEqual(args[4], str(Path.home() / "astro-robot/docker-compose.yml"))
        self.assertEqual(
            args[5:],
            ["logs", "--follow", "--no-color", "--timestamps", "--tail", "100", "ros"],
        )
        child_pid = int(lines[1].split("=")[1])
        with self.assertRaises(HTTPException) as raised:
            await app.container_stream()
        self.assertEqual(raised.exception.status_code, 409)
        await asyncio.wait_for(app.container_stop(), 6)
        self.assertIs(app.profile_viewers.get("serial"), serial)
        self.assertIsNone(self.processes[0].returncode)
        self.assertEqual(self.processes[1].returncode, 0)
        with self.assertRaises(ProcessLookupError):
            os.kill(child_pid, 0)
        self.assertEqual(json.loads(await iterator.__anext__())["type"], "end")
        logs = app.container_logs()
        self.assertEqual(len(logs), 1)
        path = self.container_log_dir / logs[0]["name"]
        self.assertTrue(path.read_text().endswith(output))
        self.assertEqual(app.container_log_download(path.name).path, path)
        self.assertEqual(path.stat().st_mode & 0o777, 0o600)
        await iterator.aclose()
        await serial_iterator.aclose()

    async def test_container_disconnect_and_console_exit_stop_viewers(self):
        iterator = await self.start_container_monitor()
        session = app.profile_viewers.get("container")
        await iterator.aclose()
        await asyncio.wait_for(session["task"], 6)
        self.assertIsNone(app.profile_viewers.get("container"))
        self.assertEqual(self.processes[-1].returncode, 0)
        serial_iterator = await self.start_monitor()
        iterator = await self.start_container_monitor()
        with patch.dict(app.jobs, {}, clear=True):
            await asyncio.wait_for(app.exit_console(BackgroundTasks()), 6)
        self.assertIsNone(app.profile_viewers.get("serial"))
        self.assertIsNone(app.profile_viewers.get("container"))
        self.assertTrue(all(process.returncode == 0 for process in self.processes))
        await iterator.aclose()
        await serial_iterator.aclose()

    async def test_robot_viewers_share_a_page_stream_and_stop_independently(self):
        docker = Path(self.log_temp.name) / "docker"
        docker.write_text("#!/bin/sh\necho ready\nexec sleep 60\n")
        docker.chmod(0o700)
        hosts = []

        async def local_ssh(*args, **kwargs):
            hosts.append(next(arg for arg in args if "@" in arg))
            env = {**os.environ, "PATH": self.log_temp.name + ":" + os.environ["PATH"]}
            process = await self.spawn(*shlex.split(args[-1]), env=env, **kwargs)
            self.processes.append(process)
            return process

        target = {key: app.DEFAULTS[key] for key in app.ROBOT_TARGET_FIELDS}
        events = (await app.robot_events()).body_iterator
        client_id = json.loads(await events.__anext__())["client_id"]

        async def until(robot, viewer, kind, text=""):
            while True:
                event = json.loads(await asyncio.wait_for(events.__anext__(), 6))
                if (event.get("robot"), event.get("viewer"), event["type"]) == (
                    robot["id"],
                    viewer,
                    kind,
                ) and text in event["value"]:
                    return event

        with patch.object(app, "ssh", new=AsyncMock(return_value="")):
            burger, waffle = [
                await app.connect_robot(
                    {
                        "name": host,
                        "settings": {**target, "host": host},
                        "client_id": client_id,
                    }
                )
                for host in ("burger.local", "waffle.local")
            ]
        serial = {"device": self.device, "baud": 115200}
        with patch.object(
            app.asyncio, "create_subprocess_exec", side_effect=local_ssh
        ), patch.object(
            app, "load", return_value={**app.DEFAULTS, "host": "burger.local"}
        ):
            await app.start_robot_serial(burger["id"], serial)
            await until(burger, "serial", "status", "Listening")
            for conflict in (
                app.start_robot_serial(burger["id"], serial),
                app.serial_stream(serial),
            ):
                with self.assertRaises(HTTPException) as raised:
                    await conflict
                self.assertEqual(raised.exception.status_code, 409)
            await app.start_robot_container(waffle["id"])
            await until(waffle, "container", "data", "ready")
        self.assertEqual(hosts, ["ubuntu@burger.local", "ubuntu@waffle.local"])
        self.assertEqual(app.container_logs()[0]["target"], "ubuntu@waffle.local")
        os.write(self.master, b"still here\n")
        await until(burger, "serial", "data", "still here")
        result = await asyncio.wait_for(app.disconnect_robot(burger["id"]), 6)
        self.assertEqual(result, {"ok": True, "cleanup_errors": []})
        await until(burger, "serial", "end")
        self.assertEqual(termios.tcgetattr(self.slave), self.original)
        self.assertIsNone(self.processes[1].returncode)
        await events.aclose()
        await asyncio.wait_for(asyncio.gather(*app.release_tasks), 6)
        self.assertEqual(self.processes[1].returncode, 0)
        self.assertEqual(app.robot_sessions, {})

    async def test_disconnect_reports_viewer_cleanup_failure(self):
        with patch.object(app, "ssh", new=AsyncMock(return_value="")):
            robot = await app.connect_robot(
                {
                    "name": "Burger",
                    "settings": {
                        key: app.DEFAULTS[key] for key in app.ROBOT_TARGET_FIELDS
                    },
                }
            )
        app.robot_sessions[robot["id"]]["viewers"]["serial"] = {
            "stop": asyncio.Event(),
            "task": asyncio.create_task(asyncio.sleep(0)),
            "cleanup_error": "remote cleanup may be delayed",
        }
        result = await app.disconnect_robot(robot["id"])
        self.assertEqual(result["cleanup_errors"], ["remote cleanup may be delayed"])
        self.assertEqual(await app.connected_robots(), [])

    async def test_container_failure_is_reported_and_partial_log_saved(self):
        iterator = await self.start_container_monitor(failure=True)
        messages = []
        while True:
            event = json.loads(await asyncio.wait_for(iterator.__anext__(), 6))
            messages.append(event)
            if event["type"] == "end":
                break
        errors = [event["value"] for event in messages if event["type"] == "error"]
        self.assertTrue(any("docker exit 3" in error for error in errors), errors)
        path = self.container_log_dir / app.container_logs()[0]["name"]
        self.assertIn("Docker unavailable", path.read_text())
        self.assertIsNone(app.profile_viewers.get("container"))
        await iterator.aclose()

    async def test_log_download_rejects_other_paths_and_symlinks(self):
        self.assertEqual(app.serial_logs(), [])
        for name in ("../settings.json", "settings.json", "missing.log"):
            with self.subTest(name=name), self.assertRaises(HTTPException) as raised:
                app.serial_log_download(name)
            self.assertEqual(raised.exception.status_code, 404)
        name, log = app.create_monitor_log(app.DEFAULTS, self.device, 115200)
        log.close()
        path = self.log_dir / name
        path.unlink()
        path.symlink_to(app.ROOT / "app.py")
        self.assertEqual(app.serial_logs(), [])
        with self.assertRaises(HTTPException) as raised:
            app.serial_log_download(name)
        self.assertEqual(raised.exception.status_code, 404)


if __name__ == "__main__":
    unittest.main()
