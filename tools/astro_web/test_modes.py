import asyncio
import json
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import AsyncMock, Mock, patch

import mode_parameters
import mode_supervisor
import modes
from fastapi import HTTPException


class CommandEnvironmentTest(unittest.TestCase):
    def test_host_enters_selected_distrobox(self):
        with patch.dict(os.environ, {}, clear=True):
            command = modes.distrobox_command("jazzy", 10, "echo", "ready")
        self.assertEqual(
            command[:6], ["distrobox", "enter", "--no-tty", "--name", "jazzy", "--"]
        )
        self.assertEqual(command[-3:], ["10", "echo", "ready"])

    def test_console_inside_selected_distrobox_runs_directly(self):
        environment = {"CONTAINER_ID": "jazzy", "DISTROBOX_HOST_HOME": "/home/test"}
        with patch.dict(os.environ, environment, clear=True):
            command = modes.distrobox_command("jazzy", 10, "echo", "ready")
            with self.assertRaises(HTTPException) as error:
                modes.distrobox_command("other", 10, "echo", "ready")
        self.assertEqual(command[:2], ["bash", "-c"])
        self.assertEqual(command[-3:], ["10", "echo", "ready"])
        self.assertEqual(error.exception.status_code, 400)


class WorkstationModesTest(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        root = Path(self.temp.name)
        (root / "ros2" / "install").mkdir(parents=True)
        (root / "ros2" / "install" / "setup.bash").touch()
        self.data = root / "data"
        self.maps = self.data / "maps"
        for key, value in (("ROOT", root), ("DATA", self.data), ("MAPS", self.maps)):
            mock = patch.object(modes, key, value)
            mock.start()
            self.addCleanup(mock.stop)
        self.manager = modes.ModeManager()
        self.settings = {"namespace": "robot1", "model": "waffle", "domain_id": 10}
        self.spawn = asyncio.create_subprocess_exec
        self.commands = []
        self.fail_map = False
        self.fail_launch = False
        self.stop_warning = False
        self.long_output = False
        self.long_map_output = False

        async def fake_spawn(*args, **kwargs):
            self.commands.append(args)
            if "mode_supervisor.py" in " ".join(args):
                if self.fail_launch:
                    program = (
                        "import sys; print('launch failed', flush=True); sys.exit(1)"
                    )
                else:
                    warning = (
                        "print('WARNING: zero-velocity request failed', flush=True); "
                        if self.stop_warning
                        else ""
                    )
                    program = (
                        "import sys; "
                        + (
                            "print('x' * 120000, flush=True); "
                            if self.long_output
                            else ""
                        )
                        + "print('ASTRO_MODE_STARTED', flush=True); "
                        f"sys.stdin.read(); {warning}print('ASTRO_MODE_STOPPED', flush=True)"
                    )
                return await self.spawn(sys.executable, "-u", "-c", program, **kwargs)
            prefix = args[args.index("-f") + 1]
            program = (
                "import pathlib,sys; p=pathlib.Path(sys.argv[1]); "
                "p.with_suffix('.yaml').write_text('image: map.pgm'); "
                "p.with_suffix('.pgm').write_bytes(b'P5'); "
                + ("print('y' * 12000); " if self.long_map_output else "")
                + "sys.exit(int(sys.argv[2]))"
            )
            return await self.spawn(
                sys.executable, "-c", program, prefix, str(int(self.fail_map)), **kwargs
            )

        mock = patch.object(
            modes.asyncio, "create_subprocess_exec", side_effect=fake_spawn
        )
        mock.start()
        self.addCleanup(mock.stop)

    async def asyncTearDown(self):
        await self.manager.stop()

    async def start_mapping(self):
        await self.manager.start({"mode": "map", "distrobox": "jazzy"}, self.settings)
        for _ in range(100):
            if self.manager.state == "running":
                return
            await asyncio.sleep(0.01)
        self.fail("mode did not start")

    async def test_mapping_save_and_stop_use_start_snapshot(self):
        await self.start_mapping()
        self.settings.update(namespace="robot2", domain_id=11)
        result = await self.manager.save_map("lab_1")
        self.assertEqual(result["name"], "lab_1")
        self.assertEqual(modes.list_maps(), ["lab_1"])
        command = self.commands[-1]
        self.assertIn("/robot1/map", command)
        self.assertIn("10", command)
        with self.assertRaises(HTTPException) as error:
            await self.manager.start({"mode": "map"}, self.settings)
        self.assertEqual(error.exception.status_code, 409)
        with self.assertRaises(HTTPException) as error:
            await self.manager.save_map("lab_1")
        self.assertEqual(error.exception.status_code, 409)
        self.assertEqual((await self.manager.stop())["state"], "idle")

    async def test_mode_is_bound_to_its_robot_session(self):
        settings = {**self.settings, "user": "astro", "host": "burger.local"}
        session = {"id": "r1", "name": "Burger", "closing": True}
        with self.assertRaises(HTTPException) as closing:
            await self.manager.start({"mode": "map"}, settings, session)
        self.assertEqual(closing.exception.status_code, 409)
        self.assertEqual(self.commands, [])
        session["closing"] = False
        await self.manager.start({"mode": "map"}, settings, session)
        self.assertTrue(self.manager.owned_by("r1"))
        self.assertFalse(self.manager.owned_by("r2"))
        for owner in ("r2", None):
            with self.assertRaises(HTTPException) as other:
                await self.manager.stop(owner_id=owner)
            self.assertEqual(other.exception.status_code, 409)
            self.assertIn("Burger", other.exception.detail)
        log = (self.data / "mode_logs" / self.manager.log_name).read_text()
        self.assertIn("# Target: astro@burger.local\n", log)
        while self.manager.state == "starting":
            await asyncio.sleep(0.01)
        self.assertEqual((await self.manager.stop(owner_id="r1"))["state"], "idle")
        self.assertFalse(self.manager.owned_by("r1"))

    async def test_tuning_persists_per_model_and_is_locked_during_mode(self):
        parameters = mode_parameters.defaults("waffle")
        parameters.update(linear_speed=0.04, map_resolution=0.025, progress_time=20.0)
        await self.manager.save_parameters("waffle", parameters)
        self.assertEqual(
            mode_parameters.load(self.data / "mode_parameters.json", "waffle"),
            parameters,
        )
        self.assertEqual(
            mode_parameters.load(self.data / "mode_parameters.json", "burger"),
            mode_parameters.defaults("burger"),
        )
        await self.start_mapping()
        self.assertEqual(self.manager.snapshot["parameters"], parameters)
        command = self.commands[-1]
        self.assertEqual(
            json.loads(command[command.index("--parameters") + 1]), parameters
        )
        with self.assertRaises(HTTPException) as error:
            await self.manager.save_parameters("waffle", parameters)
        self.assertEqual(error.exception.status_code, 409)

    async def test_invalid_tuning_and_model_mismatch_are_rejected(self):
        parameters = mode_parameters.defaults("waffle")
        for value in (0, -1, float("nan"), float("inf"), True, 0.27, 10**400):
            with self.subTest(value=value), self.assertRaises(HTTPException):
                await self.manager.save_parameters(
                    "waffle", {**parameters, "linear_speed": value}
                )
        with self.assertRaises(HTTPException) as error:
            await self.manager.start(
                {"mode": "map", "parameters": parameters, "parameter_model": "burger"},
                self.settings,
            )
        self.assertEqual(error.exception.status_code, 409)
        self.assertFalse(self.commands)

    async def test_mode_log_persists_full_output_and_map_save(self):
        self.long_output = True
        self.long_map_output = True
        await self.start_mapping()
        await self.manager.save_map("lab")
        name = self.manager.log_name
        await self.manager.stop()
        path = self.data / "mode_logs" / name
        text = path.read_text()
        self.assertIn("x" * 120000, text)
        self.assertIn("Map save:", text)
        self.assertIn("y" * 12000, text)
        self.assertIn("ASTRO_MODE_STOPPED", text)
        self.assertIn('"model": "waffle"', text)
        self.assertLessEqual(len(self.manager.log), 100000)
        self.assertEqual(path.stat().st_mode & 0o777, 0o600)

    async def test_rtabmap_uses_shared_lifecycle_and_preserves_database(self):
        database = self.data / "rtabmap/robot1/lab.db"
        database.parent.mkdir(parents=True)
        database.write_text("existing session")
        status = await self.manager.start(
            {
                "mode": "rtabmap",
                "distrobox": "jazzy",
                "session": "lab",
                "camera_profile": "d455",
                "odometry_mode": "wheel",
                "image_transport": "compressed",
            },
            self.settings,
        )
        self.assertEqual(status["snapshot"]["database_path"], str(database))
        command = self.commands[-1]
        self.assertEqual(command[command.index("--database-path") + 1], str(database))
        self.assertEqual(command[command.index("--camera-profile") + 1], "d455")
        self.assertEqual(command[command.index("--odometry-mode") + 1], "wheel")
        self.assertEqual(command[command.index("--image-transport") + 1], "compressed")
        self.assertEqual(status["snapshot"]["image_transport"], "compressed")
        self.assertNotIn("--parameters", command)
        with self.assertRaises(HTTPException) as error:
            await self.manager.start({"mode": "map"}, self.settings)
        self.assertEqual(error.exception.status_code, 409)
        with self.assertRaises(HTTPException) as error:
            await self.manager.stop(expected_mode="navigate")
        self.assertEqual(error.exception.status_code, 409)
        self.assertIsNotNone(self.manager.process)
        for _ in range(100):
            if self.manager.state == "running":
                break
            await asyncio.sleep(0.01)
        self.assertEqual(self.manager.state, "running")
        name = self.manager.log_name
        self.assertEqual(
            (await self.manager.stop(expected_mode="rtabmap"))["state"], "idle"
        )
        self.assertEqual(database.read_text(), "existing session")
        log = (self.data / "mode_logs" / name).read_text()
        self.assertIn("# Astro workstation mode: rtabmap", log)
        self.assertIn(str(database), log)
        self.assertIn("ASTRO_MODE_STOPPED", log)

    async def test_rtabmap_rejects_invalid_inputs_and_symlink_database(self):
        valid = {
            "mode": "rtabmap",
            "session": "lab",
            "camera_profile": "d455",
            "odometry_mode": "wheel",
        }
        for changes in (
            {"session": "../escape"},
            {"session": ""},
            {"session": "_lab"},
            {"camera_profile": "other"},
            {"odometry_mode": "invalid"},
            {"image_transport": "invalid"},
        ):
            with self.subTest(changes=changes), self.assertRaises(HTTPException):
                await self.manager.start({**valid, **changes}, self.settings)
        self.data.mkdir(parents=True)
        (self.data / "rtabmap").symlink_to(self.data)
        with self.assertRaises(HTTPException):
            await self.manager.start(valid, self.settings)
        self.assertFalse(self.commands)

    async def test_rtabmap_defaults_to_raw_for_existing_clients(self):
        status = await self.manager.start(
            {
                "mode": "rtabmap",
                "session": "lab",
                "camera_profile": "d455",
                "odometry_mode": "wheel",
            },
            self.settings,
        )
        self.assertEqual(status["snapshot"]["image_transport"], "raw")
        command = self.commands[-1]
        self.assertEqual(command[command.index("--image-transport") + 1], "raw")

    async def test_rtabmap_cannot_start_or_stop_while_mapping(self):
        await self.start_mapping()
        with self.assertRaises(HTTPException) as error:
            await self.manager.start(
                {
                    "mode": "rtabmap",
                    "session": "lab",
                    "camera_profile": "d455",
                    "odometry_mode": "wheel",
                },
                self.settings,
            )
        self.assertEqual(error.exception.status_code, 409)
        with self.assertRaises(HTTPException) as error:
            await self.manager.stop(expected_mode="rtabmap")
        self.assertEqual(error.exception.status_code, 409)
        self.assertEqual(self.manager.state, "running")

    async def test_validation_and_explicit_bench_confirmation(self):
        for name in ("../escape", "", ".hidden", "space name"):
            with self.subTest(name=name), self.assertRaises(HTTPException):
                await self.manager.save_map(name)
        for domain in (-1, 233, True, "10"):
            with self.subTest(domain=domain), self.assertRaises(HTTPException):
                await self.manager.start(
                    {"mode": "map"}, {**self.settings, "domain_id": domain}
                )
        with self.assertRaises(HTTPException) as error:
            await self.manager.start(
                {"mode": "navigate", "map": "lab", "bench_ack": False}, self.settings
            )
        self.assertEqual(error.exception.status_code, 400)
        self.assertFalse(self.commands)

    async def test_failed_map_is_not_listed_or_overwritten(self):
        await self.start_mapping()
        self.fail_map = True
        with self.assertRaises(HTTPException):
            await self.manager.save_map("failed")
        # A nonzero saver may have written both files; never present it as complete.
        self.assertTrue((self.maps / "failed").exists())
        self.assertEqual(modes.list_maps(), [])
        with self.assertRaises(HTTPException) as error:
            await self.manager.save_map("failed")
        self.assertEqual(error.exception.status_code, 409)

    async def test_navigate_requires_complete_saved_map(self):
        directory = self.maps / "lab"
        directory.mkdir(parents=True)
        (directory / "lab.yaml").write_text("image: lab.pgm")
        (directory / "lab.pgm").write_bytes(b"P5")
        (directory / ".complete").touch()
        await self.manager.start(
            {"mode": "navigate", "map": "lab", "bench_ack": True}, self.settings
        )
        self.assertIn(str(directory / "lab.yaml"), self.commands[-1])

    async def test_unexpected_launch_exit_is_reported_as_failure(self):
        self.fail_launch = True
        await self.manager.start({"mode": "map"}, self.settings)
        await self.manager.task
        self.assertEqual(self.manager.state, "failed")
        self.assertIn("launch failed", self.manager.log)
        self.assertIsNone(self.manager.process)

    async def test_output_failure_requests_shutdown_and_reports_failure(self):
        process = Mock()
        process.stdout.read = AsyncMock(side_effect=OSError("read failed"))
        process.wait = AsyncMock(return_value=1)
        self.manager.process = process
        self.manager.state = "running"
        await self.manager.watch(process)
        process.stdin.close.assert_called_once()
        self.assertEqual(self.manager.state, "failed")
        self.assertIn("read failed", self.manager.log)

    async def test_output_decoder_preserves_split_utf8(self):
        process = Mock()
        process.stdout.read = AsyncMock(side_effect=[b"\xe2", b"\x98\x83\n", b""])
        process.wait = AsyncMock(return_value=1)
        self.manager.process = process
        self.manager.state = "running"
        await self.manager.watch(process)
        self.assertIn("\N{SNOWMAN}", self.manager.log)

    async def test_log_write_failure_is_reported(self):
        log_file = Mock()
        log_file.write.side_effect = OSError("disk full")
        self.manager.log_file = log_file
        self.manager.append_output("mode output\n")
        self.assertIn("disk full", self.manager.warning)
        self.assertIn("mode output", self.manager.log)
        self.assertIsNone(self.manager.log_file)

    async def test_stop_warning_is_reported_even_after_process_stops(self):
        self.stop_warning = True
        await self.start_mapping()
        with self.assertRaises(HTTPException) as error:
            await self.manager.stop()
        self.assertEqual(error.exception.status_code, 503)
        self.assertEqual(self.manager.state, "idle")
        self.assertIn("zero-velocity", self.manager.status()["warning"])


class SupervisorTest(unittest.TestCase):
    def test_rtabmap_launch_passes_session_options_without_velocity_command(self):
        argv = [
            "mode_supervisor.py",
            "rtabmap",
            "robot_test",
            "waffle",
            "/tmp/lock",
            "--camera-profile",
            "d455",
            "--odometry-mode",
            "rgbd",
            "--image-transport",
            "compressed",
            "--database-path",
            "/tmp/waffle.db",
        ]
        with patch.object(sys, "argv", argv), patch.object(
            mode_supervisor, "supervise", return_value=0
        ) as supervise:
            self.assertEqual(mode_supervisor.main(), 0)
        command, _, stop = supervise.call_args.args
        self.assertEqual(
            command[:4], ["ros2", "launch", "astro_slam", "rtabmap_rgbd.launch.py"]
        )
        for argument in (
            "robot_namespace:=robot_test",
            "camera_profile:=d455",
            "odometry_mode:=rgbd",
            "image_transport:=compressed",
            "database_path:=/tmp/waffle.db",
        ):
            self.assertIn(argument, command)
        self.assertIsNone(stop)

    def test_navigation_stop_uses_snapshot_namespace_and_twist(self):
        argv = [
            "mode_supervisor.py",
            "navigate",
            "robot_test",
            "waffle",
            "/tmp/astro-test.lock",
            "/tmp/selected-map.yaml",
        ]
        with patch.object(sys, "argv", argv), patch.object(
            mode_supervisor, "supervise", return_value=0
        ) as supervise:
            self.assertEqual(mode_supervisor.main(), 0)
        launch, _, stop = supervise.call_args.args
        self.assertIn("map:=/tmp/selected-map.yaml", launch)
        self.assertIn("/robot_test/cmd_vel", stop)
        self.assertIn("geometry_msgs/msg/Twist", stop)
        self.assertIn("--max-wait-time-secs", stop)

    def test_tuning_is_forwarded_to_mapping_and_navigation_launches(self):
        parameters = mode_parameters.defaults("burger")
        parameters.update(linear_speed=0.04, map_resolution=0.025)
        for mode, extra, expected in (
            ("map", [], ("resolution:=0.025", "publish_period_sec:=1.0")),
            ("map_imu", [], ("resolution:=0.025", "publish_period_sec:=1.0")),
            (
                "navigate",
                ["/tmp/map.yaml"],
                ("linear_speed:=0.04", "progress_time:=10.0"),
            ),
        ):
            argv = ["mode_supervisor.py", mode, "robot1", "burger", "/tmp/lock"]
            argv.extend(extra + ["--parameters", json.dumps(parameters)])
            with self.subTest(mode=mode), patch.object(sys, "argv", argv), patch.object(
                mode_supervisor, "supervise", return_value=0
            ) as supervise:
                self.assertEqual(mode_supervisor.main(), 0)
                command = supervise.call_args.args[0]
                for item in expected:
                    self.assertIn(item, command)

    def test_pipe_close_stops_child_and_lock_excludes_other_owner(self):
        with tempfile.TemporaryDirectory() as temp:
            marker = Path(temp) / "stopped"
            lock = Path(temp) / "lock"
            child_code = (
                "import pathlib,signal,sys,time; p=pathlib.Path(sys.argv[1]); "
                "signal.signal(signal.SIGINT, lambda *_: (p.touch(), sys.exit(0))); "
                "print('CHILD_READY',flush=True); time.sleep(20)"
            )
            supervisor_code = (
                "import sys; from pathlib import Path; from mode_supervisor import supervise; "
                "sys.exit(supervise([sys.executable,'-u','-c',sys.argv[1],sys.argv[2]],Path(sys.argv[3])))"
            )
            command = [
                sys.executable,
                "-u",
                "-c",
                supervisor_code,
                child_code,
                str(marker),
                str(lock),
            ]
            process = subprocess.Popen(
                command,
                cwd=Path(__file__).parent,
                stdin=subprocess.PIPE,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
            )
            try:
                self.assertEqual(
                    process.stdout.readline().strip(), "ASTRO_MODE_STARTED"
                )
                self.assertEqual(process.stdout.readline().strip(), "CHILD_READY")
                second = subprocess.run(
                    command,
                    cwd=Path(__file__).parent,
                    input="",
                    text=True,
                    capture_output=True,
                    timeout=5,
                    check=False,
                )
                self.assertNotEqual(second.returncode, 0)
                self.assertIn("another console owns", second.stdout)
                process.stdin.close()
                self.assertEqual(process.wait(timeout=12), 0)
                self.assertTrue(marker.exists())
            finally:
                if process.poll() is None:
                    process.kill()
                    process.wait(timeout=5)
                process.stdout.close()
