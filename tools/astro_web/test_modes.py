import asyncio
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import AsyncMock, Mock, patch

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
                        "import sys; print('ASTRO_MODE_STARTED', flush=True); "
                        f"sys.stdin.read(); {warning}print('ASTRO_MODE_STOPPED', flush=True)"
                    )
                return await self.spawn(sys.executable, "-u", "-c", program, **kwargs)
            prefix = args[args.index("-f") + 1]
            program = (
                "import pathlib,sys; p=pathlib.Path(sys.argv[1]); "
                "p.with_suffix('.yaml').write_text('image: map.pgm'); "
                "p.with_suffix('.pgm').write_bytes(b'P5'); "
                "sys.exit(int(sys.argv[2]))"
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

    async def test_stop_warning_is_reported_even_after_process_stops(self):
        self.stop_warning = True
        await self.start_mapping()
        with self.assertRaises(HTTPException) as error:
            await self.manager.stop()
        self.assertEqual(error.exception.status_code, 503)
        self.assertEqual(self.manager.state, "idle")
        self.assertIn("zero-velocity", self.manager.status()["warning"])


class SupervisorTest(unittest.TestCase):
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
