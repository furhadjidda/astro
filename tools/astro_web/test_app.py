import asyncio
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import AsyncMock, patch

import app


class PathResolutionTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.repo = Path(self.temp.name)
        self.firmware = self.repo / "firmware" / "app"
        self.firmware.mkdir(parents=True)
        (self.firmware / "local.conf.example").write_text('CONFIG_TEST="value"\n')
        self.settings = {**app.DEFAULTS, "repo": ".", "fw_dir": "firmware/app"}
        self.root_patch = patch.object(app, "REPO_ROOT", self.repo)
        self.root_patch.start()
        self.addCleanup(self.root_patch.stop)
        self.load_patch = patch.object(app, "load", return_value=self.settings)
        self.load_patch.start()
        self.addCleanup(self.load_patch.stop)

    async def test_config_uses_checkout_for_read_and_write(self):
        result = app.get_conf()
        self.assertEqual(Path(result["path"]), self.firmware / "local.conf")
        self.assertEqual(result["items"][0]["value"], "value")
        process = SimpleNamespace(wait=AsyncMock(return_value=0))
        with patch.object(app.asyncio, "create_subprocess_exec", AsyncMock(return_value=process)):
            written = await app.put_conf({"items": result["items"]})
        self.assertEqual(Path(written["path"]), self.firmware / "local.conf")
        self.assertTrue((self.firmware / "local.conf").is_file())

    async def test_run_uses_checkout_instead_of_working_directory(self):
        with patch.object(app, "run_job", new_callable=AsyncMock) as run_job:
            await app.run("flash-usb")
            await asyncio.sleep(0)
        self.assertEqual(run_job.await_args.args[2], str(self.repo))
        app.jobs.clear()

    async def test_explicit_repository_and_firmware_overrides(self):
        settings = {"repo": str(self.repo / "other"), "fw_dir": "firmware/app"}
        self.assertEqual(app.firmware_path(settings), self.repo / "other/firmware/app")
        settings["fw_dir"] = str(self.firmware)
        self.assertEqual(app.firmware_path(settings), self.firmware)


if __name__ == "__main__":
    unittest.main()
