"""Workstation mapping and navigation process management."""

import asyncio
import codecs
import json
import os
import re
import uuid
from datetime import datetime, timezone
from pathlib import Path

import mode_parameters
from fastapi import HTTPException

ROOT = Path(__file__).resolve().parents[2]
DATA = (
    Path(os.environ.get("DISTROBOX_HOST_HOME") or Path.home())
    / ".local"
    / "share"
    / "astro"
)
MAPS = DATA / "maps"
NAME = re.compile(r"[A-Za-z0-9][A-Za-z0-9_-]{0,63}\Z")
BOX = re.compile(r"[A-Za-z0-9][A-Za-z0-9_.-]{0,63}\Z")
NAMESPACE = re.compile(r"[A-Za-z][A-Za-z0-9_]*\Z")
ANY_OWNER = object()
SETUP = (
    "source /opt/ros/jazzy/setup.bash && source ros2/install/setup.bash && "
    'export ROS_DOMAIN_ID="$1" RMW_IMPLEMENTATION=rmw_cyclonedds_cpp PATH="/usr/bin:$PATH" && '
    'shift && exec "$@"'
)


def distrobox_command(box, domain, *command):
    shell = [
        "bash",
        "-c",
        SETUP,
        "astro-mode",
        str(domain),
        *map(str, command),
    ]
    current_box = os.environ.get("CONTAINER_ID")
    if current_box and os.environ.get("DISTROBOX_HOST_HOME"):
        if box != current_box:
            raise HTTPException(
                400,
                f"console is inside Distrobox {current_box}; select it or run the console on the host",
            )
        return shell
    return ["distrobox", "enter", "--no-tty", "--name", box, "--", *shell]


def checked_name(value):
    if not isinstance(value, str) or not NAME.fullmatch(value):
        raise HTTPException(400, "map name must use 1-64 letters, digits, _ or -")
    return value


def map_yaml(name, require_complete=True):
    name = checked_name(name)
    directory = MAPS / name
    yaml_file = directory / f"{name}.yaml"
    image = directory / f"{name}.pgm"
    if (
        directory.is_symlink()
        or yaml_file.is_symlink()
        or image.is_symlink()
        or not yaml_file.is_file()
        or not image.is_file()
        or not yaml_file.stat().st_size
        or not image.stat().st_size
        or (require_complete and not (directory / ".complete").is_file())
        or (directory / ".complete").is_symlink()
    ):
        raise HTTPException(404, "complete saved map not found")
    return yaml_file


def list_maps():
    if not MAPS.exists():
        return []
    result = []
    for path in sorted(MAPS.iterdir()):
        if not NAME.fullmatch(path.name):
            continue
        try:
            map_yaml(path.name)
        except HTTPException as exc:
            if exc.status_code != 404:
                raise
        else:
            result.append(path.name)
    return result


class ModeManager:
    def __init__(self):
        self.lock = asyncio.Lock()
        self.process = None
        self.task = None
        self.state = "idle"
        self.mode = None
        self.snapshot = None
        self.owner = None
        self.starting_owner = None
        self.log = ""
        self.warning = ""
        self.stopped_marker = False
        self.log_file = None
        self.log_name = None

    def active(self):
        return self.process is not None or self.state in (
            "starting",
            "running",
            "stopping",
        )

    def owner_id(self):
        return self.owner["id"] if self.owner else None

    def owned_by(self, owner_id):
        """Whether this robot session has an active mode, or one being launched."""
        return self.starting_owner == owner_id or (
            self.active() and self.owner_id() == owner_id
        )

    def owner_label(self):
        return (
            f"robot {self.owner['name']}"
            if self.owner
            else "the active deployment profile"
        )

    def active_summary(self):
        if not self.active():
            return None
        return {"state": self.state, "mode": self.mode, "owner": self.owner}

    def status(self, owner_id=ANY_OWNER):
        """Report the mode; other owners see who holds the lock but not its output."""
        mine = owner_id is ANY_OWNER or self.owner_id() == owner_id
        return {
            "state": self.state if mine else "idle",
            "mode": self.mode if mine else None,
            "snapshot": self.snapshot if mine else None,
            "log": self.log if mine else "",
            "warning": self.warning if mine else "",
            "log_name": self.log_name if mine else None,
            "owner": self.owner if mine else None,
            "blocked_by": None if mine else self.active_summary(),
        }

    def require_owner(self, owner_id):
        if owner_id is not ANY_OWNER and self.owner_id() != owner_id:
            raise HTTPException(
                409, f"the active workstation mode belongs to {self.owner_label()}"
            )

    def append_output(self, text):
        self.log = (self.log + text)[-100000:]
        if self.log_file:
            try:
                self.log_file.write(text)
                self.log_file.flush()
            except OSError as exc:
                self.warning = f"mode log could not be saved completely: {exc}"
                self.log += f"\nWARNING: {self.warning}\n"
                try:
                    self.log_file.close()
                except OSError as close_exc:
                    self.log += f"WARNING: mode log close failed: {close_exc}\n"
                self.log_file = None

    def close_log(self):
        if self.log_file:
            try:
                self.log_file.close()
            except OSError as exc:
                self.warning = f"mode log could not be closed: {exc}"
                self.log += f"\nWARNING: {self.warning}\n"
            self.log_file = None

    async def save_parameters(self, model, values):
        async with self.lock:
            if self.active():
                raise HTTPException(
                    409, "stop the workstation mode before changing parameters"
                )
            return mode_parameters.save(DATA / "mode_parameters.json", model, values)

    async def watch(self, process):
        buffer = ""
        decoder = codecs.getincrementaldecoder("utf-8")(errors="replace")
        try:
            while chunk := await process.stdout.read(4096):
                text = decoder.decode(chunk)
                self.append_output(text)
                buffer += text
                lines = buffer.split("\n")
                buffer = lines.pop()[-4096:]
                for line in lines:
                    if (
                        line.strip() == "ASTRO_MODE_STARTED"
                        and self.state == "starting"
                    ):
                        self.state = "running"
                    if line.strip() == "ASTRO_MODE_STOPPED":
                        self.stopped_marker = True
                    if line.startswith("WARNING:"):
                        self.warning = (
                            f"{self.warning}; {line}" if self.warning else line
                        )
            self.append_output(decoder.decode(b"", final=True))
        except (OSError, ValueError) as exc:
            self.append_output(f"\nMode output failed: {exc}; requesting shutdown.\n")
            self.state = "stopping"
            process.stdin.close()
            try:
                await asyncio.wait_for(process.wait(), timeout=20)
            except asyncio.TimeoutError:
                self.append_output(
                    "Mode shutdown is still pending; inspect the robot.\n"
                )
                return
            self.state = "failed"
            self.process = None
            self.close_log()
            return
        rc = await process.wait()
        if self.state == "stopping" and rc == 0 and self.stopped_marker:
            self.state = "idle"
        else:
            self.state = "failed"
            self.append_output(f"\nMode process exited with status {rc}.\n")
        self.process = None
        self.close_log()

    async def start(self, body, settings, session=None):
        async with self.lock:
            if session is not None and session["closing"]:
                raise HTTPException(409, "this robot is disconnecting")
            if self.active():
                raise HTTPException(
                    409,
                    f"a workstation mode is already active for {self.owner_label()}",
                )
            owner = {"id": session["id"], "name": session["name"]} if session else None
            mode = body.get("mode")
            if mode not in ("map", "map_imu", "navigate", "rtabmap"):
                raise HTTPException(400, "invalid mode")
            namespace, model, domain = (
                settings.get("namespace"),
                settings.get("model"),
                settings.get("domain_id"),
            )
            if not isinstance(namespace, str) or not NAMESPACE.fullmatch(namespace):
                raise HTTPException(400, "invalid robot namespace")
            if model not in ("burger", "waffle"):
                raise HTTPException(400, "invalid robot model")
            if "parameters" in body and body.get("parameter_model") != model:
                raise HTTPException(409, "robot model changed; reload mode parameters")
            if type(domain) is not int or not 0 <= domain <= 232:
                raise HTTPException(
                    400, "ROS domain ID must be an integer from 0 to 232"
                )
            box = body.get("distrobox", "jazzy")
            if not isinstance(box, str) or not BOX.fullmatch(box):
                raise HTTPException(400, "invalid Distrobox name")
            selected_map = None
            rtabmap_options = None
            if mode == "navigate":
                if body.get("bench_ack") is not True:
                    raise HTTPException(400, "confirm wheels-lifted bench testing")
                selected_map = map_yaml(body.get("map"))
            if mode == "rtabmap":
                session = body.get("session")
                if not isinstance(session, str) or not NAME.fullmatch(session):
                    raise HTTPException(
                        400,
                        "session name must start with a letter or digit and use "
                        "at most 64 letters, digits, _ or -",
                    )
                camera = body.get("camera_profile")
                if camera not in ("oak", "d455"):
                    raise HTTPException(400, "invalid RTAB-Map camera profile")
                odometry = body.get("odometry_mode")
                if odometry not in ("wheel", "rgbd"):
                    raise HTTPException(400, "invalid RTAB-Map odometry mode")
                image_transport = body.get("image_transport", "raw")
                if image_transport not in ("raw", "compressed"):
                    raise HTTPException(400, "invalid RTAB-Map image transport")
                database_dir = DATA / "rtabmap" / namespace
                database_path = database_dir / f"{session}.db"
                if (
                    (DATA / "rtabmap").is_symlink()
                    or database_dir.is_symlink()
                    or database_path.is_symlink()
                ):
                    raise HTTPException(400, "RTAB-Map database path is a symlink")
                rtabmap_options = {
                    "session": session,
                    "camera_profile": camera,
                    "odometry_mode": odometry,
                    "image_transport": image_transport,
                    "database_path": str(database_path),
                }
            if not (ROOT / "ros2" / "install" / "setup.bash").is_file():
                raise HTTPException(
                    400, "build the Jazzy workspace before starting a mode"
                )
            parameters = None
            if mode != "rtabmap":
                parameters = (
                    mode_parameters.save(
                        DATA / "mode_parameters.json", model, body["parameters"]
                    )
                    if "parameters" in body
                    else mode_parameters.load(DATA / "mode_parameters.json", model)
                )
            snapshot = {
                "namespace": namespace,
                "model": model,
                "domain_id": domain,
                "distrobox": box,
                "map": selected_map.parent.name if selected_map else None,
                "parameters": parameters,
            }
            if rtabmap_options:
                snapshot.update(rtabmap_options)
            log_file = None
            try:
                DATA.mkdir(parents=True, exist_ok=True)
                log_dir = DATA / "mode_logs"
                log_dir.mkdir(mode=0o700, exist_ok=True)
                started = datetime.now(timezone.utc)
                log_name = (
                    f"{started.strftime('%Y%m%dT%H%M%S%fZ')}_{uuid.uuid4().hex}.log"
                )
                fd = os.open(
                    log_dir / log_name, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600
                )
                log_file = os.fdopen(fd, "w", encoding="utf-8")
                log_file.write(
                    f"# Astro workstation mode: {mode}\n"
                    f"# Started: {started.isoformat()}\n"
                    + (
                        f"# Target: {settings['user']}@{settings['host']}\n"
                        if owner
                        else ""
                    )
                    + f"# Configuration: {json.dumps(snapshot, sort_keys=True)}\n\n"
                )
                log_file.flush()
                arguments = [
                    "python3",
                    "-u",
                    "tools/astro_web/mode_supervisor.py",
                    mode,
                    namespace,
                    model,
                    DATA / "mode.lock",
                ]
                if selected_map:
                    arguments.append(selected_map)
                if rtabmap_options:
                    arguments.extend(
                        [
                            "--camera-profile",
                            camera,
                            "--odometry-mode",
                            odometry,
                            "--image-transport",
                            image_transport,
                            "--database-path",
                            database_path,
                        ]
                    )
                else:
                    arguments.extend(["--parameters", json.dumps(parameters)])
                self.starting_owner = owner["id"] if owner else None
                process = await asyncio.create_subprocess_exec(
                    *distrobox_command(box, domain, *arguments),
                    cwd=ROOT,
                    stdin=asyncio.subprocess.PIPE,
                    stdout=asyncio.subprocess.PIPE,
                    stderr=asyncio.subprocess.STDOUT,
                    start_new_session=True,
                )
            except (OSError, HTTPException) as exc:
                if log_file:
                    log_file.close()
                if isinstance(exc, HTTPException):
                    raise
                raise HTTPException(
                    500, f"could not start workstation mode: {exc}"
                ) from exc
            finally:
                self.starting_owner = None
            self.owner = owner
            self.state = "starting"
            self.mode = mode
            self.snapshot = snapshot
            self.log = ""
            self.warning = ""
            self.log_file = log_file
            self.log_name = log_name
            self.stopped_marker = False
            self.process = process
            self.task = asyncio.create_task(self.watch(process))
            return self.status()

    async def stop(self, expected_mode=None, owner_id=ANY_OWNER):
        async with self.lock:
            if self.process is None:
                return self.status(owner_id)
            self.require_owner(owner_id)
            if expected_mode is not None and self.mode != expected_mode:
                raise HTTPException(409, "a different workstation mode is active")
            self.state = "stopping"
            self.process.stdin.close()
            try:
                await asyncio.wait_for(asyncio.shield(self.task), timeout=20)
            except asyncio.TimeoutError as exc:
                raise HTTPException(
                    503, "mode shutdown is still pending; inspect the robot and retry"
                ) from exc
            if self.state != "idle":
                raise HTTPException(
                    500, "mode shutdown failed; inspect the mode output"
                )
            if self.warning:
                raise HTTPException(
                    503,
                    f"mode processes stopped, but {self.warning}. Check the robot before continuing.",
                )
            return self.status(owner_id)

    async def save_map(self, name, owner_id=ANY_OWNER):
        async with self.lock:
            name = checked_name(name)
            if self.active():
                self.require_owner(owner_id)
            if self.state != "running" or self.mode not in ("map", "map_imu"):
                raise HTTPException(409, "start mapping before saving a map")
            directory = MAPS / name
            try:
                MAPS.mkdir(parents=True, exist_ok=True)
                directory.mkdir()
            except FileExistsError as exc:
                raise HTTPException(
                    409, "map name already exists, including incomplete saves"
                ) from exc
            except OSError as exc:
                raise HTTPException(500, f"cannot create map directory: {exc}") from exc
            prefix = directory / name
            snapshot = self.snapshot
            command = [
                "timeout",
                "15s",
                "ros2",
                "run",
                "nav2_map_server",
                "map_saver_cli",
                "-t",
                f"/{snapshot['namespace']}/map",
                "-f",
                str(prefix),
                "--fmt",
                "pgm",
                "--ros-args",
                "-p",
                "map_subscribe_transient_local:=false",
                "-p",
                "save_map_timeout:=10.0",
            ]
            try:
                process = await asyncio.create_subprocess_exec(
                    *distrobox_command(
                        snapshot["distrobox"], snapshot["domain_id"], *command
                    ),
                    cwd=ROOT,
                    stdin=asyncio.subprocess.DEVNULL,
                    stdout=asyncio.subprocess.PIPE,
                    stderr=asyncio.subprocess.STDOUT,
                )
            except OSError as exc:
                raise HTTPException(
                    500,
                    f"map save failed; incomplete directory retained at {directory}: {exc}",
                ) from exc
            try:
                output, _ = await asyncio.wait_for(process.communicate(), timeout=20)
            except asyncio.TimeoutError as exc:
                if process.returncode is None:
                    try:
                        process.kill()
                    except ProcessLookupError:
                        pass
                try:
                    await asyncio.wait_for(process.wait(), timeout=3)
                except asyncio.TimeoutError as wait_error:
                    raise HTTPException(
                        503,
                        f"map saver client did not exit; incomplete directory retained at {directory}",
                    ) from wait_error
                raise HTTPException(
                    503,
                    f"map save timed out; incomplete directory retained at {directory}",
                ) from exc
            text = output.decode(errors="replace")
            self.append_output("\nMap save:\n" + text)
            if process.returncode:
                raise HTTPException(
                    500,
                    f"map save failed; incomplete directory retained at {directory}: {text[-8000:]}",
                )
            try:
                map_yaml(name, require_complete=False)
            except HTTPException as exc:
                raise HTTPException(
                    500, f"map saver did not create both files in {directory}"
                ) from exc
            try:
                (directory / ".complete").touch(exist_ok=False)
            except OSError as exc:
                raise HTTPException(
                    500, f"could not finalize map in {directory}: {exc}"
                ) from exc
            return {"name": name, "path": str(prefix.with_suffix(".yaml"))}
