"""Astro robot control UI backend.  Run: uvicorn app:app --host 127.0.0.1 --port 8000"""

import asyncio
import io
import ipaddress
import json
import logging
import os
import re
import shlex
import signal
import tempfile
import time
import uuid
from asyncio.subprocess import PIPE, STDOUT
from contextlib import asynccontextmanager
from datetime import datetime, timezone
from pathlib import Path
from types import MappingProxyType
from xml.etree import ElementTree

import mode_parameters
import modes
from fastapi import BackgroundTasks, FastAPI, HTTPException, Request
from fastapi.responses import FileResponse, JSONResponse, Response, StreamingResponse
from PIL import Image, UnidentifiedImageError

ROOT = Path(__file__).resolve().parent
REPO_ROOT = ROOT.parents[1]
CFG = ROOT / "settings.json"
PROFILES = ROOT / "profiles.json"
VERSION = ROOT / "VERSION"
LEGACY_SETTINGS = {"foxglove", "video_port"}
DEFAULTS = {
    "repo": ".",
    "fw_dir": "firmware/zephyr/astro_mcu_software",
    "host": "pi.local",
    "user": "ubuntu",
    "model": "waffle",
    "firmware_device": "/dev/rak_19001_esp32s3",
    "namespace": "robot_waffle_1",
    "flash": False,
    "remote_dir": "astro-robot",
    "lidar": "c1",
    "transport": "udp",
    "udp_port": 8888,
    "oak": False,
    "oak_mode": "rgb",
    "realsense": False,
    "realsense_mode": "rgb",
    "publish_odom_tf": True,
    "foxglove": False,
    "domain_id": 10,
    "video_port": 8080,
    "extra_make": "",
}
FIXED_SETTINGS = {
    key: DEFAULTS[key] for key in ("repo", "fw_dir", "remote_dir", "extra_make")
}
HOST_RE, USER_RE, TOPIC_RE, NAMESPACE_RE = (
    re.compile(p)
    for p in (
        r"^[\w][\w.\-]*$",
        r"^[\w][\w.\-]*$",
        r"^/[\w/]+$",
        r"^[A-Za-z][A-Za-z0-9_]*$",
    )
)
FIRMWARE_DEVICES = {"/dev/rak_19007_esp32s3", "/dev/rak_19001_esp32s3"}
workstation_modes = modes.ModeManager()
logger = logging.getLogger("uvicorn.error")


@asynccontextmanager
async def lifespan(_app):
    yield
    try:
        await workstation_modes.stop()
    finally:
        for error in await stop_all_viewers():
            logger.warning("Viewer cleanup: %s", error)


app = FastAPI(lifespan=lifespan)


@app.middleware("http")
async def protect_local_console(request: Request, call_next):
    try:
        local_client = (
            request.client is not None
            and ipaddress.ip_address(request.client.host).is_loopback
        )
    except ValueError:
        local_client = False
    if not local_client or request.url.hostname not in (
        "localhost",
        "127.0.0.1",
        "::1",
    ):
        return JSONResponse({"detail": "local console host required"}, status_code=403)
    if request.method not in ("GET", "HEAD", "OPTIONS"):
        origin = request.headers.get("origin")
        expected = f"{request.url.scheme}://{request.headers.get('host', '')}"
        if origin is not None and origin != expected:
            return JSONResponse({"detail": "invalid request origin"}, status_code=403)
        if request.headers.get("x-astro-request") != "1":
            return JSONResponse(
                {"detail": "missing console request header"}, status_code=403
            )
    return await call_next(request)


def repo_path(path: str) -> Path:
    value = Path(path)
    return value if value.is_absolute() else REPO_ROOT / value


def normalize_settings(settings: dict):
    ignored = [
        key
        for key, value in FIXED_SETTINGS.items()
        if key in settings and settings[key] != value
    ]
    normalized = {**DEFAULTS, **settings, **FIXED_SETTINGS}
    normalized.pop("_ignored_options", None)
    if ignored:
        normalized["_ignored_options"] = ignored
    return normalized


def reject_fixed_overrides(settings: dict):
    changed = [
        key
        for key, value in FIXED_SETTINGS.items()
        if key in settings and settings[key] != value
    ]
    if changed:
        raise HTTPException(
            400, f"these settings are fixed by the console: {', '.join(changed)}"
        )


def load():
    return normalize_settings(json.loads(CFG.read_text()) if CFG.exists() else {})


def configured_repo(settings: dict) -> Path:
    return repo_path(str(settings["repo"]))


def firmware_path(settings: dict) -> Path:
    value = Path(str(settings["fw_dir"]))
    if value.is_absolute():
        return value
    return configured_repo(settings) / value


def validate_flash_path(settings: dict):
    expected = configured_repo(settings) / DEFAULTS["fw_dir"]
    if firmware_path(settings).resolve() != expected.resolve():
        raise HTTPException(
            400,
            f"firmware flashing builds {expected}; set the firmware app path to that directory",
        )


@app.get("/api/settings")
def get_settings():
    return load()


@app.get("/api/version")
def console_version():
    try:
        version = VERSION.read_text().strip()
    except OSError as exc:
        raise HTTPException(500, "console version unavailable") from exc
    if not re.fullmatch(r"\d+\.\d+\.\d+", version):
        raise HTTPException(500, "invalid console version")
    return {"version": version}


def validate_firmware_selection(settings: dict):
    if settings["model"] not in ("burger", "waffle"):
        raise HTTPException(400, "robot model must be burger or waffle")
    if not isinstance(settings["realsense"], bool):
        raise HTTPException(400, "RealSense setting must be true or false")
    if settings["realsense_mode"] not in ("rgb", "rgbd"):
        raise HTTPException(400, "RealSense mode must be rgb or rgbd")
    if not isinstance(settings["publish_odom_tf"], bool):
        raise HTTPException(400, "odometry TF setting must be true or false")


def validate_settings(s: dict):
    validate_firmware_selection(s)
    if (
        not HOST_RE.match(str(s["host"]))
        or not USER_RE.match(str(s["user"]))
        or not NAMESPACE_RE.match(str(s["namespace"]))
    ):
        raise HTTPException(400, "invalid host, user, or namespace")
    if (
        not isinstance(s["firmware_device"], str)
        or s["firmware_device"] not in FIRMWARE_DEVICES
    ):
        raise HTTPException(400, "invalid firmware device")


@app.put("/api/settings")
def put_settings(body: dict):
    reject_fixed_overrides(body)
    s = normalize_settings(
        {**load(), **{k: v for k, v in body.items() if k in DEFAULTS}}
    )
    validate_settings(s)
    CFG.write_text(json.dumps(s, indent=2))
    return s


def read_profiles():
    return json.loads(PROFILES.read_text()) if PROFILES.exists() else []


def write_profiles(profiles):
    fd = os.open(PROFILES, os.O_WRONLY | os.O_CREAT, 0o600)
    with os.fdopen(fd, "w") as profile_file:
        os.fchmod(profile_file.fileno(), 0o600)
        os.ftruncate(profile_file.fileno(), 0)
        profile_file.write(json.dumps(profiles, indent=2))


@app.get("/api/profiles")
def get_profiles():
    profiles = read_profiles()
    for profile in profiles:
        profile["settings"] = normalize_settings(profile["settings"])
    return profiles


@app.post("/api/profiles")
def save_profile(body: dict):
    name = body.get("name")
    settings = body.get("settings")
    if not isinstance(name, str) or not name.strip() or len(name.strip()) > 100:
        raise HTTPException(400, "profile name must be between 1 and 100 characters")
    if (
        not isinstance(settings, dict)
        or not (DEFAULTS.keys() - LEGACY_SETTINGS - FIXED_SETTINGS.keys())
        <= settings.keys()
    ):
        raise HTTPException(400, "profile must include all deployment settings")
    if not isinstance(body.get("overwrite", False), bool):
        raise HTTPException(400, "overwrite must be true or false")
    name = name.strip()
    reject_fixed_overrides(settings)
    settings = normalize_settings({k: settings[k] for k in DEFAULTS if k in settings})
    validate_settings(settings)
    firmware = body.get("firmware")
    if firmware is not None:
        render_conf(firmware)
    profiles = read_profiles()
    existing = next(
        (
            p
            for p in profiles
            if p["name"] == name
            and p["settings"].get("model", DEFAULTS["model"]) == settings["model"]
            and p["settings"].get("namespace", DEFAULTS["namespace"])
            == settings["namespace"]
        ),
        None,
    )
    if existing and not body.get("overwrite", False):
        raise HTTPException(
            409, "a profile with this name, model, and namespace already exists"
        )
    if existing:
        for key in LEGACY_SETTINGS:
            if key in existing["settings"]:
                settings[key] = existing["settings"][key]
        existing["settings"] = settings
        profile = existing
    else:
        profile = {"id": str(uuid.uuid4()), "name": name, "settings": settings}
        profiles.append(profile)
    if firmware is not None:
        profile["firmware"] = firmware
    write_profiles(profiles)
    return profile


@app.delete("/api/profiles/{profile_id}")
def delete_profile(profile_id: str):
    profiles = read_profiles()
    profile_index = next(
        (
            index
            for index, profile in enumerate(profiles)
            if profile["id"] == profile_id
        ),
        None,
    )
    if profile_index is None:
        raise HTTPException(404, "profile not found")
    del profiles[profile_index]
    write_profiles(profiles)
    return {"deleted": True}


# ---------------------------------------------------------------- SSH helpers
async def ssh(cmd, timeout=20, ok_codes=(0,), settings=None):
    s = load() if settings is None else settings
    p = await asyncio.create_subprocess_exec(
        "ssh",
        "-o",
        "BatchMode=yes",
        "-o",
        "ConnectTimeout=5",
        f"{s['user']}@{s['host']}",
        cmd,
        stdout=PIPE,
        stderr=PIPE,
    )
    try:
        o, e = await asyncio.wait_for(p.communicate(), timeout)
    except asyncio.TimeoutError:
        p.kill()
        await p.wait()
        raise HTTPException(504, "ssh timeout")
    if p.returncode not in ok_codes:
        raise HTTPException(
            502, (e.decode() or o.decode()).strip()[-400:] or f"ssh exit {p.returncode}"
        )
    return o.decode()


ROBOT_TARGET_FIELDS = (
    "host",
    "user",
    "model",
    "namespace",
    "domain_id",
    "firmware_device",
)
PI_SERIAL_COMMAND = (
    "cat /sys/firmware/devicetree/base/serial-number 2>/dev/null || true"
)
robot_sessions = {}
connecting_hosts = set()
# One entry per open console page. Browsers allow only about six connections per
# host, so a page receives every viewer's output through a single stream.
pages = {}
release_tasks = set()


def host_key(host):
    return host.lower().rstrip(".")


def robot_session(session_id):
    session = robot_sessions.get(session_id)
    if session is None:
        raise HTTPException(404, "robot session not found; connect to the robot again")
    if session["closing"]:
        raise HTTPException(409, "this robot is disconnecting")
    return session


def robot_session_info(session):
    mode = (
        workstation_modes.active_summary()
        if workstation_modes.owned_by(session["id"])
        else None
    )
    return {
        "id": session["id"],
        "name": session["name"],
        "client_id": session["client_id"],
        "mode": {"state": mode["state"], "mode": mode["mode"]} if mode else None,
        "settings": {key: session["settings"][key] for key in ROBOT_TARGET_FIELDS},
    }


def require_page(client_id):
    if not isinstance(client_id, str) or client_id not in pages:
        raise HTTPException(409, "console page connection closed; reload the page")
    return pages[client_id]


def robot_target(body):
    """Validate a saved or manual target without touching the active settings."""
    profile_id = body.get("profile_id")
    if profile_id is not None:
        profile = next((p for p in read_profiles() if p["id"] == profile_id), None)
        if profile is None:
            raise HTTPException(404, "profile not found")
        name = profile["name"]
        settings = normalize_settings(profile["settings"])
    else:
        name = body.get("name")
        target = body.get("settings")
        if (
            not isinstance(target, dict)
            or not set(ROBOT_TARGET_FIELDS) <= target.keys()
        ):
            raise HTTPException(400, "all robot target fields are required")
        settings = normalize_settings({key: target[key] for key in ROBOT_TARGET_FIELDS})
    if (
        not isinstance(name, str)
        or not name.strip()
        or len(name.strip()) > 100
        or not name.strip().isprintable()
    ):
        raise HTTPException(
            400, "robot name must be between 1 and 100 printable characters"
        )
    if any(not isinstance(settings[key], str) for key in ("host", "user", "namespace")):
        raise HTTPException(400, "host, user, and namespace must be strings")
    validate_settings(settings)
    if not all(
        pattern.fullmatch(settings[key])
        for key, pattern in (
            ("host", HOST_RE),
            ("user", USER_RE),
            ("namespace", NAMESPACE_RE),
        )
    ):
        raise HTTPException(400, "invalid host, user, or namespace")
    if type(settings["domain_id"]) is not int or not 0 <= settings["domain_id"] <= 232:
        raise HTTPException(400, "ROS domain ID must be an integer from 0 to 232")
    return name.strip(), MappingProxyType(
        {key: settings[key] for key in (*ROBOT_TARGET_FIELDS, "remote_dir")}
    )


@app.get("/api/robots")
async def connected_robots():
    return [
        robot_session_info(session)
        for session in robot_sessions.values()
        if not session["closing"]
    ]


@app.post("/api/robots")
async def connect_robot(body: dict):
    client_id = body.get("client_id")
    if client_id is not None:
        require_page(client_id)
    name, settings = robot_target(body)
    host = host_key(settings["host"])
    if host in connecting_hosts:
        raise HTTPException(409, "a connection to this host is already in progress")
    for session in robot_sessions.values():
        if host_key(session["settings"]["host"]) == host:
            raise HTTPException(
                409,
                f"{session['name']} is still disconnecting from this host; retry shortly"
                if session["closing"]
                else f"{session['name']} already has a session for this host",
            )
    connecting_hosts.add(host)
    try:
        output = await ssh(PI_SERIAL_COMMAND, timeout=10, settings=settings)
        pi_serial = output.strip("\0 \r\n") or None
        for session in robot_sessions.values():
            if pi_serial and session["pi_serial"] == pi_serial:
                raise HTTPException(
                    409,
                    f"this is the same Raspberry Pi as {session['name']} "
                    f"({session['settings']['host']})",
                )
        if client_id is not None:
            require_page(client_id)
        session = {
            "id": uuid.uuid4().hex,
            "name": name,
            "settings": settings,
            "pi_serial": pi_serial,
            "client_id": client_id,
            "closing": False,
            "viewers": {},
            "diagnostics": set(),
        }
        robot_sessions[session["id"]] = session
        return robot_session_info(session)
    finally:
        connecting_hosts.discard(host)


@app.post("/api/robots/{session_id}/attach")
async def attach_robot(session_id: str, body: dict):
    session = robot_session(session_id)
    client_id = body.get("client_id")
    require_page(client_id)
    session["client_id"] = client_id
    errors = await stop_viewers(session["viewers"])
    return {**robot_session_info(session), "cleanup_errors": errors}


async def close_robot_session(session):
    session["closing"] = True
    try:
        for process in list(session["diagnostics"]):
            if process.returncode is None:
                process.kill()
        return await stop_viewers(session["viewers"])
    finally:
        robot_sessions.pop(session["id"], None)


@app.delete("/api/robots/{session_id}")
async def disconnect_robot(session_id: str):
    session = robot_session(session_id)
    if workstation_modes.owned_by(session_id):
        raise HTTPException(
            409, "stop this robot's workstation mode before disconnecting"
        )
    return {"ok": True, "cleanup_errors": await close_robot_session(session)}


async def release_page(client_id):
    """Release a closed page's robots, keeping any that own a workstation mode."""

    async def release(session):
        if workstation_modes.owned_by(session["id"]):
            session["client_id"] = None
            return await stop_viewers(session["viewers"])
        return await close_robot_session(session)

    results = await asyncio.gather(
        *(
            release(session)
            for session in list(robot_sessions.values())
            if session["client_id"] == client_id and not session["closing"]
        )
    )
    for error in (error for errors in results for error in errors):
        logger.warning("Viewer cleanup after console page closed: %s", error)


def close_pages():
    """End the page streams, which would otherwise hold up server shutdown."""
    for page in pages.values():
        page["closed"] = True
        page["wake"].set()


@app.get("/api/robots/events")
async def robot_events():
    client_id = uuid.uuid4().hex
    page = {"wake": asyncio.Event(), "viewers": [], "closed": False}

    async def events():
        pages[client_id] = page
        try:
            yield json.dumps({"type": "ready", "client_id": client_id}) + "\n"
            while not page["closed"]:
                page["wake"].clear()
                for viewer in list(page["viewers"]):
                    while not viewer["queue"].empty():
                        event = viewer["queue"].get_nowait()
                        if event["type"] == "end":
                            page["viewers"].remove(viewer)
                        yield (
                            json.dumps(
                                {
                                    "robot": viewer["robot"],
                                    "viewer": viewer["kind"],
                                    **event,
                                }
                            )
                            + "\n"
                        )
                try:
                    await asyncio.wait_for(page["wake"].wait(), 5)
                except asyncio.TimeoutError:
                    yield json.dumps({"type": "ping"}) + "\n"
        finally:
            pages.pop(client_id, None)
            task = asyncio.get_running_loop().create_task(release_page(client_id))
            release_tasks.add(task)
            task.add_done_callback(release_tasks.discard)

    return StreamingResponse(
        events(),
        media_type="application/x-ndjson",
        headers={"Cache-Control": "no-cache", "X-Accel-Buffering": "no"},
    )


def in_ros(cmd, detach=False):
    s = load()
    pre = "source /opt/ros/humble/setup.bash; source /ws/install/setup.bash; "
    return (
        f"docker compose -p astro -f ~/{s['remote_dir']}/docker-compose.yml exec "
        f"{'-d' if detach else '-T'} ros bash -c {shlex.quote(pre + cmd)}"
    )


def in_running_ros(cmd, settings=None):
    s = load() if settings is None else settings
    compose_file = shlex.quote(f"{s['remote_dir']}/docker-compose.yml")
    return (
        f'docker compose -p astro -f "$HOME"/{compose_file} exec -T ros '
        f"bash -c {shlex.quote(cmd)}"
    )


async def robot_ssh(cmd, settings, timeout=20):
    if settings is None:
        return await ssh(cmd, timeout)
    return await ssh(cmd, timeout, settings=settings)


async def version_query(cmd, firmware=False, settings=None):
    try:
        out = await robot_ssh(in_running_ros(cmd, settings), settings, 20)
    except HTTPException as exc:
        return {"version": None, "detail": str(exc.detail)}
    if firmware:
        try:
            result = json.loads(out)
        except json.JSONDecodeError:
            return {"version": None, "detail": "Invalid firmware version response"}
        if not isinstance(result, dict):
            return {"version": None, "detail": "Invalid firmware version response"}
        version = result.get("version")
        if version is None:
            return {
                "version": None,
                "detail": str(result.get("detail") or "Firmware version unavailable"),
            }
    else:
        version = out.strip()
        if version == "overlay":
            return {
                "version": None,
                "detail": "Development overlay active; full software version unknown",
            }
    if not isinstance(version, str) or not re.fullmatch(
        r"[0-9]+\.[0-9]+\.[0-9]+", version
    ):
        return {"version": None, "detail": "Invalid software version"}
    return {"version": version, "detail": None}


async def model_query(settings=None):
    try:
        out = await robot_ssh(
            in_running_ros('printf "%s\\n" "${ASTRO_ROBOT_MODEL-}"', settings),
            settings,
            20,
        )
    except HTTPException as exc:
        return {"value": None, "detail": str(exc.detail)}
    model = out.strip()
    if not model:
        return {
            "value": None,
            "detail": "Robot model is not set in the running container",
        }
    if model not in ("burger", "waffle"):
        return {
            "value": None,
            "detail": "Unsupported robot model in the running container",
        }
    return {"value": model, "detail": None}


@app.get("/api/robot/versions")
async def versions():
    return await robot_versions()


async def robot_versions(settings=None):
    pi, rak, model = await asyncio.gather(
        version_query(
            "if [ -d /opt/astro-overlay ]; then echo overlay; "
            "else cat /usr/local/share/astro/software-version; fi",
            settings=settings,
        ),
        version_query(
            "source /opt/ros/jazzy/setup.bash && source /ws/install/setup.bash && "
            "python3 /usr/local/lib/astro/read_firmware_version.py",
            firmware=True,
            settings=settings,
        ),
        model_query(settings),
    )
    return {"pi": pi, "rak": rak, "model": model}


# ---------------------------------------------------------------- robot health
@app.get("/api/robot/status")
async def status():
    return await robot_status()


async def robot_status(settings=None):
    out = await robot_ssh(
        "cat /proc/loadavg; nproc; df -B1 / | tail -1; free -b | sed -n 2p; "
        "cat /sys/class/thermal/thermal_zone0/temp 2>/dev/null; uptime -p",
        settings,
    )
    lines = out.strip().split("\n")
    load_ = [float(x) for x in lines[0].split()[:3]]
    cores = int(lines[1])
    d = lines[2].split()
    m = lines[3].split()
    return {
        "load": load_,
        "cores": cores,
        "cpu_pct": min(100, round(load_[0] / cores * 100)),
        "disk": {"total": int(d[1]), "used": int(d[2]), "free": int(d[3]), "pct": d[4]},
        "mem": {"total": int(m[1]), "used": int(m[2])},
        "temp_c": int(lines[4]) / 1000
        if len(lines) > 5 and lines[4].isdigit()
        else None,
        "uptime": lines[-1],
    }


@app.post("/api/robot/{action}")
async def power(action: str):
    if action not in ("reboot", "shutdown"):
        raise HTTPException(404)
    await ssh(
        "sudo -n "
        + ("systemctl reboot" if action == "reboot" else "systemctl poweroff"),
        ok_codes=(0, 255),
    )  # 255: connection dropped as the Pi goes down
    return {"ok": True}


# ---------------------------------------------------------------- ROS 2
@app.get("/api/ros/diagnostics")
async def diagnostics():
    reader = (ROOT / "ros_diagnostics_snapshot.py").read_text()
    command = (
        "source /opt/ros/jazzy/setup.bash && source /ws/install/setup.bash && "
        f"python3 -c {shlex.quote(reader)}"
    )
    output = await ssh(in_running_ros(command), 20)
    try:
        result = json.loads(output)
    except json.JSONDecodeError as exc:
        raise HTTPException(502, "Invalid diagnostics response from robot") from exc
    if not isinstance(result, list):
        raise HTTPException(502, "Invalid diagnostics response from robot")
    return result


@app.get("/api/ros/diagnostics/stream")
async def diagnostics_stream():
    return robot_diagnostics_stream(load())


def robot_diagnostics_stream(settings, processes=None):
    reader = (ROOT / "ros_diagnostics_snapshot.py").read_text()
    command = (
        "source /opt/ros/jazzy/setup.bash && source /ws/install/setup.bash && "
        f"python3 -c {shlex.quote(reader)} --stream"
    )

    async def events():
        target = f"{settings['user']}@{settings['host']}"
        yield f"event: target\ndata: {json.dumps(target)}\n\n"
        process = await asyncio.create_subprocess_exec(
            "ssh",
            "-o",
            "BatchMode=yes",
            "-o",
            "ConnectTimeout=5",
            f"{settings['user']}@{settings['host']}",
            in_running_ros(command, settings),
            stdout=PIPE,
            stderr=PIPE,
        )
        if processes is not None:
            processes.add(process)
        try:
            while line := await process.stdout.readline():
                payload = line.decode().strip()
                if payload:
                    yield f"data: {payload}\n\n"
        finally:
            if processes is not None:
                processes.discard(process)
            if process.returncode is None:
                process.kill()
            await process.wait()

    return StreamingResponse(
        events(),
        media_type="text/event-stream",
        headers={"Cache-Control": "no-cache", "X-Accel-Buffering": "no"},
    )


@app.get("/api/robots/{session_id}/versions")
async def connected_robot_versions(session_id: str):
    return await robot_versions(robot_session(session_id)["settings"])


@app.get("/api/robots/{session_id}/status")
async def connected_robot_status(session_id: str):
    return await robot_status(robot_session(session_id)["settings"])


@app.get("/api/robots/{session_id}/diagnostics/stream")
async def connected_robot_diagnostics(session_id: str):
    session = robot_session(session_id)
    return robot_diagnostics_stream(session["settings"], session["diagnostics"])


# -------------------------------------------------------------- serial monitor
SERIAL_BAUDS = {9600, 19200, 38400, 57600, 115200, 230400}
SERIAL_DEVICE_RE = re.compile(r"^/dev/(?:[A-Za-z0-9_.-]+/)*[A-Za-z0-9_.-]+$")
SERIAL_LOG_DIR = ROOT / "serial_logs"
CONTAINER_LOG_DIR = ROOT / "ros_logs"
SERIAL_LOG_RE = re.compile(r"^\d{8}T\d{12}Z_[0-9a-f]{32}\.log$")
profile_viewers = {}  # viewers started by the unscoped, active-profile API


def create_monitor_log(settings, device, baud, container=False):
    directory = CONTAINER_LOG_DIR if container else SERIAL_LOG_DIR
    directory.mkdir(mode=0o700, exist_ok=True)
    started = datetime.now(timezone.utc)
    name = f"{started.strftime('%Y%m%dT%H%M%S%fZ')}_{uuid.uuid4().hex}.log"
    fd = os.open(directory / name, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
    log = os.fdopen(fd, "w", encoding="utf-8")
    try:
        source = (
            f"# Compose project: astro; service: ros; directory: {settings['remote_dir']}"
            if container
            else f"# Device: {device}; baud: {baud}"
        )
        label = "ROS container" if container else "serial"
        log.write(
            f"# Astro {label} log: {started.isoformat()}\n"
            f"# Target: {settings['user']}@{settings['host']}\n"
            f"{source}\n\n"
        )
        log.flush()
    except OSError:
        log.close()
        raise
    return name, log


@app.get("/api/serial/logs")
def serial_logs():
    return list_monitor_logs(SERIAL_LOG_DIR)


@app.get("/api/container/logs")
def container_logs():
    return list_monitor_logs(CONTAINER_LOG_DIR)


def monitor_log_target(path):
    with path.open(encoding="utf-8", errors="replace") as file:
        for _ in range(4):
            line = file.readline(1024)
            if line.startswith("# Target: "):
                return line.removeprefix("# Target: ").strip()
    return None


def list_monitor_logs(directory):
    try:
        if not directory.exists():
            return []
        logs = []
        for path in sorted(directory.iterdir(), reverse=True):
            if (
                SERIAL_LOG_RE.fullmatch(path.name)
                and not path.is_symlink()
                and path.is_file()
            ):
                entry = {"name": path.name, "bytes": path.stat().st_size}
                if target := monitor_log_target(path):
                    entry["target"] = target
                logs.append(entry)
                if len(logs) == 100:
                    break
        return logs
    except OSError as exc:
        raise HTTPException(500, f"Could not list saved logs: {exc}") from exc


@app.get("/api/serial/logs/{name}")
def serial_log_download(name: str):
    return monitor_log_download(SERIAL_LOG_DIR, name)


@app.get("/api/container/logs/{name}")
def container_log_download(name: str):
    return monitor_log_download(CONTAINER_LOG_DIR, name)


def monitor_log_download(directory, name):
    if not SERIAL_LOG_RE.fullmatch(name):
        raise HTTPException(404, "Log not found")
    path = directory / name
    try:
        if path.is_symlink() or not path.is_file():
            raise HTTPException(404, "Log not found")
    except OSError as exc:
        raise HTTPException(500, f"Could not read saved log: {exc}") from exc
    return FileResponse(path, media_type="text/plain", filename=name)


def monitor_event(session, kind, value):
    event = {"type": kind, "value": value}
    try:
        session["queue"].put_nowait(event)
    except asyncio.QueueFull:
        while not session["queue"].empty():
            session["queue"].get_nowait()
        session["queue"].put_nowait(
            {"type": "error", "value": "Log output exceeded the browser buffer"}
        )
        if kind == "end":
            session["queue"].put_nowait(event)
        session["stop"].set()
    if session["page"] is not None:
        session["page"]["wake"].set()


async def monitor_heartbeat(process):
    while True:
        process.stdin.write(b".")
        await process.stdin.drain()
        await asyncio.sleep(1)


async def run_log_monitor(session, settings, device, baud):
    container = session["kind"] == "container"
    label = "ROS logs" if container else "Serial monitor"
    process = None
    heartbeat = None
    reader = None
    stopped = None
    log = None
    try:
        try:
            await asyncio.wait_for(session["attached"].wait(), 5)
        except asyncio.TimeoutError:
            monitor_event(session, "error", f"{label} stream was not attached")
            return
        if session["stop"].is_set():
            return
        name, log = create_monitor_log(settings, device, baud, container=container)
        monitor_event(session, "log", name)
        if container:
            script = (ROOT / "container_log_reader.py").read_text()
            command = f"python3 -u -c {shlex.quote(script)} {shlex.quote(settings['remote_dir'])}"
        else:
            script = (ROOT / "serial_reader.py").read_text()
            command = (
                f"python3 -u -c {shlex.quote(script)} {shlex.quote(device)} {baud}"
            )
        process = await asyncio.create_subprocess_exec(
            "ssh",
            "-T",
            "-o",
            "BatchMode=yes",
            "-o",
            "ConnectTimeout=5",
            "-o",
            "ServerAliveInterval=5",
            "-o",
            "ServerAliveCountMax=2",
            f"{settings['user']}@{settings['host']}",
            command,
            stdin=PIPE,
            stdout=PIPE,
            stderr=STDOUT,
        )
        heartbeat = asyncio.create_task(monitor_heartbeat(process))
        stopped = asyncio.create_task(session["stop"].wait())
        while not session["stop"].is_set():
            reader = asyncio.create_task(process.stdout.readline())
            done, _ = await asyncio.wait(
                (reader, stopped, heartbeat), return_when=asyncio.FIRST_COMPLETED
            )
            if stopped in done:
                break
            if heartbeat in done:
                heartbeat.result()
            line = reader.result()
            reader = None
            if not line:
                if not session["stop"].is_set():
                    monitor_event(session, "error", f"{label} connection closed")
                break
            try:
                message = json.loads(line)
                if (
                    not isinstance(message, dict)
                    or message.get("type") not in ("status", "data", "error")
                    or not isinstance(message.get("value"), str)
                ):
                    raise ValueError("invalid serial response")
            except (ValueError, UnicodeDecodeError):
                monitor_event(session, "error", line.decode(errors="replace").strip())
                break
            value = message["value"]
            if message["type"] == "data":
                log.write(value)
                log.flush()
            if message["type"] == "status":
                value = f"{settings['user']}@{settings['host']}: {value}"
            monitor_event(session, message["type"], value)
            if message["type"] == "error":
                break
    except (OSError, ValueError) as exc:
        monitor_event(session, "error", f"{label} failed: {exc}")
    finally:
        for task in (reader, stopped, heartbeat):
            if task is not None:
                task.cancel()
        await asyncio.gather(
            *(task for task in (reader, stopped, heartbeat) if task is not None),
            return_exceptions=True,
        )
        if process is not None:
            process.stdin.close()
            try:
                await asyncio.wait_for(process.wait(), 4)
            except asyncio.TimeoutError:
                if process.returncode is None:
                    process.kill()
                await process.wait()
                session["cleanup_error"] = (
                    "SSH did not close cleanly; remote cleanup may be delayed"
                )
                monitor_event(session, "error", session["cleanup_error"])
            if session["stop"].is_set() and process.returncode not in (0, None):
                if "cleanup_error" not in session:
                    session["cleanup_error"] = (
                        f"{label} reader exited with code {process.returncode}; "
                        "remote cleanup could not be confirmed"
                    )
                    monitor_event(session, "error", session["cleanup_error"])
        if log is not None:
            try:
                log.close()
            except OSError as exc:
                monitor_event(session, "error", f"Could not close saved log: {exc}")
        monitor_event(session, "end", f"{label} stopped")
        if session["viewers"].get(session["kind"]) is session:
            del session["viewers"][session["kind"]]


async def stop_serial_session():
    await stop_monitor_session(profile_viewers.get("serial"))


async def stop_container_session():
    await stop_monitor_session(profile_viewers.get("container"))


async def stop_viewers(*groups):
    """Stop every viewer in the groups and return cleanup problems."""
    results = await asyncio.gather(
        *(
            stop_monitor_session(viewer)
            for group in groups
            for viewer in group.values()
        ),
        return_exceptions=True,
    )
    return [
        str(getattr(result, "detail", result))
        for result in results
        if isinstance(result, BaseException)
    ]


async def stop_all_viewers():
    return await stop_viewers(
        profile_viewers, *(session["viewers"] for session in robot_sessions.values())
    )


async def stop_monitor_session(session):
    if session is not None:
        session["stop"].set()
        await asyncio.shield(session["task"])
        if session.get("cleanup_error"):
            raise HTTPException(502, session["cleanup_error"])


def validate_serial_request(body):
    device, baud = body.get("device"), body.get("baud")
    if (
        not isinstance(device, str)
        or not SERIAL_DEVICE_RE.fullmatch(device)
        or any(part in (".", "..") for part in device.split("/"))
        or len(device) > 255
    ):
        raise HTTPException(400, "Invalid serial device path")
    if not isinstance(baud, int) or isinstance(baud, bool) or baud not in SERIAL_BAUDS:
        raise HTTPException(400, "Unsupported serial baud rate")
    return device, baud


@app.post("/api/serial/stream")
async def serial_stream(body: dict):
    device, baud = validate_serial_request(body)
    settings = load()
    validate_settings(settings)
    return viewer_response(
        start_viewer(profile_viewers, "serial", settings, device, baud)
    )


@app.post("/api/container/stream")
async def container_stream():
    settings = load()
    validate_settings(settings)
    return viewer_response(start_viewer(profile_viewers, "container", settings))


def start_viewer(
    viewers, kind, settings, device=None, baud=None, robot=None, page=None
):
    if kind in viewers:
        label = "serial" if kind == "serial" else "ROS log"
        raise HTTPException(409, f"A {label} monitor is already running")
    port = (host_key(settings["host"]), device) if kind == "serial" else None
    if port and any(
        group["serial"]["port"] == port
        for group in (
            profile_viewers,
            *(session["viewers"] for session in robot_sessions.values()),
        )
        if "serial" in group
    ):
        raise HTTPException(
            409, f"Another console viewer is already using {device} on this host"
        )
    session = {
        "stop": asyncio.Event(),
        "attached": asyncio.Event(),
        "queue": asyncio.Queue(maxsize=256),
        "kind": kind,
        "port": port,
        "robot": robot,
        "page": page,
        "viewers": viewers,
    }
    viewers[kind] = session
    if page is not None:
        page["viewers"].append(session)
        session["attached"].set()
    monitor_event(
        session, "status", f"Connecting to {settings['user']}@{settings['host']}..."
    )
    session["task"] = asyncio.create_task(
        run_log_monitor(session, settings, device, baud)
    )
    return session


def viewer_response(session):
    async def events():
        session["attached"].set()
        try:
            while True:
                event = await session["queue"].get()
                yield json.dumps(event) + "\n"
                if event["type"] == "end":
                    break
        finally:
            session["stop"].set()

    return StreamingResponse(
        events(),
        media_type="application/x-ndjson",
        headers={"Cache-Control": "no-cache", "X-Accel-Buffering": "no"},
    )


def start_robot_viewer(session_id, kind, device=None, baud=None):
    session = robot_session(session_id)
    start_viewer(
        session["viewers"],
        kind,
        session["settings"],
        device,
        baud,
        robot=session_id,
        page=require_page(session["client_id"]),
    )
    return {"ok": True}


@app.post("/api/robots/{session_id}/serial/start")
async def start_robot_serial(session_id: str, body: dict):
    return start_robot_viewer(session_id, "serial", *validate_serial_request(body))


@app.post("/api/robots/{session_id}/container/start")
async def start_robot_container(session_id: str):
    return start_robot_viewer(session_id, "container")


@app.post("/api/robots/{session_id}/serial/stop")
async def stop_robot_serial(session_id: str):
    await stop_monitor_session(robot_session(session_id)["viewers"].get("serial"))
    return {"ok": True}


@app.post("/api/robots/{session_id}/container/stop")
async def stop_robot_container(session_id: str):
    await stop_monitor_session(robot_session(session_id)["viewers"].get("container"))
    return {"ok": True}


@app.post("/api/serial/stop")
async def serial_stop():
    await stop_serial_session()
    return {"ok": True}


@app.post("/api/container/stop")
async def container_stop():
    await stop_container_session()
    return {"ok": True}


@app.get("/api/ros/nodes")
async def nodes():
    return (await ssh(in_ros("ros2 node list"), 25)).split()


@app.get("/api/ros/topics")
async def topics():
    out = await ssh(in_ros("ros2 topic list -t"), 25)
    return [
        {"name": m[1], "type": m[2]}
        for m in (re.match(r"(\S+) \[(.+)\]", x) for x in out.splitlines())
        if m
    ]


@app.get("/api/ros/topic")
async def topic(name: str, mode: str = "info"):
    return await robot_topic(name, mode)


async def robot_topic(name, mode, settings=None):
    if not TOPIC_RE.match(name):
        raise HTTPException(400, "bad topic")
    cmd = {
        "info": f"ros2 topic info -v {name}",
        "hz": f"timeout 6 ros2 topic hz {name} --window 20 || true",
        "echo": f"timeout 10 ros2 topic echo --once --qos-reliability best_effort {name} | head -c 4000 || true",
    }.get(mode)
    if not cmd:
        raise HTTPException(400, "bad mode")
    if settings is None:
        return {"text": await ssh(in_ros(cmd), 30)}
    return {"text": await robot_ros_command(settings, cmd, 30)}


async def robot_ros_command(settings, cmd, timeout=25):
    pre = "source /opt/ros/jazzy/setup.bash && source /ws/install/setup.bash && "
    return await ssh(in_running_ros(pre + cmd, settings), timeout, settings=settings)


@app.get("/api/robots/{session_id}/ros/nodes")
async def connected_robot_nodes(session_id: str):
    return (
        await robot_ros_command(robot_session(session_id)["settings"], "ros2 node list")
    ).split()


@app.get("/api/robots/{session_id}/ros/topics")
async def connected_robot_topics(session_id: str):
    out = await robot_ros_command(
        robot_session(session_id)["settings"], "ros2 topic list -t"
    )
    return [
        {"name": match[1], "type": match[2]}
        for match in (re.match(r"(\S+) \[(.+)\]", line) for line in out.splitlines())
        if match
    ]


@app.get("/api/robots/{session_id}/ros/topic")
async def connected_robot_topic(session_id: str, name: str, mode: str = "info"):
    return await robot_topic(name, mode, robot_session(session_id)["settings"])


# ---------------------------------------------------------------- jobs (deploy / flash / container control)
jobs: dict = {}
PHASES = [
    (r"esptool|west flash|Writing at|Flashing", "Flashing firmware"),
    (
        r"docker (save|load)|scp |rsync|Uploading|Transferring|Sending",
        "Uploading to Pi",
    ),
    (r"buildx|docker build|^#\d+ ", "Building image"),
    (r"compose.*(up|start|restart)|Starting|Verif", "Starting / verifying"),
]


def parse(j, line):
    for rx, name in PHASES:
        if re.search(rx, line):
            if name != j["phase"]:
                j["phase"], j["pct"] = name, None
            break
    if m := re.match(r"#(\d+) ", line):  # buildx plain progress
        j["step_max"] = max(j.get("step_max", 0), int(m[1]))
        if " DONE" in line or " CACHED" in line:
            j["step_done"] = j.get("step_done", 0) + 1
        if j["phase"] == "Building image" and j["step_max"]:
            j["pct"] = min(99, round(100 * j.get("step_done", 0) / j["step_max"]))
    elif m := re.search(r"(\d{1,3})(?:\.\d+)?\s?%", line):  # rsync / esptool / pv style
        j["pct"] = min(100, int(m[1]))


def deployment_args(s):
    return [
        f"PI={s['host']}",
        f"PI_USER={s['user']}",
        f"ROBOT_MODEL={s['model']}",
        f"ROBOT_NAMESPACE={s['namespace']}",
        f"REMOTE_DIR={s['remote_dir']}",
        f"LIDAR_MODEL={s['lidar']}",
        f"MICROROS_TRANSPORT={s['transport']}",
        f"MICROROS_UDP_PORT={s['udp_port']}",
        f"ROS_DOMAIN_ID={s['domain_id']}",
        f"ENABLE_OAK={str(s['oak']).lower()}",
        f"OAK_CAMERA_MODE={s['oak_mode']}",
        f"ENABLE_REALSENSE={str(s['realsense']).lower()}",
        f"REALSENSE_CAMERA_MODE={s['realsense_mode']}",
        f"PUBLISH_ODOM_TF={str(s['publish_odom_tf']).lower()}",
        "ENABLE_FOXGLOVE=false",
    ]


def overlay_command(target):
    return ("ros2", lambda s: ["make", target, *deployment_args(s)])


def overlay_packages(ros2: Path):
    src = ros2 / "src"
    packages = []
    for manifest in src.glob("**/package.xml"):
        if manifest.relative_to(src).parts[0] == "external":
            continue
        try:
            name = ElementTree.parse(manifest).findtext("name")
        except (OSError, ElementTree.ParseError) as exc:
            raise HTTPException(
                500, f"cannot read package manifest: {manifest}"
            ) from exc
        if name is None or not re.fullmatch(r"[A-Za-z][A-Za-z0-9_]*", name.strip()):
            raise HTTPException(500, f"invalid package name in: {manifest}")
        packages.append(name.strip())
    return sorted(packages)


@app.get("/api/overlay")
def overlay_state():
    ros2 = configured_repo(load()) / "ros2"
    overlay = ros2 / ".overlay"
    result = {
        "packages": overlay_packages(ros2),
        "baseline": None,
        "deployed": [],
        "status": "not_initialized",
        "message": 'Not set up yet. Run "Set up quick deploy" once.',
    }
    try:
        saved = (overlay / "current").read_text().strip()
        baseline = Path(saved)
    except FileNotFoundError:
        if any(overlay.glob("baseline.*")):
            result.update(
                status="incomplete",
                message="Previous quick deploy setup did not finish. "
                "Check the setup job error and retry setup; reopening the UI "
                "does not erase a completed setup.",
            )
        return result
    except OSError as exc:
        raise HTTPException(500, "cannot read quick deploy baseline") from exc
    required = (
        "image-id",
        "image-fingerprint",
        "packages",
        "manifests",
        "expected/packages.txt",
    )
    if not saved or not all((baseline / name).is_file() for name in required):
        result.update(
            status="incomplete",
            message="Saved quick deploy baseline is incomplete or missing. "
            "Run setup again.",
        )
        return result
    try:
        result["deployed"] = (baseline / "packages").read_text().split()
        result["baseline"] = datetime.fromtimestamp(
            (baseline / "image-id").stat().st_mtime, timezone.utc
        ).isoformat()
    except OSError as exc:
        raise HTTPException(
            500, "cannot read quick deploy baseline; run setup again"
        ) from exc
    result.update(
        status="ready",
        message="Saved quick deploy setup found. No setup is needed just "
        "because the UI was reopened. The deploy command verifies the Pi "
        "image and baseline compatibility before applying changes.",
    )
    return result


COMMANDS = {  # action -> (cwd key, argv builder)
    "buildx": ("ros2", lambda s: ["make", "setup-buildx"]),
    "deploy": (
        "ros2",
        lambda s: (
            ["make", "deploy", *deployment_args(s)]
            + (["FLASH_FIRMWARE=1"] if s["flash"] else [])
            + [f"FIRMWARE_DEVICE={s['firmware_device']}"]
        ),
    ),
    "overlay-init": overlay_command("overlay-init"),
    "overlay-deploy": overlay_command("overlay-deploy"),
    "overlay-reset": overlay_command("overlay-reset"),
    "flash-usb": (
        ".",
        lambda s: [
            "env",
            f"ROBOT_MODEL={s['model']}",
            f"ASTRO_ROBOT_NAMESPACE={s['namespace']}",
            "just",
            "zephyr-microros-rak",
            s["firmware_device"],
        ],
    ),
    "start": (
        "ros2",
        lambda s: [
            "make",
            "start",
            f"PI={s['host']}",
            f"PI_USER={s['user']}",
            f"REMOTE_DIR={s['remote_dir']}",
        ],
    ),
    "stop": (
        "ros2",
        lambda s: [
            "make",
            "stop",
            f"PI={s['host']}",
            f"PI_USER={s['user']}",
            f"REMOTE_DIR={s['remote_dir']}",
        ],
    ),
    "restart": (
        "ros2",
        lambda s: [
            "make",
            "restart",
            f"PI={s['host']}",
            f"PI_USER={s['user']}",
            f"REMOTE_DIR={s['remote_dir']}",
        ],
    ),
}


async def run_job(j, argv, cwd):
    env = {
        **__import__("os").environ,
        "BUILDKIT_PROGRESS": "plain",
        "TERM": "dumb",
        "PYTHONUNBUFFERED": "1",
    }
    j["log"].append("$ " + " ".join(argv))
    if j.get("cancel_requested"):
        j.update(
            done=True, rc=-signal.SIGTERM, ended=time.monotonic(), phase="Cancelled"
        )
        return
    try:
        p = await asyncio.create_subprocess_exec(
            *argv, cwd=cwd, env=env, stdout=PIPE, stderr=STDOUT, start_new_session=True
        )
    except OSError as e:
        j["log"].append(f"ERROR: {e}")
        j.update(done=True, rc=127, ended=time.monotonic())
        return
    j["proc"], buf = p, ""
    if j.get("cancel_requested"):
        signal_job(j, signal.SIGTERM)
        j["cancel_task"] = asyncio.create_task(escalate_cancel(j))
    while chunk := await p.stdout.read(4096):
        buf += chunk.decode(errors="replace")
        *lines, buf = re.split(r"[\r\n]", buf)
        for ln in filter(None, (x.rstrip() for x in lines)):
            parse(j, ln)
            j["log"].append(ln)
    j["rc"] = await p.wait()
    if j.get("cancel_task"):
        await j["cancel_task"]
    j["ended"] = time.monotonic()
    j["done"] = True
    if j.get("cancel_requested"):
        j["phase"] = "Cancelled"
    elif j["rc"] == 0:
        j["pct"], j["phase"] = 100, "Done"


@app.post("/api/run/{action}")
async def run(action: str, package: str = ""):
    if action not in COMMANDS:
        raise HTTPException(404)
    if any(not x["done"] for x in jobs.values()):
        raise HTTPException(409, "another job is still running")
    s = load()
    if action in ("deploy", "flash-usb") or action.startswith("overlay-"):
        validate_firmware_selection(s)
    if action == "flash-usb" or (action == "deploy" and s["flash"]):
        validate_flash_path(s)
    sub, build = COMMANDS[action]
    cwd = configured_repo(s) / (sub if sub != "." else "")
    if not cwd.is_dir():
        raise HTTPException(400, f"directory not found: {cwd}")
    argv = build(s)
    if action == "overlay-deploy":
        if package not in overlay_packages(cwd):
            raise HTTPException(400, "select a local ROS 2 package to quick deploy")
        argv.append(f"PACKAGE={package}")
    jid = uuid.uuid4().hex[:8]
    jobs[jid] = {
        "log": [],
        "pct": None,
        "phase": "Starting",
        "done": False,
        "rc": None,
        "action": action,
        "t": time.monotonic(),
    }
    asyncio.create_task(run_job(jobs[jid], argv, str(cwd)))
    return {"id": jid}


def signal_job(j, sig):
    try:
        os.killpg(j["proc"].pid, sig)
    except ProcessLookupError:
        pass


async def escalate_cancel(j):
    deadline = time.monotonic() + 3
    while time.monotonic() < deadline:
        try:
            os.killpg(j["proc"].pid, 0)
        except ProcessLookupError:
            return
        await asyncio.sleep(0.1)
    signal_job(j, signal.SIGKILL)


@app.post("/api/jobs/{jid}/cancel")
async def cancel(jid: str):
    j = jobs.get(jid)
    if j is None:
        raise HTTPException(404, "job not found")
    if j["done"]:
        raise HTTPException(409, "job already finished")
    if not j.get("cancel_requested"):
        j["cancel_requested"] = True
        j["phase"] = "Cancelling"
        if j.get("proc"):
            signal_job(j, signal.SIGTERM)
            j["cancel_task"] = asyncio.create_task(escalate_cancel(j))
    return {"ok": True}


@app.get("/api/jobs/{jid}/stream")
async def stream(jid: str):
    j = jobs.get(jid) or (_ for _ in ()).throw(HTTPException(404))

    async def gen():
        i = 0
        while True:
            while i < len(j["log"]):
                yield f"data: {json.dumps({'l': j['log'][i]})}\n\n"
                i += 1
            state = {k: j[k] for k in ("pct", "phase", "done", "rc")}
            state["cancelled"] = j.get("cancel_requested", False)
            if j["action"] == "deploy" or j["action"].startswith("overlay-"):
                state["elapsed"] = max(0, j.get("ended", time.monotonic()) - j["t"])
            yield f"event: st\ndata: {json.dumps(state)}\n\n"
            if j["done"] and i >= len(j["log"]):
                return
            await asyncio.sleep(0.3)

    return StreamingResponse(gen(), media_type="text/event-stream")


# ---------------------------------------------------------------- firmware local.conf
LINE = re.compile(r"^(CONFIG_\w+)=(.*)$")


def parse_conf(path: Path):
    items, comment = [], []
    for ln in path.read_text().splitlines():
        if m := LINE.match(ln.strip()):
            v = m[2].strip()
            q = v.startswith('"')
            items.append(
                {
                    "key": m[1],
                    "value": v.strip('"'),
                    "quoted": q,
                    "comment": "\n".join(comment),
                }
            )
            comment = []
        elif ln.strip().startswith("#") and not set(ln.strip()) <= set("#─ "):
            comment.append(ln.strip().lstrip("# ").strip())
        elif not ln.strip():
            comment = []
    return items


def conf_for_settings(settings: dict):
    d = firmware_path(settings)
    ex, cur = d / "local.conf.example", d / "local.conf"
    if not ex.exists():
        raise HTTPException(404, f"template not found: {ex}")
    items = parse_conf(ex)
    if cur.exists():
        have = {i["key"]: i for i in parse_conf(cur)}
        for it in items:
            if it["key"] in have:
                it["value"] = have[it["key"]]["value"]
        items += [i for k, i in have.items() if k not in {x["key"] for x in items}]
    return {"path": str(cur), "exists": cur.exists(), "items": items}


@app.get("/api/localconf")
def get_conf():
    return conf_for_settings(load())


@app.post("/api/localconf/read")
def read_conf_for_profile(body: dict):
    settings = body.get("settings")
    if (
        not isinstance(settings, dict)
        or not (DEFAULTS.keys() - LEGACY_SETTINGS - FIXED_SETTINGS.keys())
        <= settings.keys()
    ):
        raise HTTPException(400, "profile must include all deployment settings")
    reject_fixed_overrides(settings)
    settings = normalize_settings(settings)
    validate_settings(settings)
    return conf_for_settings(settings)


def render_conf(items):
    if not isinstance(items, list):
        raise HTTPException(400, "firmware configuration must be a list")
    out = ["# Generated by Astro control UI. Git-ignored; do not commit.", ""]
    for it in items:
        if (
            not isinstance(it, dict)
            or not isinstance(it.get("key"), str)
            or not isinstance(it.get("value"), str)
        ):
            raise HTTPException(400, "invalid firmware configuration entry")
        k, v = it["key"], it["value"]
        if (
            not re.fullmatch(r"CONFIG_\w+", k)
            or re.search(r'["\n\r]', v)
            or not isinstance(it.get("comment", ""), str)
            or not isinstance(it.get("quoted", True), bool)
        ):
            raise HTTPException(400, f"invalid entry {k}")
        out += [f"# {c}" for c in it.get("comment", "").splitlines() if c]
        out.append(f'{k}="{v}"' if it.get("quoted", True) else f"{k}={v}")
        out.append("")
    return "\n".join(out)


async def write_conf(settings: dict, items):
    d = firmware_path(settings)
    cur = d / "local.conf"
    if not d.is_dir():
        raise HTTPException(400, f"directory not found: {d}")
    output = render_conf(items)
    backup = d / "local.conf.bak"
    temp = None
    try:
        with tempfile.NamedTemporaryFile(mode="w", dir=d, delete=False) as file:
            temp = Path(file.name)
            file.write(output)
        if backup.exists():
            backup.chmod(0o600)
        if cur.exists():
            cur.chmod(0o600)
            cur.replace(backup)
        temp.replace(cur)
    finally:
        if temp is not None:
            temp.unlink(missing_ok=True)
    ignored = []
    for path in (cur, backup):
        p = await asyncio.create_subprocess_exec(
            "git", "check-ignore", "-q", str(path), cwd=d, stdout=PIPE, stderr=PIPE
        )
        ignored.append((await p.wait()) == 0)
    return {"path": str(cur), "gitignored": all(ignored)}


@app.put("/api/localconf")
async def put_conf(body: dict):
    return await write_conf(load(), body.get("items"))


@app.post("/api/profiles/{profile_id}/load")
async def load_profile(profile_id: str):
    profile = next((p for p in get_profiles() if p["id"] == profile_id), None)
    if profile is None:
        raise HTTPException(404, "profile not found")
    settings = profile["settings"]
    validate_settings(settings)
    firmware = profile.get("firmware")
    result = None
    if firmware is not None:
        result = await write_conf(settings, firmware)
    try:
        CFG.write_text(
            json.dumps(
                {k: v for k, v in settings.items() if k != "_ignored_options"}, indent=2
            )
        )
    except OSError as exc:
        detail = "failed to save deployment settings"
        if result is not None:
            detail += "; firmware configuration was already restored"
        raise HTTPException(500, f"{detail}: {exc}") from exc
    return {"settings": settings, "firmware": result}


@app.get("/")
def index():
    return FileResponse(
        ROOT / "static/index.html", headers={"Cache-Control": "no-store"}
    )


@app.get("/dashboard.js")
def dashboard_script():
    return FileResponse(
        ROOT / "static/dashboard.js",
        media_type="text/javascript",
        headers={"Cache-Control": "no-store"},
    )


@app.get("/serial.js")
def serial_script():
    return FileResponse(
        ROOT / "static/serial.js",
        media_type="text/javascript",
        headers={"Cache-Control": "no-store"},
    )


@app.get("/modes.js")
def modes_script():
    return FileResponse(
        ROOT / "static/modes.js",
        media_type="text/javascript",
        headers={"Cache-Control": "no-store"},
    )


@app.get("/robots.js")
def robots_script():
    return FileResponse(
        ROOT / "static/robots.js",
        media_type="text/javascript",
        headers={"Cache-Control": "no-store"},
    )


@app.get("/api/modes")
async def mode_status():
    return workstation_modes.status()


def load_mode_parameters(model):
    return {
        "model": model,
        "parameters": mode_parameters.load(modes.DATA / "mode_parameters.json", model),
    }


async def save_mode_parameters(model, body):
    if body.get("model") != model:
        raise HTTPException(409, "robot model changed; reload mode parameters")
    return {
        "model": model,
        "parameters": await workstation_modes.save_parameters(
            model, body.get("parameters")
        ),
    }


@app.get("/api/modes/parameters")
async def mode_parameters_get():
    return load_mode_parameters(load()["model"])


@app.put("/api/modes/parameters")
async def mode_parameters_put(body: dict):
    return await save_mode_parameters(load()["model"], body)


@app.get("/api/modes/logs")
def mode_logs():
    return list_monitor_logs(modes.DATA / "mode_logs")


@app.get("/api/modes/logs/{name}")
def mode_log_download(name: str):
    return monitor_log_download(modes.DATA / "mode_logs", name)


@app.get("/api/maps")
async def saved_maps():
    return {"maps": modes.list_maps(), "directory": str(modes.MAPS)}


@app.get("/api/maps/{name}/preview")
def map_preview(name: str):
    yaml_file = modes.map_yaml(name)
    image_path = yaml_file.with_suffix(".pgm")
    try:
        with Image.open(image_path) as image:
            if image.width * image.height > 16_000_000:
                raise HTTPException(413, "map image is too large to preview")
            output = io.BytesIO()
            image.convert("L").save(output, format="PNG")
    except (
        OSError,
        ValueError,
        UnidentifiedImageError,
        Image.DecompressionBombError,
    ) as exc:
        raise HTTPException(422, f"cannot preview map image: {exc}") from exc
    return Response(
        output.getvalue(),
        media_type="image/png",
        headers={"Cache-Control": "no-store", "X-Content-Type-Options": "nosniff"},
    )


# The unscoped mode API acts on the active deployment profile and cannot control
# a mode that belongs to a connected robot.
@app.post("/api/modes/start")
async def start_mode(body: dict):
    return await workstation_modes.start(body, load())


@app.post("/api/modes/stop")
async def stop_mode():
    return await workstation_modes.stop(owner_id=None)


@app.post("/api/modes/rtabmap/stop")
async def stop_rtabmap():
    return await workstation_modes.stop(expected_mode="rtabmap", owner_id=None)


@app.post("/api/maps")
async def save_map(body: dict):
    return await workstation_modes.save_map(body.get("name"), owner_id=None)


@app.get("/api/robots/{session_id}/modes")
async def robot_mode_status(session_id: str):
    return workstation_modes.status(robot_session(session_id)["id"])


@app.get("/api/robots/{session_id}/modes/parameters")
async def robot_mode_parameters_get(session_id: str):
    return load_mode_parameters(robot_session(session_id)["settings"]["model"])


@app.put("/api/robots/{session_id}/modes/parameters")
async def robot_mode_parameters_put(session_id: str, body: dict):
    return await save_mode_parameters(
        robot_session(session_id)["settings"]["model"], body
    )


@app.post("/api/robots/{session_id}/modes/start")
async def start_robot_mode(session_id: str, body: dict):
    session = robot_session(session_id)
    await workstation_modes.start(body, session["settings"], session)
    return workstation_modes.status(session_id)


@app.post("/api/robots/{session_id}/modes/stop")
async def stop_robot_mode(session_id: str):
    return await workstation_modes.stop(owner_id=robot_session(session_id)["id"])


@app.post("/api/robots/{session_id}/modes/rtabmap/stop")
async def stop_robot_rtabmap(session_id: str):
    return await workstation_modes.stop(
        expected_mode="rtabmap", owner_id=robot_session(session_id)["id"]
    )


@app.post("/api/robots/{session_id}/maps")
async def save_robot_map(session_id: str, body: dict):
    return await workstation_modes.save_map(
        body.get("name"), owner_id=robot_session(session_id)["id"]
    )


@app.post("/api/exit")
async def exit_console(background_tasks: BackgroundTasks):
    if any(not job["done"] for job in jobs.values()):
        raise HTTPException(409, "Wait for or cancel the running job before exiting")
    await workstation_modes.stop()
    if errors := await stop_all_viewers():
        raise HTTPException(502, "; ".join(errors))
    background_tasks.add_task(close_pages)
    background_tasks.add_task(os.kill, os.getpid(), signal.SIGINT)
    return {"ok": True}


@app.get("/images/{name}")
def hardware_image(name: str):
    if name not in {"burger.png", "waffle.png", "rak19001.png", "rak19007.png"}:
        raise HTTPException(404, "image not found")
    return FileResponse(REPO_ROOT / "images" / name, media_type="image/png")
