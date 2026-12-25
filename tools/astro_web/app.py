"""Astro robot control UI backend.  Run: uvicorn app:app --host 127.0.0.1 --port 8000"""

import asyncio
import json
import os
import re
import shlex
import signal
import time
import uuid
from asyncio.subprocess import PIPE, STDOUT
from pathlib import Path

from fastapi import BackgroundTasks, FastAPI, HTTPException
from fastapi.responses import FileResponse, StreamingResponse

ROOT = Path(__file__).resolve().parent
REPO_ROOT = ROOT.parents[1]
CFG = ROOT / "settings.json"
PROFILES = ROOT / "profiles.json"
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
    "foxglove": False,
    "domain_id": 10,
    "video_port": 8080,
    "extra_make": "",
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
app = FastAPI()


def repo_path(path: str) -> Path:
    value = Path(path)
    return value if value.is_absolute() else REPO_ROOT / value


def load():
    s = dict(DEFAULTS)
    if CFG.exists():
        s.update(json.loads(CFG.read_text()))
    return s


def configured_repo(settings: dict) -> Path:
    return repo_path(str(settings["repo"]))


def firmware_path(settings: dict) -> Path:
    value = Path(str(settings["fw_dir"]))
    if value.is_absolute():
        return value
    return configured_repo(settings) / value


@app.get("/api/settings")
def get_settings():
    return load()


def validate_firmware_selection(settings: dict):
    if settings["model"] not in ("burger", "waffle"):
        raise HTTPException(400, "robot model must be burger or waffle")
    if not isinstance(settings["foxglove"], bool):
        raise HTTPException(400, "Foxglove setting must be true or false")
    if not isinstance(settings["realsense"], bool):
        raise HTTPException(400, "RealSense setting must be true or false")
    if not isinstance(settings["extra_make"], str):
        raise HTTPException(400, "extra make variables must be text")
    try:
        extra_make = shlex.split(settings["extra_make"])
    except ValueError as exc:
        raise HTTPException(400, f"invalid extra make variables: {exc}") from exc
    for token in extra_make:
        key, separator, _ = token.partition("=")
        if separator and key in (
            "ROBOT_MODEL",
            "FLASH_FIRMWARE",
            "ENABLE_FOXGLOVE",
            "ENABLE_REALSENSE",
        ):
            raise HTTPException(400, f"set {key} using the deployment profile instead")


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
    s = {**load(), **{k: v for k, v in body.items() if k in DEFAULTS}}
    validate_settings(s)
    CFG.write_text(json.dumps(s, indent=2))
    return s


@app.get("/api/profiles")
def get_profiles():
    profiles = json.loads(PROFILES.read_text()) if PROFILES.exists() else []
    for profile in profiles:
        profile["settings"] = {**DEFAULTS, **profile["settings"]}
    return profiles


@app.post("/api/profiles")
def save_profile(body: dict):
    name = body.get("name")
    settings = body.get("settings")
    if not isinstance(name, str) or not name.strip() or len(name.strip()) > 100:
        raise HTTPException(400, "profile name must be between 1 and 100 characters")
    if not isinstance(settings, dict) or not DEFAULTS.keys() <= settings.keys():
        raise HTTPException(400, "profile must include all deployment settings")
    if not isinstance(body.get("overwrite", False), bool):
        raise HTTPException(400, "overwrite must be true or false")
    name = name.strip()
    settings = {k: settings[k] for k in DEFAULTS}
    validate_settings(settings)
    firmware = body.get("firmware")
    if firmware is not None:
        render_conf(firmware)
    profiles = get_profiles()
    existing = next(
        (
            p
            for p in profiles
            if p["name"] == name
            and p["settings"]["model"] == settings["model"]
            and p["settings"]["namespace"] == settings["namespace"]
        ),
        None,
    )
    if existing and not body.get("overwrite", False):
        raise HTTPException(
            409, "a profile with this name, model, and namespace already exists"
        )
    if existing:
        existing["settings"] = settings
        profile = existing
    else:
        profile = {"id": str(uuid.uuid4()), "name": name, "settings": settings}
        profiles.append(profile)
    if firmware is not None:
        profile["firmware"] = firmware
    fd = os.open(PROFILES, os.O_WRONLY | os.O_CREAT, 0o600)
    with os.fdopen(fd, "w") as profile_file:
        os.fchmod(profile_file.fileno(), 0o600)
        os.ftruncate(profile_file.fileno(), 0)
        profile_file.write(json.dumps(profiles, indent=2))
    return profile


# ---------------------------------------------------------------- SSH helpers
async def ssh(cmd, timeout=20, ok_codes=(0,)):
    s = load()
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


def in_ros(cmd, detach=False):
    s = load()
    pre = "source /opt/ros/humble/setup.bash; source /ws/install/setup.bash; "
    return (
        f"docker compose -p astro -f ~/{s['remote_dir']}/docker-compose.yml exec "
        f"{'-d' if detach else '-T'} ros bash -c {shlex.quote(pre + cmd)}"
    )


def in_running_ros(cmd):
    s = load()
    compose_file = shlex.quote(f"{s['remote_dir']}/docker-compose.yml")
    return (
        f'docker compose -p astro -f "$HOME"/{compose_file} exec -T ros '
        f"bash -c {shlex.quote(cmd)}"
    )


async def version_query(cmd, firmware=False):
    try:
        out = await ssh(in_running_ros(cmd), 20)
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


async def model_query():
    try:
        out = await ssh(in_running_ros('printf "%s\\n" "${ASTRO_ROBOT_MODEL-}"'), 20)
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
    pi, rak, model = await asyncio.gather(
        version_query(
            "if [ -d /opt/astro-overlay ]; then echo overlay; "
            "else cat /usr/local/share/astro/software-version; fi"
        ),
        version_query(
            "source /opt/ros/jazzy/setup.bash && source /ws/install/setup.bash && "
            "python3 /usr/local/lib/astro/read_firmware_version.py",
            firmware=True,
        ),
        model_query(),
    )
    return {"pi": pi, "rak": rak, "model": model}


# ---------------------------------------------------------------- robot health
@app.get("/api/robot/status")
async def status():
    out = await ssh(
        "cat /proc/loadavg; nproc; df -B1 / | tail -1; free -b | sed -n 2p; "
        "cat /sys/class/thermal/thermal_zone0/temp 2>/dev/null; uptime -p"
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
    reader = (ROOT / "ros_diagnostics_snapshot.py").read_text()
    command = (
        "source /opt/ros/jazzy/setup.bash && source /ws/install/setup.bash && "
        f"python3 -c {shlex.quote(reader)} --stream"
    )
    settings = load()

    async def events():
        process = await asyncio.create_subprocess_exec(
            "ssh",
            "-o",
            "BatchMode=yes",
            "-o",
            "ConnectTimeout=5",
            f"{settings['user']}@{settings['host']}",
            in_running_ros(command),
            stdout=PIPE,
            stderr=PIPE,
        )
        try:
            while line := await process.stdout.readline():
                payload = line.decode().strip()
                if payload:
                    yield f"data: {payload}\n\n"
        finally:
            if process.returncode is None:
                process.kill()
            await process.wait()

    return StreamingResponse(
        events(),
        media_type="text/event-stream",
        headers={"Cache-Control": "no-cache", "X-Accel-Buffering": "no"},
    )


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
    if not TOPIC_RE.match(name):
        raise HTTPException(400, "bad topic")
    cmd = {
        "info": f"ros2 topic info -v {name}",
        "hz": f"timeout 6 ros2 topic hz {name} --window 20 || true",
        "echo": f"timeout 10 ros2 topic echo --once --qos-reliability best_effort {name} | head -c 4000 || true",
    }.get(mode)
    if not cmd:
        raise HTTPException(400, "bad mode")
    return {"text": await ssh(in_ros(cmd), 30)}


# ---------------------------------------------------------------- video (web_video_server MJPEG)
@app.post("/api/video/{action}")
async def video(action: str):
    s = load()
    if action == "start":
        try:
            await ssh(in_ros("ros2 pkg prefix web_video_server"), 25)
        except HTTPException:
            raise HTTPException(
                409,
                "web_video_server missing in image. Add 'ros-humble-web-video-server' "
                "to the Dockerfile apt list and redeploy.",
            )
        await ssh(
            in_ros(
                f"pgrep -f web_video_server >/dev/null || ros2 run web_video_server web_video_server "
                f"--ros-args -p port:={int(s['video_port'])}",
                detach=True,
            ),
            25,
        )
    elif action == "stop":
        await ssh(in_ros("pkill -f web_video_server || true"), 25)
    else:
        raise HTTPException(404)
    return {"base": f"http://{s['host']}:{int(s['video_port'])}"}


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


COMMANDS = {  # action -> (cwd key, argv builder)
    "buildx": ("ros2", lambda s: ["make", "setup-buildx"]),
    "deploy": (
        "ros2",
        lambda s: (
            [
                "make",
                "deploy",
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
                f"ENABLE_FOXGLOVE={str(s['foxglove']).lower()}",
            ]
            + (["FLASH_FIRMWARE=1"] if s["flash"] else [])
            + [
                t
                for t in shlex.split(s["extra_make"])
                if re.match(r"^[A-Z_]+=[\w./:@-]*$", t)
            ]
            + [f"FIRMWARE_DEVICE={s['firmware_device']}"]
        ),
    ),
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
    try:
        p = await asyncio.create_subprocess_exec(
            *argv, cwd=cwd, env=env, stdout=PIPE, stderr=STDOUT
        )
    except FileNotFoundError as e:
        j["log"].append(f"ERROR: {e}")
        j.update(done=True, rc=127)
        return
    j["proc"], buf = p, ""
    while chunk := await p.stdout.read(4096):
        buf += chunk.decode(errors="replace")
        *lines, buf = re.split(r"[\r\n]", buf)
        for ln in filter(None, (x.rstrip() for x in lines)):
            parse(j, ln)
            j["log"].append(ln)
    j["rc"] = await p.wait()
    j["done"] = True
    if j["rc"] == 0:
        j["pct"], j["phase"] = 100, "Done"


@app.post("/api/run/{action}")
async def run(action: str):
    if action not in COMMANDS:
        raise HTTPException(404)
    if any(not x["done"] for x in jobs.values()):
        raise HTTPException(409, "another job is still running")
    s = load()
    if action in ("deploy", "flash-usb"):
        validate_firmware_selection(s)
    sub, build = COMMANDS[action]
    cwd = configured_repo(s) / (sub if sub != "." else "")
    if not cwd.is_dir():
        raise HTTPException(400, f"directory not found: {cwd}")
    jid = uuid.uuid4().hex[:8]
    jobs[jid] = {
        "log": [],
        "pct": None,
        "phase": "Starting",
        "done": False,
        "rc": None,
        "action": action,
        "t": time.time(),
    }
    asyncio.create_task(run_job(jobs[jid], build(s), str(cwd)))
    return {"id": jid}


@app.post("/api/jobs/{jid}/cancel")
async def cancel(jid: str):
    p = jobs.get(jid, {}).get("proc")
    if p and p.returncode is None:
        p.terminate()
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
            yield f"event: st\ndata: {json.dumps({k: j[k] for k in ('pct', 'phase', 'done', 'rc')})}\n\n"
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
    if not isinstance(settings, dict) or not DEFAULTS.keys() <= settings.keys():
        raise HTTPException(400, "profile must include all deployment settings")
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
    if cur.exists():
        cur.replace(d / "local.conf.bak")
    cur.write_text(output)
    p = await asyncio.create_subprocess_exec(
        "git", "check-ignore", "-q", str(cur), cwd=d, stdout=PIPE, stderr=PIPE
    )
    return {"path": str(cur), "gitignored": (await p.wait()) == 0}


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
        CFG.write_text(json.dumps(settings, indent=2))
    except OSError as exc:
        detail = "failed to save deployment settings"
        if result is not None:
            detail += "; firmware configuration was already restored"
        raise HTTPException(500, f"{detail}: {exc}") from exc
    return {"settings": settings, "firmware": result}


@app.get("/")
def index():
    return FileResponse(ROOT / "static/index.html")


@app.get("/dashboard.js")
def dashboard_script():
    return FileResponse(ROOT / "static/dashboard.js", media_type="text/javascript")


@app.post("/api/exit")
async def exit_console(background_tasks: BackgroundTasks):
    if any(not job["done"] for job in jobs.values()):
        raise HTTPException(409, "Wait for or cancel the running job before exiting")
    background_tasks.add_task(os.kill, os.getpid(), signal.SIGINT)
    return {"ok": True}


@app.get("/images/{name}")
def hardware_image(name: str):
    if name not in {"burger.png", "waffle.png", "rak19001.png", "rak19007.png"}:
        raise HTTPException(404, "image not found")
    return FileResponse(REPO_ROOT / "images" / name, media_type="image/png")
