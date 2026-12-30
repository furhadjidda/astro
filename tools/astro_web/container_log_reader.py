"""Follow ROS container output until the SSH client stops heartbeats."""

import codecs
import json
import os
import select
import signal
import subprocess
import sys
import time
from pathlib import Path


def send(kind, value):
    print(json.dumps({"type": kind, "value": value}), flush=True)


def main(remote_dir):
    process = None
    result = 0
    try:
        process = subprocess.Popen(
            [
                "docker",
                "compose",
                "-p",
                "astro",
                "-f",
                str(Path.home() / remote_dir / "docker-compose.yml"),
                "logs",
                "--follow",
                "--no-color",
                "--timestamps",
                "--tail",
                "100",
                "ros",
            ],
            stdin=subprocess.DEVNULL,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )
        send("status", "Following ROS container logs (last 100 lines and new output)")
        decoder = codecs.getincrementaldecoder("utf-8")(errors="replace")
        last_heartbeat = time.monotonic()
        while time.monotonic() - last_heartbeat < 8:
            ready, _, _ = select.select(
                [sys.stdin.fileno(), process.stdout.fileno()], [], [], 1
            )
            if sys.stdin.fileno() in ready:
                if not os.read(sys.stdin.fileno(), 1024):
                    break
                last_heartbeat = time.monotonic()
            if process.stdout.fileno() in ready:
                data = os.read(process.stdout.fileno(), 4096)
                if not data:
                    tail = decoder.decode(b"", final=True)
                    if tail:
                        send("data", tail)
                    code = process.wait()
                    send("error", f"ROS log stream ended (docker exit {code})")
                    result = 1
                    break
                text = decoder.decode(data)
                if text:
                    send("data", text)
    except (OSError, ValueError) as exc:
        send("error", str(exc))
        result = 1
    finally:
        if process is not None:
            if process.poll() is None:
                try:
                    os.killpg(process.pid, signal.SIGTERM)
                except ProcessLookupError:
                    pass
                try:
                    process.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    try:
                        os.killpg(process.pid, signal.SIGKILL)
                    except ProcessLookupError:
                        pass
                    process.wait()
            process.stdout.close()
    return result


if __name__ == "__main__":
    sys.exit(main(sys.argv[1]))
