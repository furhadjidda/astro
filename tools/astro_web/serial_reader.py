"""Read a Pi serial port until the SSH client closes stdin or stops heartbeats."""

import codecs
import fcntl
import json
import os
import select
import sys
import termios
import time
import tty


def send(kind, value):
    print(json.dumps({"type": kind, "value": value}), flush=True)


def main(device, baud):
    fd = None
    original = None
    exclusive = False
    result = 0
    try:
        fd = os.open(device, os.O_RDONLY | os.O_NOCTTY | os.O_NONBLOCK)
        fcntl.ioctl(fd, termios.TIOCEXCL)
        exclusive = True
        original = termios.tcgetattr(fd)
        tty.setraw(fd, termios.TCSANOW)
        attrs = termios.tcgetattr(fd)
        attrs[4] = attrs[5] = getattr(termios, f"B{baud}")
        termios.tcsetattr(fd, termios.TCSANOW, attrs)
        send("status", f"Listening on {device} at {baud} baud")
        decoder = codecs.getincrementaldecoder("utf-8")(errors="replace")
        last_heartbeat = time.monotonic()
        while time.monotonic() - last_heartbeat < 8:
            ready, _, _ = select.select([sys.stdin.fileno(), fd], [], [], 1)
            if sys.stdin.fileno() in ready:
                if not os.read(sys.stdin.fileno(), 1024):
                    break
                last_heartbeat = time.monotonic()
            if fd in ready:
                data = os.read(fd, 4096)
                if not data:
                    raise OSError("serial device disconnected")
                text = decoder.decode(data)
                if text:
                    send("data", text)
    except (OSError, termios.error, ValueError, AttributeError) as exc:
        send("error", str(exc))
        result = 1
    finally:
        if fd is not None:
            if original is not None:
                try:
                    termios.tcsetattr(fd, termios.TCSANOW, original)
                except (OSError, termios.error) as exc:
                    print(f"Could not restore serial settings: {exc}", file=sys.stderr)
                    result = 1
            if exclusive:
                try:
                    fcntl.ioctl(fd, termios.TIOCNXCL)
                except OSError as exc:
                    print(
                        f"Could not release serial exclusivity: {exc}", file=sys.stderr
                    )
                    result = 1
            os.close(fd)
    return result


if __name__ == "__main__":
    sys.exit(main(sys.argv[1], int(sys.argv[2])))
