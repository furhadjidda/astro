#!/usr/bin/env python3
"""Verify and flash a packaged Zephyr ESP32-S3 sysbuild."""

import hashlib
import json
import os
import subprocess
import sys
from pathlib import Path


def main() -> int:
    root = Path(__file__).resolve().parent
    manifest = json.loads((root / "manifest.json").read_text())
    if manifest["board"] != "rak3112/esp32s3/procpu":
        raise ValueError("Unsupported firmware board")
    if [image["domain"] for image in manifest["images"]] != [
        "mcuboot",
        "astro_mcu_software",
    ]:
        raise ValueError("Unexpected sysbuild flash order")

    for image in manifest["images"]:
        relative = Path(image["file"])
        if relative.is_absolute() or ".." in relative.parts:
            raise ValueError(f"Invalid image path: {image['file']}")
        path = root / relative
        if not path.is_file():
            raise ValueError(f"Invalid image path: {image['file']}")
        if hashlib.sha256(path.read_bytes()).hexdigest() != image["sha256"]:
            raise ValueError(f"Image hash mismatch: {image['domain']}")

    if sys.argv[1:] == ["--check"]:
        print(manifest["build_id"])
        return 0
    if sys.argv[1:] != ["--flash"]:
        raise ValueError("Expected --check or --flash")

    device = os.environ.get("FIRMWARE_DEVICE")
    if not device:
        raise ValueError("Set FIRMWARE_DEVICE to the device mapped into the container")

    subprocess.run(
        [
            "west",
            "flash",
            "--no-rebuild",
            "--esp-device",
            device,
            "--build-dir",
            str(root / "build" / "astro_mcu_software"),
        ],
        cwd=root,
        check=True,
    )
    print(f"Flash complete: {manifest['build_id']}", flush=True)
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (OSError, ValueError, KeyError, subprocess.CalledProcessError) as exc:
        print(f"Firmware flasher failed: {exc}", file=sys.stderr)
        sys.exit(1)
