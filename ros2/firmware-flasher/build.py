#!/usr/bin/env python3
"""Build RAK firmware and package its Zephyr sysbuild flash plan in an image."""

import argparse
import hashlib
import json
import os
import re
import shutil
import subprocess
import tempfile
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[2]
ZEPHYR = ROOT / "firmware" / "zephyr"
BUILD = ZEPHYR / "build" / "astro_mcu_software"
BOARD = "rak3112/esp32s3/procpu"


def make_manifest(build: Path, destination: Path, build_id: str, udp_port: str) -> dict:
    if len(build_id) != 32 or any(char not in "0123456789abcdef" for char in build_id):
        raise ValueError("Build ID must be 32 lowercase hexadecimal characters")
    info = yaml.safe_load((build / "build_info.yml").read_text())
    board = info["cmake"]["board"]
    if f"{board['name']}/{board['qualifiers']}" != BOARD:
        raise ValueError("Build is not for the RAK3112 ESP32-S3")
    domains = yaml.safe_load((build / "domains.yaml").read_text())
    if domains["flash_order"] != ["mcuboot", "astro_mcu_software"]:
        raise ValueError("Unexpected sysbuild flash order")
    config = (
        (build / "astro_mcu_software" / "zephyr" / ".config").read_text().splitlines()
    )
    if (
        "CONFIG_MICROROS_TRANSPORT_UDP=y" not in config
        or f'CONFIG_MICROROS_AGENT_PORT="{udp_port}"' not in config
    ):
        raise ValueError("Firmware must use UDP and the requested micro-ROS agent port")

    images = []
    for domain in domains["flash_order"]:
        zephyr_dir = build / domain / "zephyr"
        runner = yaml.safe_load((zephyr_dir / "runners.yaml").read_text())
        if runner["flash-runner"] != "esp32":
            raise ValueError(f"Unexpected runner for {domain}")
        options = {}
        for arg in runner["args"]["esp32"]:
            if "=" in arg:
                key, value = arg.split("=", 1)
                options[key] = value
        filename = runner["config"]["bin_file"]
        if Path(filename).name != filename or not filename.endswith(".bin"):
            raise ValueError(f"Invalid binary path for {domain}")
        data = (zephyr_dir / filename).read_bytes()
        if not data:
            raise ValueError(f"Empty binary for {domain}")
        if domain == "astro_mcu_software" and build_id.encode() not in data:
            raise ValueError(
                "Application binary does not contain the requested build ID"
            )
        image_name = f"build/astro_mcu_software/{domain}/zephyr/{filename}"
        image_path = destination / image_name
        image_path.parent.mkdir(parents=True)
        image_path.write_bytes(data)
        address = int(options["--esp-app-address"], 0)
        if address < 0:
            raise ValueError("Negative flash address")
        images.append(
            {
                "domain": domain,
                "file": image_name,
                "sha256": hashlib.sha256(data).hexdigest(),
                "address": hex(address),
                "mode": options["--esp-flash-mode"],
                "frequency": options["--esp-flash-freq"],
                "size": options["--esp-flash-size"],
                "length": len(data),
            }
        )
    ranges = sorted(
        (int(i["address"], 0), int(i["address"], 0) + i["length"]) for i in images
    )
    if ranges[0][1] > ranges[1][0]:
        raise ValueError("Flash images overlap")
    revision = subprocess.check_output(
        ["git", "rev-parse", "HEAD"], cwd=ROOT, text=True
    ).strip()
    dirty = bool(
        subprocess.check_output(
            ["git", "status", "--porcelain", "--", "firmware/zephyr"],
            cwd=ROOT,
            text=True,
        ).strip()
    )
    return {
        "board": BOARD,
        "build_id": build_id,
        "source_revision": revision,
        "source_dirty": dirty,
        "udp_port": int(udp_port),
        "images": images,
    }


def prepare_flash_workspace(
    build: Path, destination: Path, runtime_root: Path = Path("/firmware")
) -> None:
    """Package the build's West runner and relocate its sysbuild metadata."""
    zephyr = ZEPHYR / "zephyr"
    shutil.copytree(
        zephyr / "scripts",
        destination / "zephyr" / "scripts",
        ignore=shutil.ignore_patterns("__pycache__", "*.pyc"),
    )
    for path in ("boards/rakwireless/rak3112/board.yml", "soc/espressif/soc.yml"):
        target = destination / "zephyr" / path
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(zephyr / path, target)

    (destination / ".west").mkdir()
    (destination / ".west" / "config").write_text(
        "[manifest]\npath = west\n[zephyr]\nbase = zephyr\n"
    )
    (destination / "west").mkdir()
    (destination / "west" / "west.yml").write_text(
        yaml.safe_dump(
            {
                "manifest": {
                    "projects": [
                        {
                            "name": "zephyr",
                            "path": "zephyr",
                            "revision": "HEAD",
                            "url": "https://github.com/zephyrproject-rtos/zephyr",
                            "west-commands": "scripts/west-commands.yml",
                        }
                    ]
                }
            }
        )
    )
    relocated_build = runtime_root / "build" / "astro_mcu_software"
    domains = yaml.safe_load((build / "domains.yaml").read_text())
    domains["build_dir"] = str(relocated_build)
    for domain in domains["domains"]:
        domain["build_dir"] = str(relocated_build / domain["name"])
    build_target = destination / "build" / "astro_mcu_software"
    (build_target / "domains.yaml").write_text(yaml.safe_dump(domains))
    for domain in domains["flash_order"]:
        target = build_target / domain
        for relative in ("CMakeCache.txt", "zephyr/runners.yaml", "zephyr/.config"):
            content = (build / domain / relative).read_text()
            content = content.replace(str(build), str(relocated_build))
            content = content.replace(str(ZEPHYR), str(runtime_root))
            (target / relative).write_text(content)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--build-id", required=True)
    parser.add_argument("--image", required=True)
    parser.add_argument("--udp-port", default="8888")
    parser.add_argument("--namespace", default="robot1")
    args = parser.parse_args()
    if not args.udp_port.isdecimal() or not 1 <= int(args.udp_port) <= 65535:
        parser.error("--udp-port must be between 1 and 65535")
    if not re.fullmatch(r"[A-Za-z][A-Za-z0-9_]*", args.namespace):
        parser.error(
            "--namespace must start with a letter and contain only letters, numbers, or underscores"
        )
    env = os.environ.copy()
    env["ASTRO_FIRMWARE_BUILD_ID"] = args.build_id
    env["ASTRO_ROBOT_NAMESPACE"] = args.namespace
    subprocess.run(
        ["just", "zephyr", "astro_mcu_software", "rak"], cwd=ROOT, env=env, check=True
    )
    with tempfile.TemporaryDirectory(prefix="astro-flasher-") as temp:
        context = Path(temp)
        manifest = make_manifest(BUILD, context, args.build_id, args.udp_port)
        prepare_flash_workspace(BUILD, context)
        (context / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
        for name in ("Dockerfile", "flash.py"):
            shutil.copyfile(Path(__file__).parent / name, context / name)
        subprocess.run(
            [
                "docker",
                "buildx",
                "build",
                "--platform",
                "linux/arm64",
                "--load",
                "--label",
                f"org.astro.firmware.build-id={args.build_id}",
                "-t",
                args.image,
                str(context),
            ],
            check=True,
        )
    print(f"Firmware image {args.image}: {args.build_id}")


if __name__ == "__main__":
    main()
