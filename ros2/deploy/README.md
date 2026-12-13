# Build ROS 2 for Raspberry Pi 4 on Host

> **Build-only helper.** This script is retained for ARM64 cross-compilation
> and CI. Its old `rsync` deployment path is deprecated because the Pi host
> remains Ubuntu 22.04 and does not install ROS 2 natively. Use
> [`../Makefile`](../Makefile) for the supported Noble/Jazzy container
> deployment.

Cross-compiles the Astro ROS 2 workspace for Raspberry Pi 4 (ARM64) inside a
Docker container on your development machine. It does not deploy to the Pi.

Script: `build_and_deploy_pi4.py`

---

## What it does

1. Builds an ARM64 Docker image containing ROS tools + depthai binaries.
2. Runs `colcon build` inside that container (ARM64 via QEMU emulation).
3. Produces `install_pi4/` for build and CI inspection.

---

## Prerequisites

| Requirement | Notes |
|---|---|
| Docker with `buildx` | Comes with Docker Desktop; on Linux `apt install docker-buildx` |
| QEMU binfmt for ARM64 | One-time setup — see below |
| SSH access to Pi | Key-based recommended |
| Ubuntu 22.04 Pi | Runs Docker; no native ROS installation is required |

### One-time ARM64 emulation setup

```bash
docker run --privileged --rm tonistiigi/binfmt --install arm64
```

Verify it works:

```bash
docker run --rm --platform linux/arm64 alpine uname -m   # should print aarch64
```

---

## Common commands

All commands are run from the `ros2/` directory.

### First-time ARM64 build

```bash
./deploy/build_and_deploy_pi4.py --skip-deploy --first-run
```

This builds the Docker image (if it doesn't exist), installs missing apt/rosdep dependencies, and compiles the workspace.

### Everyday quick build (after code changes)

```bash
./deploy/build_and_deploy_pi4.py --skip-deploy
```

Docker image is reused automatically. Only changed packages are recompiled.
Dependency installation is skipped in this quick path for speed.

### Deploy the robot

From `ros2/`, use the supported container deployment:

```bash
make deploy PI=pi.local PI_USER=ubuntu ROBOT_MODEL=waffle
```

This builds and transfers the Noble/Jazzy ARM64 image, then starts it on the
Ubuntu 22.04 Pi with host networking and device access. Do not use
`build_and_deploy_pi4.py` for deployment.

### Build only (no deploy)

```bash
./deploy/build_and_deploy_pi4.py --skip-deploy
```

### Build a specific package only

```bash
./deploy/build_and_deploy_pi4.py \
  --packages-select astro_sensor \
  --skip-deploy
```

### Full clean rebuild

Use this after Dockerfile changes or when you suspect stale build state:

```bash
./deploy/build_and_deploy_pi4.py \
  --clean --rebuild-image --install-deps --skip-deploy
```

---

## Start from scratch (Docker cleanup)

### Prune builder image + containers + dangling cache

```bash
./deploy/build_and_deploy_pi4.py --prune-docker
```

This removes:
- The `astro-ros2-pi4-builder:jazzy` image
- Stopped containers
- Dangling build cache

Then rebuild from scratch:

```bash
./deploy/build_and_deploy_pi4.py --clean --skip-deploy
```

### Nuclear option — remove ALL unused Docker images

```bash
docker image prune -af
docker builder prune -af
```

---

## All options

```
--ros-distro <distro>     ROS distro  [env: ROS_DISTRO]         (default: jazzy)
--image-name <name>       Override Docker image name
--rebuild-image           Force rebuild Docker image
--install-deps            Run apt/rosdep dependency installation before build (slower)
--first-run               Alias for --install-deps (easier first-time command)
--skip-deploy             Required build-only mode (deployment is via make)
--clean                   Delete build_pi4 / install_pi4 / log_pi4 before building
--continue-on-error       Keep building even if a package fails
--packages-select <pkgs>  Build only these packages
--packages-up-to <pkgs>   Build up to and including these packages
--packages-skip <pkgs>    Skip these packages  [env: PACKAGES_SKIP]
--build-base              Build directory name  (default: build_pi4)
--install-base            Install directory name  (default: install_pi4)
--log-base                Log directory name  (default: log_pi4)
--prune-docker            Remove builder image, prune containers and build cache, then exit
```

---

## On the Pi (run)

```bash
cd ~/astro-robot
docker compose -p astro -f docker-compose.yml ps
docker compose -p astro -f docker-compose.yml logs -f ros
```

---

## Notes

- Build output uses separate paths (`build_pi4`, `install_pi4`, `log_pi4`) so host-native and ARM64-target builds never mix.
- depthai ROS packages (`depthai-ros-v3`) are installed from apt inside the Docker image — no source build needed.
- `vision_msgs` is also installed as an apt dependency of `depthai-ros-v3`, removing the need to clone it via `astro.repos`.
- Dependency installation is opt-in via `--install-deps` (recommended for first run, dependency updates, or after fresh Docker prune).
- Default skip: `dynamixel_sdk_examples`; override with `--packages-skip`.

---

## Troubleshooting

**`exec /bin/sh: exec format error`**
ARM64 emulation is not set up for local container execution. The image is
intended to run natively on the ARM64 Pi. For local execution, configure
Docker's ARM64 binfmt support:
```bash
docker run --privileged --rm tonistiigi/binfmt --install arm64
```

**`docker: Error response from daemon: … image not found`**
The builder image doesn't exist yet. It will be built automatically on the first run, or force it with `--rebuild-image`.

**Stale cmake cache after changing dependencies**
Run with `--clean` to delete `build_pi4` and `install_pi4` before the next build.
