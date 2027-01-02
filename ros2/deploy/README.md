# Legacy ARM64 build helper

This script is retained for build-only ARM64 cross-compilation and CI. It
does not deploy to the Raspberry Pi. For a first robot setup, start with
[Getting started](../../docs/01-getting-started.md); for supported Pi
deployment, use the [ROS 2 deployment guide](../README.md#deploy-to-the-pi).

## What the helper does

Run it on the development host from `ros2/`. It builds the workspace in an
ARM64 Docker container using QEMU and writes the result to `install_pi4/`.
It does not start ROS on the Pi or transfer files to it.

The host needs Docker with Buildx and ARM64 binfmt support. Install the
emulation handler once if required:

```bash
docker run --privileged --rm tonistiigi/binfmt --install arm64
docker run --rm --platform linux/arm64 alpine uname -m
```

The second command should print `aarch64`.

## Build commands

First run, including dependency installation:

```bash
./deploy/build_and_deploy_pi4.py --skip-deploy --first-run
```

Later builds can reuse the image and skip dependency installation:

```bash
./deploy/build_and_deploy_pi4.py --skip-deploy
```

Build selected packages only:

```bash
./deploy/build_and_deploy_pi4.py \
  --packages-select astro_sensor \
  --skip-deploy
```

If dependencies or the Docker image need refreshing:

```bash
./deploy/build_and_deploy_pi4.py \
  --clean --rebuild-image --install-deps --skip-deploy
```

`--clean` removes this helper's `build_pi4/`, `install_pi4/`, and `log_pi4/`
outputs. Avoid broad Docker prune commands; they can remove caches or images
used by other projects.

## Supported robot deployment

Use the maintained Makefile workflow from the development host:

```bash
make -C ros2 deploy \
  PI=pi.local PI_USER=ubuntu ROBOT_MODEL=waffle ROBOT_NAMESPACE=robot1
```

The host builds and transfers the ARM64 image. The Pi runs it with Docker; it
does not compile the ROS workspace. See [Pi setup](../docs/PI_SETUP.md) for
the host prerequisites and device configuration.
