# Robot deployment troubleshooting

This guide assumes a deployment from the desktop's `ros2/` directory to
`pi@pi.local`, using the default image and remote directory. `pi` and
`pi.local` are examples: substitute your own SSH username and hostname or IP
address. `pi.local` requires working mDNS. Substitute your own `IMAGE` and
`REMOTE_DIR` if they differ. Complete
[Pi setup](PI_SETUP.md), including the device rules, before testing hardware.

**Safety:** secure or lift the wheels before starting or restarting the robot.
The Dynamixel driver enables motor torque. These checks do not command motion.

## 1. Check deployment and service status

### ARM64 image build: OpenSSL or QEMU errors

The image build passes explicit OpenSSL library paths when configuring
`astro_dynamixel_odometry`, matching the existing micro-ROS agent build.
This addresses CMake reporting missing OpenSSL libraries even though
`libssl-dev` is installed.
If the log also reports a QEMU segmentation fault, that is a separate emulation
failure; this search path does not prevent or repair emulator crashes. Check
the complete build log and ARM64 emulation setup before retrying. `make
setup-buildx` installs host-wide ARM64 binfmt handlers, so use it only if
appropriate for the host and its other workloads. For a lower-concurrency
retry, use `make build BUILD_JOBS=2 PARALLEL_WORKERS=2`.

On the **desktop**:

```bash
ssh pi@pi.local 'docker info && docker compose version'
ssh pi@pi.local \
  'docker compose -p astro -f ~/astro-robot/docker-compose.yml ps -a'
make logs PI=pi.local PI_USER=pi
```

The `ros` service should be running, not restarting or exited. Logs should show
the expected nodes starting without device or process-death errors. Press
Ctrl+C to stop following logs; this does not stop the robot. A running
container does not prove that every node or device is working.

If `docker: command not found` appears during `make ship`, install Docker
Engine and the Compose plugin **on the Pi** using the
[Ubuntu instructions](https://docs.docker.com/engine/install/ubuntu/) or
[Debian/Raspberry Pi OS instructions](https://docs.docker.com/engine/install/debian/).
After installation, run `sudo usermod -aG docker pi` on the Pi, substituting
your SSH username for `pi`, then log out and reconnect. Docker group membership
grants root-equivalent access. Check that
`ssh pi@pi.local 'docker info && docker compose version'` works before
retrying `make deploy PI=pi.local PI_USER=pi` on the desktop.

If SSH fails, check the address and login with `ssh pi@pi.local`. If Docker
reports permission denied, reconnect after the group change and check `id` on
the Pi. If it cannot connect to the Docker daemon, check
`sudo systemctl status docker` on the Pi. If image loading fails for lack of
space, check `df -h` on the Pi, including the filesystem holding Docker's data;
the built image is large. Do not remove images or data without checking what
else uses them.

### Image transfer appears stuck

The `make ship` pipeline saves the image on the desktop, compresses it with
`gzip`, sends it over SSH, then decompresses and loads it into Docker on the
Pi. It does not compile on the Pi. The pipeline normally shows no progress
until `docker load` finishes; compression, network speed, and Pi disk writes
can all make this slow.

Leave it running and check from **another desktop terminal**:

```bash
docker image ls astro:humble-arm64
ps -eo pid,stat,etime,pcpu,args | grep -E '[d]ocker save|[g]zip|[s]sh pi@'
ssh pi@pi.local 'df -h; ps -eo pid,stat,etime,pcpu,args | grep -E "[g]zip|[d]ocker load"'
```

The image listing is the desktop's uncompressed image size, not the number of
bytes sent. The process list can indicate whether transfer processes still
exist, but does not by itself prove progress. Check disk activity and network
traffic with tools available on the respective machines. On success, expect
`Loaded image: ...`; `make deploy` then copies Compose and starts the service.
Do not start a second deploy while the first is running. If it has genuinely
failed or must be interrupted, inspect the error and retry deployment; an
interrupted load may leave partially downloaded image data on the Pi.

To confirm the Pi and loaded image are ARM64, run on the **Pi**:

```bash
uname -m
docker image inspect astro:humble-arm64 --format '{{.Os}}/{{.Architecture}}'
```

Expect `aarch64` and `linux/arm64`, respectively. Substitute the image tag if
you deployed a different one.

## 2. Inspect ROS inside the container

On the **desktop**, open a shell in the running service:

```bash
make shell PI=pi.local PI_USER=pi
```

In the **container shell**, source ROS explicitly: `docker compose exec`
starts a new process and does not run the image's entrypoint.

```bash
source /opt/ros/humble/setup.bash
source /ws/install/setup.bash
echo "ROS_DOMAIN_ID=$ROS_DOMAIN_ID RMW_IMPLEMENTATION=$RMW_IMPLEMENTATION"
ros2 pkg list | grep -E 'robot_bringup|dynamixel|sllidar|realsense|depthai|micro_ros_agent'
ros2 node list
ros2 topic list
```

## 2a. Restart the container or a ROS node

The service name is `ros` in the `astro` Compose project. Secure or lift the
wheels before starting or restarting it.

From the **desktop**:

```bash
make stop PI=pi.local PI_USER=pi
make start PI=pi.local PI_USER=pi
make restart PI=pi.local PI_USER=pi
make logs PI=pi.local PI_USER=pi
```

From the **Pi host**:

```bash
cd ~/astro-robot
docker compose -p astro -f docker-compose.yml ps -a
docker compose -p astro -f docker-compose.yml logs --tail=200 ros
docker compose -p astro -f docker-compose.yml stop ros
docker compose -p astro -f docker-compose.yml start ros
docker compose -p astro -f docker-compose.yml restart ros
docker compose -p astro -f docker-compose.yml exec ros bash
```

To kill and restart one process inside the container:

```bash
make shell PI=pi.local PI_USER=pi
```

Inside the container:

```bash
source /opt/ros/humble/setup.bash
source /ws/install/setup.bash
ros2 node list
ps -eo pid,ppid,stat,cmd | grep -E '[m]icro_ros_agent|[s]llidar_node|[a]stro_ros_odometry'
kill <PID>
ros2 node list
```

Killing a node process does not make the container relaunch that node. For a
deterministic recovery, leave the shell and restart the complete container:

```bash
exit
make restart PI=pi.local PI_USER=pi
```

An intentionally stopped or crashed node can be started separately only when
you use the matching package executable and launch arguments, and no duplicate
copy is already running.

The defaults are domain `10` and `rmw_cyclonedds_cpp`. Check logs if an expected
node is missing; a package being installed does not prove its node started.
If another machine cannot see topics, verify matching domain and middleware
configuration, network connectivity, and firewall/multicast settings. Topic
discovery and receipt are separate checks.
The micro-ROS agent uses Fast DDS even with Cyclone ROS nodes. Confirm that the
firmware reaches the agent and that its topics are received across the DDS
boundary. Stop the ROS CLI daemon with `ros2 daemon stop` after switching RMWs.

### micro-ROS agent not receiving firmware

If a desktop agent receives firmware messages but the Pi agent does not, the
firmware may still be configured to contact the desktop. On the Pi, use
`ip -4 -br addr` to find its IPv4 address reachable from the board's Wi-Fi
network. On the desktop, check `CONFIG_MICROROS_AGENT_IP` in
`firmware/zephyr/app_microros_node/local.conf`: it must be that Pi address,
not the desktop or a Docker bridge address. Check that
`CONFIG_MICROROS_AGENT_PORT` matches the Pi agent's `MICROROS_UDP_PORT`
(default `8888`). Follow the [firmware configuration instructions](../README.md#configure-the-firmwares-agent-address),
then rebuild and reflash if either setting changes.

Check the agent startup output with `make logs PI=pi.local PI_USER=pi` on the
desktop. A failed firmware deployment stops the service but prints its recent
logs; don't restart it until the robot is secured and the failure is understood.
If the address and port match, also check board Wi-Fi connectivity, firewall
rules, and whether another process on the Pi already owns the UDP port.

Compose sets Cyclone DDS `DontRoute` to `true` for same-subnet communication.
This excludes off-subnet advertised addresses, such as a desktop's Docker
bridge address that also exists locally on the Pi. If DDS must communicate
across routed networks, remove or revise this setting in `docker-compose.yml`
and verify discovery and message delivery before restarting the robot.

Still in the **container shell**:

```bash
ros2 topic info -v /odom
ros2 topic info -v /scan
timeout 15s ros2 topic echo --once --qos-reliability best_effort /odom
timeout 15s ros2 topic echo --once --qos-reliability best_effort /scan
```

Each `echo` should print a live message. A timeout (exit status 124) means no
message arrived in that interval; check publishers, QoS, logs, and hardware.
An `/odom` message alone does not establish that the motors are functioning:
check the Dynamixel node and its logs as well. Use `exit` to leave the shell.

## 3. Check devices

On the **Pi host**, verify the symlinks and their targets:

```bash
ls -l /dev/dynamixel /dev/dynamixel_u2d2 /dev/rplidar /dev/ttyACM0
ls -l /dev/serial/by-id/
```

Missing paths indicate absent devices, wrong or uninstalled udev rules, or
different device names. Inspect the connected devices and compare the actual
IDs with the [udev instructions](PI_SETUP.md#persistent-device-names).
Confirm the same paths exist inside the container. The Dynamixel driver uses
`/dev/dynamixel_u2d2`, the lidar defaults to `/dev/rplidar`, and micro-ROS
defaults to `/dev/ttyACM0`; the latter is not a confirmed persistent path.
Confirm the actual micro-ROS device and configure `microros_dev` if needed.

Check the logs for Dynamixel motor IDs, port and baud errors; for the lidar,
check port, baud rate and scan-mode errors. `/scan` should publish live data.
Persistent names and messages alone do not verify motor IDs or safe motion.

For RealSense, inside the **container shell**:

```bash
rs-enumerate-devices
ros2 node list
ros2 topic list | grep camera
```

The camera should be detected, with its node and expected topics visible.
Enumeration can be affected by another process using the camera. The default
robot launch disables RealSense depth and infrared streams, so don't expect
depth topics from that configuration. Check USB connection, host udev rules,
and launch logs if detection fails.

### OAK-D Lite camera

The deployed service does not start OAK by default. Secure the robot and
redeploy from the desktop:

```bash
make deploy PI=pi.local PI_USER=pi ENABLE_OAK=true OAK_CAMERA_MODE=rgb
make logs PI=pi.local PI_USER=pi
```

Use `OAK_CAMERA_MODE=rgbd` for stereo depth. The variables also work with
`FLASH_FIRMWARE=1`. Keep the same settings on subsequent deployments and
overlay operations. A container restart does not apply new launch arguments.

In the sourced container shell, check the component node, its actual publisher,
and live images (default name and namespace shown):

```bash
ros2 node list | grep oak
ros2 topic list | grep oak
ros2 topic info -v /oak/rgb/image_raw
timeout 20s ros2 topic hz /oak/rgb/image_raw
```

The driver is a component, normally named `/oak`, in an `oak_container`, not
a node named after the package. A listed topic does not prove images are
arriving: check publisher count, endpoint QoS, and the measured rate (the
Humble `hz` command subscribes with sensor-data QoS). If the
node or frames are missing, inspect the launch logs for DepthAI/USB errors,
check the camera's USB connection and power, and ensure no other process owns
it. Check in the Pi container first; if that works but a desktop viewer does
not, check its ROS domain, DDS connectivity, topic selection and QoS. For RViz,
add an Image display, select the image topic, and use compatible QoS (try
Best Effort). Use `ros2 topic list` if the camera name was customized.

For a standalone diagnostic, first stop the deployed OAK driver or deploy with
`ENABLE_OAK=false`, then run `ros2 launch astro_oak_d_lite
rgb_stereo_smoke.launch.py camera_mode:=rgb` in a sourced container shell.
Never run two drivers against the same camera.

## 4. Collect useful diagnostics

Capture the service status and recent logs on the **Pi**:

```bash
docker compose -p astro -f ~/astro-robot/docker-compose.yml ps -a
docker compose -p astro -f ~/astro-robot/docker-compose.yml logs --tail=200 ros
```

Include the failing command, its complete error, relevant node/topic names,
and whether the device paths exist on the host and in the container. Review
logs for sensitive information such as addresses and serial numbers before
sharing. A hardware-disabled ARM64 emulation test previously showed the
existing `ros_time` node requiring SIGKILL during shutdown; this has not been
confirmed on the Pi and may be relevant if shutdown or restart hangs.
