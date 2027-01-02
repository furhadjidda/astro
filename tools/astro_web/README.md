# Astro Fleet Console

Astro Fleet Console is a local operator interface for building, deploying, and
observing the Astro robot. It is intentionally bound to `127.0.0.1` by the
default run command because it does not provide user authentication.

The console is optional and does not replace robot setup. For a first
deployment, complete [Getting started](../../docs/01-getting-started.md) to
prepare the host and Pi, configure firmware, and verify the robot. Use this
guide to run the console and operate its features.

## What it provides

- **Robot tabs**: connect to several robots at once from saved profiles or
  manually entered targets, each with its own telemetry, versions, serial
  monitor, ROS logs, ROS graph, Modes and RTAB-Map views.
- **Build and deploy**: run the repository deployment targets, flash Zephyr
  firmware over USB, start/stop/restart the robot container, and follow live
  output.
- **Progress feedback**: build, upload, flash, and startup output is parsed into
  a phase, an indeterminate activity indicator, or a percentage when the tool
  reports one.
- **ROS 2 inspection**: list nodes and typed topics, inspect topic metadata,
  measure publish rate, and echo one message.
- **Serial monitor**: start and stop a read-only stream of the RAK's USB
  serial output through each robot's Pi, saved to timestamped local logs.
- **ROS container logs**: independently start and stop a live container log
  viewer, save sessions locally, and download saved logs.
- **Workstation modes**: run laser mapping or saved-map Nav2 navigation in a
  Jazzy Distrobox, save named maps, and inspect mode output.
- **Deployment profile**: configure the robot host/IP, SSH user, robot model,
  RAK firmware device, lidar, transport, ports, ROS domain, OAK-D mode, and
  RealSense D455.
- **Robot health**: read CPU load, disk usage, memory, temperature, and uptime.
- **Diagnostics dashboard**: view ROS diagnostic components grouped by robot
  namespace, with health levels, resource usage bars, and IMU history.
- **Software versions**: show the local console version and query the running
  Pi container and RAK firmware independently for each connected robot.
- **Firmware configuration**: edit values from
  `firmware/zephyr/astro_mcu_software/local.conf.example` and write the ignored
  `local.conf` in this checkout's firmware application directory.
  Existing files are backed up to `local.conf.bak`.

## Start the console

From the repository root:

```bash
cd tools/astro_web
python3 -m pip install -r requirements.txt
python3 -m uvicorn app:app --host 127.0.0.1 --port 8000
```

Open <http://127.0.0.1:8000>.

**Exit** stops any console-owned workstation mode, all log viewers and the local
console server after confirmation. It does not stop Pi bringup. Wait for or cancel a running
job first. Start the console again with the command above.

The host needs:

- SSH key authentication to the configured robot (`BatchMode=yes` is used).
- `make`, `just`, Docker Buildx, and the repository's normal build tools.
- Passwordless `sudo` for the configured SSH user only if the reboot/shutdown
  API is used; the interface has no power buttons.

## Operator workflow

### Connect to robots

Open **Robots** and either select a saved profile and choose **Connect saved
profile**, or open **Enter a target manually** and give the name, host, SSH
user, model, namespace, ROS domain and serial device. Connecting checks SSH
access and captures those values for that connection. It does **not** load the
profile: the deployment target, `local.conf` and saved profiles stay unchanged,
and later profile edits do not affect an open connection.

Each robot gets a tab showing its state:

| State | Meaning |
|---|---|
| Connected | The last SSH telemetry query succeeded. ROS, firmware, cameras and navigation may still be unhealthy. |
| Unavailable | The last SSH query failed; the reason is shown. It is retried every 30 seconds. |
| Disconnected | The connection ended, for example because the console restarted or another page took it over. Existing output stays readable; choose **Reconnect** or **Close tab**. |

Switching tabs leaves serial and ROS log viewers running, and each robot keeps
its own output. A host, or a Raspberry Pi reached under another name, can have
only one connection. The tab warns when the running container's model differs
from the connection, or when two robots share a namespace and ROS domain.

The connection's ROS domain is used for workstation modes. **ROS 2** and
**Diagnostics** run inside the robot's container and use the domain it was
deployed with. They can include any other robot visible in that domain, so
they are not proof of isolation.

**Disconnect** stops that robot's viewers and reports cleanup problems without
affecting other robots. It is refused while the robot owns a workstation mode;
stop the mode first.

Closing or reloading the page stops its viewers and releases its robots;
connect again afterwards. If a robot owns a running mode, the mode and that
connection are kept instead: open **Robots** and choose **Reattach** under
**Other console connections**. Reattaching also takes over a connection that is
open in another page, stopping that page's viewers. The browser shows its own
generic warning before leaving, which it may skip. Closing cannot be prevented,
and cleanup after a crash, forced termination or network failure is best effort
and may be delayed. Connections are held in memory and are lost when the
console restarts.

If connecting reports that console scripts are outdated or failed to load, hard
reload the page (Ctrl+Shift+R). If it still fails, ensure the console server is
running the current code. Before restarting it, stop any running workstation
mode and account for connected robots. After reloading, check **Other console
connections** for a connection from an earlier failed attempt and reattach or
disconnect it as appropriate.

**Deploy** and firmware actions are independent of the robot tabs. They always
use the target named at the top of the **Deploy** page.

### Workstation mapping and navigation

**Navigation is currently for wheels-lifted bench testing only.** Its
footprints, speeds, acceleration and braking are provisional and have not been
validated on the assembled robot. Measure all attachments and calibrate the
robot before floor operation. Keep an independent hardware stop available. The
console, Nav2 collision monitor and motor watchdog are not emergency stops.

Start the console on the workstation, not the Pi. You can run it on the host
or inside the selected Jazzy Distrobox (the UI defaults to `jazzy`). When the
console is already inside a Distrobox, select that same box in the UI; to use
a different box, start the console on the host. The workstation needs ROS
Jazzy, Cartographer, Nav2, RViz, Cyclone DDS and this checkout's built
`ros2/install/setup.bash`; a host-run console also needs `distrobox`.
Build `astro_cartographer` and `astro_slam` in the box after changing those
packages. Entering the box from the checkout root must expose the same checkout,
and the workstation's `~/.local/share/astro` must be visible at the same
absolute path inside it. Maps use the host home directory even when the console
is started inside a Distrobox. Launch the console from a graphical desktop
session that permits RViz to open in the Distrobox.

1. Start the Pi's normal robot bringup and connect to the robot with the correct
   model, namespace and ROS domain. Stop any separately started Cartographer or
   Nav2 stack in that domain first.
2. In that robot's tab, open **Modes**, enter the Distrobox name and select **Start mapping**.
   Cartographer uses scan and odometry; the IMU checkbox instead selects
   `astro_slam` with its Madgwick filter. Drive using a separate teleoperation
   tool and inspect RViz. The console does not drive the robot while mapping.
3. While mapping is running, enter a unique map name containing only letters,
   digits, `_` or `-`, then select **Save map**. YAML and PGM files are stored
   in `~/.local/share/astro/maps/<name>/`. The save captures an occupancy grid,
   not a Cartographer `.pbstream`; it cannot resume a Cartographer session.
   Existing names are never overwritten. An interrupted or failed save leaves
   its directory in place, is not listed as a complete map, and reserves the
   name; inspect and remove that specific incomplete directory before reuse.
4. Stop mapping. For bench testing, lift the wheels, provide an independent
   stop, select a saved map and inspect its preview, acknowledge the warning,
   and start navigation.
   In RViz promptly select **2D Pose Estimate**, then click and drag at the
   robot's actual position and heading on the map. Wait for localization and
   confirm the scan and robot pose align with the map before setting a goal.
   Stop the mode when finished; closing navigation's RViz also shuts down that
   launch.

If RViz reports `Frame [map] does not exist`, AMCL may still be waiting for
the initial pose even though the saved map is visible. The navigation lifecycle
can time out while waiting for that transform. Stop and restart navigation,
then set **2D Pose Estimate** promptly. If the error remains, check the mode
output and the scan, odometry and TF chain before trying to navigate.

On **Modes → Mode parameters**, edit and save settings before starting a mode.
Starting a mode also saves the displayed values. Settings are remembered per
robot model in `~/.local/share/astro/mode_parameters.json`, so robots of the
same model share them, and are read-only while a mode is starting, running or stopping. The displayed values are the
launch settings captured at start, **not** live ROS parameter readings or
measured robot speeds. The navigation controls cover linear/angular speed and
acceleration limits, progress-checker distance/time and goal position/angle
tolerances. Mapping controls set occupancy-grid resolution and publishing
period; they do not tune Cartographer's scan matcher.

The bench configuration uses provisional circular radii of 0.15 m (Burger) and
0.25 m (Waffle). Before any settings are saved, the speed limits default to the
full keyboard-teleop maxima: 0.22 m/s and 2.84 rad/s for Burger, 0.26 m/s and
1.82 rad/s for Waffle. The UI does not accept higher speed limits. The default
acceleration limits are 0.2 m/s² and 0.5 rad/s²; these are not specified by
teleop. The limits apply to the controller and velocity smoother, and the same
angular speed and acceleration limits also apply to recovery spins. Docking
linear speed is capped at the lower of 0.1 m/s and the chosen linear limit.
The speed limits are ceilings, not speed requests. The default progress checker
requires 0.5 m of displacement within 10 seconds: at a constant 0.04 m/s the
robot covers at most 0.4 m in that time on a straight path, so this setting can
cause progress failures even when the robot is moving. Account for turns and
acceleration when tuning it.
Combining independent linear and angular maxima may still request a wheel speed
above the motor's calculated no-load speed. Tested manual speeds do not
establish safe autonomous speeds, braking or obstacle clearance.
These settings remain for wheels-lifted bench testing, not validated operating
limits; see [navigation geometry notes](../../ros2/src/astro_navigation/README.md).

Each mode session automatically saves workstation launch output and map-save
output to a timestamped log in `~/.local/share/astro/mode_logs/`, including the
start configuration. The directory is created with mode 0700 and log files with
mode 0600. The on-screen console is limited to recent output, but the file is
not truncated. Use **Saved mode logs → Refresh saved logs** to download a log;
stop the mode first to get the complete session. An interrupted or failed write
can leave a partial log, and logs can contain sensitive data. ROS container
logs on the Pi are collected separately via **ROS Logs**.

Only one workstation mode or RTAB-Map session can run across all robots. It
belongs to the robot tab that started it: other tabs name the owner and cannot
stop it or save its map. Saved maps are shared by all robots, so check that a
map suits the robot before navigating.

The mode captures the robot connection and Distrobox name at start. “Running” indicates
that the launch process started, **not** that all ROS nodes are healthy or
ready. Watch the output and verify the ROS graph, TF, localization and map.
The console prevents multiple console-owned workstation modes using a lock;
it cannot prevent a separately launched stack. Nav2 uses root-level ROS node
names, `/map`, and goal interfaces, but the selected robot's namespaced scan,
odometry, TF frame IDs and `cmd_vel`. Do not run another Nav2 stack, another
root `/map` publisher or competing map-to-odom broadcaster in the same domain.

On mode stop, the container-side supervisor stops its ROS process group; for
navigation it also attempts to publish a zero `Twist` to the captured robot
namespace. A warning is shown if this request fails; Exit remains open on the
first warning so the operator can check the robot. It does not confirm motor
stoppage, and Pi drivers stay running. The supervisor also observes console
process loss through its input pipe and requests shutdown; this was tested with
a harmless child process. Container failure, forced termination, communication
loss, power loss or a failed motor write can defeat software shutdown. Verify
the robot is stopped independently. See the [driver safety notes](../../ros2/src/astro_dynamixel_odomtery/README.md#command-loss-and-encoder-failures).

### RTAB-Map RGB-D tab

The **RTAB-Map** tab starts and stops the workstation RGB-D launch using the
robot tab's namespace and ROS domain, and the same single-mode lock as **Modes**. It
does not start or deploy robot bringup. Install `ros-jazzy-rtabmap-ros` in the
selected Jazzy Distrobox, build the workspace, and start the robot's RGB-D
camera and verified odometry first; see the [SLAM guide](../../docs/slam.md).

Select the Distrobox, camera profile (`D455` or OAK-D Lite), odometry source,
image transport and a session name, then select **Start RTAB-Map**. Wheel odometry is the
default; before selecting visual odometry, ensure it will not compete with an
existing odometry TF publisher. The **Publish robot odometry TF** deployment
setting defaults on; saving it does not change the running robot, and deploying
it off leaves no odometry TF until another source publishes one. Stop visual
odometry before restoring wheel TF. Follow the
[switching procedure](../../docs/slam.md#switch-odometry-tf-ownership).
Stop other map-to-odom broadcasters and verify
registered depth, camera mount TF, timestamps, QoS and bandwidth on the robot.
The launch and hardware integration remain experimental.

Image transport defaults to **Raw**. To reduce network traffic, select
**Compressed RGB + depth** after installing `ros-jazzy-compressed-image-transport`
and `ros-jazzy-compressed-depth-image-transport` in the selected Distrobox.
The robot must publish the selected RGB topic's `/compressed` and registered
depth topic's `/compressedDepth` streams. Compression adds encoding work on the
robot and decoding work on the workstation; measure bandwidth, CPU, timing and
mapping quality rather than assuming improvement. Missing plugins or streams
are not replaced with raw data. Check the mode output if images do not arrive.

The database path is
`~/.local/share/astro/rtabmap/<namespace>/<session>.db` on the workstation
and is shown in the tab. Robots with the same namespace share this directory.
Reusing the same name reopens and modifies the same
database; choose a different name for a separate session. The console does
not delete existing databases. RTAB-Map output is displayed in the tab and
automatically saved to the shared `mode_logs` directory described above; use
**Saved mode logs** there to download it. Stop the mode for the complete log.
“Running” means only that the launch process started, not that mapping or
camera input is healthy.

### 1. Configure the target

![Deploy page showing the grouped deployment profile and console version](docs/images/deploy-current.png)

The screenshots in this guide use example values and simulated responses;
they do not show a live robot or an actual deployment. Configure and save the
target profile, prepare Buildx on the host if needed, then build and deploy.
Flashing firmware during deployment is optional.

Open **Deploy**, enter the robot host/IP and SSH user, choose the robot model,
choose the connected RAK firmware device (**RAK19001** or **RAK19007**),
then review the transport, ports, ROS domain, and sensors.
The ROS namespace defaults to `robot_waffle_1` for Waffle or
`robot_burger_1` for Burger and follows model changes while it still contains
the previous default. The namespace remains editable for custom setups.
Images beside the robot model and firmware selectors reflect the current
profile selections.
Related settings are grouped under **micro-ROS**, **LiDAR**, **OAK-D camera**,
**RealSense camera**, and **Firmware**.
The console always builds from its own checkout, uses its
`firmware/zephyr/astro_mcu_software` directory, deploys to `~/astro-robot`
on the Pi, and does not pass extra make variables. Use the
[CLI workflow](../../docs/01-getting-started.md#3-deploy-ros-2) if different
paths or build options are required.
Select **Also flash Zephyr firmware** when the deployment should include the
firmware step. Both deployment flashing and **Flash firmware via USB** build
with the selected robot model's RAK overlay and configuration.
Click **Save profile** before running an action. Console deployment does not
enable Foxglove. Existing profiles retain the former setting, and the console
warns when it was enabled. For Foxglove, use the separate
[ROS/CLI deployment workflow](../../ros2/README.md#foxglove-bridge).

Older active settings and saved profiles may contain custom repository,
firmware, remote directory, or make options. The console warns that these
values are ignored; it does not migrate deployments from another Pi directory.
Check the target before starting or stopping services. Saved profile snapshots
remain unchanged until explicitly replaced.

To keep settings for multiple robots, enter a **Profile name** and choose
**Save named profile**. The saved-profile list shows the name followed by the
robot model and ROS namespace. Saving the same name, model, and namespace
again asks before replacing that snapshot. Select a saved profile and choose
**Load selected profile** to replace the current deployment settings. Connected
robots are not affected. Loading asks for confirmation because unsaved form
changes will be lost. Named profiles are separate snapshots: ordinary saves and
deployment actions update the active settings but do not update a snapshot.
Choose a saved profile and select **Delete selected profile** to remove that
snapshot; this does not change the active deployment settings.
Named snapshots also include the firmware configuration values, including unsaved edits.
If the firmware configuration has not been opened, the values come from this
checkout's `local.conf` (or its example). Loading a snapshot restores
`local.conf` in this checkout, backing up an existing file to
`local.conf.bak`. Older profiles without firmware values leave that file alone;
save them again to include firmware values.

Snapshots persist in the Git-ignored `profiles.json` beside `settings.json`;
they are not synchronized between console installations. Wi-Fi credentials
are stored there **unencrypted**, with file permissions restricted to the
console user. Do not share or commit this file.

The console restricts newly written `local.conf` and its backup to the console
user. Both names are Git-ignored in this checkout, but other repositories may
not ignore them; the console warns if either is not ignored. Existing files or
backups created before this protection may already be staged or readable by
other users. Check their Git status and permissions, and protect them before
sharing the checkout. Never share or commit either file.

To deploy with a RealSense D455 on either Burger or Waffle, select
**Enable RealSense D455** under **RealSense camera** and choose
**RealSense camera mode**: `rgb` for the existing RGB-only feed or `rgbd`
for RGB and depth aligned to color. Then select **Build & deploy**.
It defaults off for new and existing profiles and passes `ENABLE_REALSENSE`
and `REALSENSE_CAMERA_MODE` through both normal and firmware deployments.
The mode defaults to `rgb` for existing profiles. The camera profile is
424x240/15 FPS color and 480x270/15 FPS depth; the IMU remains disabled. RGB-D alignment, mount TF, rates,
and network performance still require validation on the actual robot.
OAK-D remains independent; uncheck **Enable OAK-D** for a D455-only robot.
Changing camera options requires deployment; restarting alone does not apply them.

The lidar selector currently passes `LIDAR_MODEL` to `make`, but the Makefile
does not forward that value to the Pi's Compose invocation. A1 users must
adapt deployment as described in [Robot models](../../docs/robot-models.md);
do not assume choosing A1 here changes the running driver.

### 2. Build and deploy

![Actions panel showing a simulated build, progress, and elapsed time](docs/images/deploy-console.png)

Use **Build & deploy**. The action panel shows the current phase and follows
the command output. The elapsed timer runs from job start until completion,
failure, or cancellation.
The progress bar is determinate when BuildKit, rsync,
esptool, or another command emits a percentage; otherwise it animates while
the current phase is active. **Cancel job** stops the local command and its
process group, escalating if necessary. A remote command already started over
SSH may continue on the Pi; inspect the robot and deployment state before
retrying, especially after an interrupted flash.

#### Quick deploy for small code changes

In the Actions panel:

1. **Set up quick deploy (full build)** runs `make overlay-init` to build and
   deploy a full baseline once.
2. After editing code, select the **Changed ROS 2 package**, then click
   **Quick deploy package** (`make overlay-deploy`). It builds that package and
   packages that depend on it, retains earlier quick-deployed packages, and
   restarts the ROS service. Deploy one package at a time.
3. **Undo quick deploys** (`make overlay-reset`) restores the baseline.

Completed setup is saved in `ros2/.overlay/` and detected automatically when
the console reopens; exiting the UI does not require another setup. The panel
distinguishes an unfinished setup from one that was never started. A partial
snapshot is not a usable baseline: setup must finish its image verification
and dependency fingerprint export before quick deploy can be enabled.

These actions use the saved deployment profile. Set up again after changing
`package.xml`, adding a package, changing the Dockerfile, Compose file, udev
rules, `astro.repos` or deployment profile, or a **Build & deploy** that changes
the image. Quick deploy updates ROS 2 only; use the firmware actions for firmware
changes. Baseline compatibility errors appear in the job log.

### 3. Verify the robot

Connect to the robot under **Robots**, open **Telemetry** and select **Refresh
telemetry**. Confirm CPU, memory, disk, temperature, and uptime. Use **ROS 2** to
refresh the graph and select a topic
for info, rate, or a one-message echo.

Open **Diagnostics** to see every component received on `/diagnostics`, grouped
by namespace. **Data source** selects which Pi relays them: the deployment
profile target (the default) or a connected robot. The source is always named
on the page and does not follow the selected robot tab; if a source robot
disconnects, choose another one. Its ROS container must be running, and it also
relays other robots it discovers in the same ROS domain. Unrecognized or unnamespaced statuses appear
under **Unassigned**. CPU, memory, and disk percentages are shown as bars;
other diagnostic values are listed with each component. IMU charts show
acceleration magnitude and angular speed from diagnostic messages, not raw IMU
samples. The console streams diagnostics over SSH from page load and identifies
the connected target. Changing the source, or the deployment target while it is
the source, restarts the stream and clears chart history; reloading also clears it. Components not seen for
15 seconds are marked stale.
Firmware cards also show the Pi watchdog's last reported age since it received
that firmware diagnostic, along with how old the watchdog update is. A card
with **NO DATA** means no firmware diagnostic has arrived in this browser
session; the watchdog can still provide its age after a page reload. The age is
unavailable until the Pi watchdog has received the source, and resets if the
diagnostics node restarts. A stale watchdog cannot provide a current age. Missing
diagnostics can indicate a firmware, transport, or relay problem; they do not
prove that firmware stopped publishing. Connection errors are shown on the page.

Each robot tab displays the model configured in its running container and the
running Pi and RAK versions; the header shows only the console version. The
model is not inferred from the connection or detected from physical hardware.
Values refresh on connecting, after deployment jobs, and every 30 seconds.
The reason for an unknown value is listed under **Telemetry**, which also shows
the corresponding image when the running model is known. A disconnected board, older firmware, a stopped
container, or a failed query is shown as unknown. A development overlay is
also shown as unknown because it modifies the base Pi image.

Versions of the deployment target can also be queried from the local console API:

```bash
curl http://127.0.0.1:8000/api/robot/versions
```

The current firmware publishes `/<robot-namespace>/astro/firmware_version`
every second. The query expects one firmware publisher per robot namespace;
multiple RAK boards must use separate namespaces. Direct USB flashing uses the
namespace in the deployment profile.

### Assign release versions

Edit [`VERSION`](VERSION) for the console, [`../../ros2/VERSION`](../../ros2/VERSION) for the Pi image and
[`../../firmware/zephyr/astro_mcu_software/FIRMWARE_VERSION`](../../firmware/zephyr/astro_mcu_software/FIRMWARE_VERSION)
for the RAK firmware. Each file must contain one `MAJOR.MINOR.PATCH` version;
change it when preparing a release. Versions
are not incremented automatically. Restart the console to pick up its version.
Build and deploy the Pi image or rebuild and
flash the RAK respectively; editing the files alone does not change what a
running robot reports. Deploying without the flash option does not update the
RAK firmware. The existing firmware build ID remains a separate identifier used
to verify firmware deployments.

### 4. Generate firmware configuration

![Firmware subsection expanded to show example local.conf settings](docs/images/firmware-current.png)

Under **Deploy → Firmware**, open **Firmware configuration (local.conf)**,
enter the micro-ROS agent and Wi-Fi values, and choose **Write local.conf**.
The UI writes the file from the example template and
reports whether Git ignores it. Rebuild and reflash firmware after changing
these settings. Never commit Wi-Fi credentials.

### Monitor RAK serial output

Connect to the robot under **Robots**, then open **Serial** in its tab. Enter the
device path as seen on the Pi and the same baud rate used in Minicom; the
initial device comes from the connection and the baud defaults to
115200. The monitor uses 8 data bits, no parity and one stop bit. It requires
Python 3 on the Pi and permission for the SSH user to open the serial device.
Click **Start monitor**, then **Stop monitor** when finished. **Clear output**
clears the browser display, which retains at most 200,000 characters and 5,000
lines. Like Astromon, the
display colors lines containing `err` red, `dbg` cyan, and `inf` yellow, in
that priority order. Drag the bottom of the output area to resize it. Scroll
up to pause automatic following; scroll back to the bottom to resume. Older
output is still discarded at the display limits while following is paused.

Each session also writes a timestamped UTF-8 `.log` file under
[`serial_logs/`](serial_logs/) on the computer running this console, not on the
Pi. Files survive console restarts and are Git-ignored, with newly created
directories restricted to the console user and files created with mode 0600.
The header records the UTC start time, target, device and baud rate; the rest
contains the received serial text, including any original ANSI color codes.
Each received chunk is flushed before being displayed. Logging failures stop
the monitor and appear as errors; logs may be partial after a failure.

Use **Saved serial logs → Refresh saved logs** to download a previous session.
The newest 100 files from all robots are listed with their target; older files remain in the directory. Stop
monitoring before downloading a complete session. **Clear output** does not
erase the log. Logs are not rotated or automatically deleted: monitor disk
space and remove unwanted files manually. They can contain sensitive data;
review them before sharing. Browser display limits do not truncate the log.
Only output received while this monitor is running is recorded.

This is a read-only monitor, not Minicom: it neither starts or stops an
existing Minicom process nor sends input to the board. Close Minicom and any
other reader first. Never open a serial device that is in use by micro-ROS or
another robot process; the monitor cannot reliably detect all existing users.
Opening the port may reset the board. Stop monitoring before flashing.

One serial monitor can run per robot, and two viewers cannot open the same
device on one host. Switching robots or console tabs leaves it running; stopping
it, disconnecting the robot, closing the browser tab, or using **Exit** requests
release of the port. The target is fixed for the connection, so changing
profiles does not move an active stream. A lost connection also causes the remote
reader to stop after missed heartbeats, but cleanup after a crash or network
failure is best effort and may be delayed. Confirm the port is free on the Pi
before reconnecting or flashing. Serial output may contain sensitive data;
avoid sharing it inadvertently.

### Monitor ROS container logs

Open **ROS Logs** in a robot's tab and choose **Start logs**. The console follows
that Pi's Compose project `astro`, service `ros`, using the deployment directory
`~/astro-robot`. It includes the last 100 log lines and then follows new output
with Docker timestamps. **Stop logs** stops only the viewer, never the container
or ROS nodes. One ROS log viewer and one serial monitor can run independently per robot.
Closing the browser or exiting the console requests cleanup of both viewers.
The SSH user needs permission to access Docker on the Pi.

This displays the container's stdout and stderr, not ROS topic data or files
under `~/.ros/log`. Nodes that log only to files will not appear here.
ROS `[INFO]`, `[WARN]`, `[DEBUG]`, and `[ERROR]`/`[FATAL]` messages are colored
green, yellow, cyan, and red. The output is resizable and pauses following
when you scroll up, just like the serial monitor.

Each viewing session is saved in [`ros_logs/`](ros_logs/) on the console
computer with the same permissions and download workflow as serial logs.
Use **Refresh saved logs** to download a previous session. Display limits and
**Clear output** do not truncate saved files. Restarting the viewer includes
the last 100 container lines again, so sessions can overlap. Logging failures
stop the viewer and are reported on the page. Logs are retained until removed
manually; monitor disk space and review sensitive output before sharing.

## API and security notes

The backend is a small FastAPI application in [`app.py`](app.py). Settings are
stored in [`settings.json`](settings.json), which should remain local. The
console has no user authentication and can execute build and power operations.
It accepts only loopback clients and localhost hostnames, and requires a
same-origin request (when an Origin header is present) and
`X-Astro-Request: 1` for mutating API calls.
This protects against ordinary cross-origin browser requests, not other local
processes or users. Network and reverse-proxy access are not supported.
Programmatic POST and PUT clients must send that header.

Robot tabs use `/api/robots/{session_id}/...`. An unknown or closed session ID
returns an error; it never falls back to another robot. A page holds one
`/api/robots/events` stream that carries the output of all its viewers, and
closing that stream releases the page's robots. The older unscoped endpoints
(`/api/robot/...`, `/api/ros/...`, `/api/serial/...`, `/api/container/...` and
`/api/modes/...`) still act on the active deployment profile; they cannot stop a
mode that belongs to a connected robot.

Power operations use `sudo -n` and intentionally accept an SSH disconnect as
success during reboot/shutdown. Topic names are validated before being passed
to the remote ROS shell.
