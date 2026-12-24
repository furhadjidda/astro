# Astro Fleet Console

Astro Fleet Console is a local operator interface for building, deploying, and
observing the Astro robot. It is intentionally bound to `127.0.0.1` by the
default run command because it does not provide user authentication.

## What it provides

- **Build and deploy**: run the repository deployment targets, flash Zephyr
  firmware over USB, start/stop/restart the robot container, and follow live
  output.
- **Progress feedback**: build, upload, flash, and startup output is parsed into
  a phase, an indeterminate activity indicator, or a percentage when the tool
  reports one.
- **ROS 2 inspection**: list nodes and typed topics, inspect topic metadata,
  measure publish rate, and echo one message.
- **Deployment profile**: configure the robot host/IP, SSH user, robot model,
  RAK firmware device, lidar, transport, ports, ROS domain, OAK-D mode, RealSense D455, Foxglove, remote
  directory, and additional make variables.
- **Robot health and power**: read CPU load, disk usage, memory, temperature,
  and uptime; request a reboot or shutdown.
- **Diagnostics dashboard**: view ROS diagnostic components grouped by robot
  namespace, with health levels, resource usage bars, and IMU history.
- **Software versions**: query the running Pi container and RAK firmware and
  show their independent versions in the header.
- **Camera streaming**: start the ROS `web_video_server` MJPEG bridge and view
  an image topic in the browser.
- **Firmware configuration**: edit values from
  `firmware/zephyr/astro_mcu_software/local.conf.example` and write the ignored
  `local.conf` in the configured repository's firmware application directory.
  Existing files are backed up to `local.conf.bak`.

## Start the console

From the repository root:

```bash
cd tools/astro_web
python3 -m pip install -r requirements.txt
python3 -m uvicorn app:app --host 127.0.0.1 --port 8000
```

Open <http://127.0.0.1:8000>.

**Exit** stops the local console server after confirmation and disconnects all
console users; it does not stop the robot. Wait for or cancel a running job
first. Start the console again with the command above.

The host needs:

- SSH key authentication to the configured robot (`BatchMode=yes` is used).
- `make`, `just`, Docker Buildx, and the repository's normal build tools.
- Passwordless `sudo` for the configured SSH user if reboot/shutdown is
  required.
- `web_video_server` in the deployed image for camera streaming.

## Operator workflow

### 1. Configure the target

![Deploy page with numbered arrows pointing to the profile, save, Buildx, and deployment controls](docs/images/deploy-current.png)

The screenshot uses example values and an offline console. (1) Enter the
target and hardware profile; (2) save it; (3) prepare Buildx once on the
host; (4) build and deploy. The flash checkbox in the screenshot is an example,
not a requirement. The deployment profile is now grouped into sections;
the screenshot shows the previous layout.

Open **Deploy**, enter the robot host/IP and SSH user, choose the robot model,
choose the connected RAK firmware device (**RAK19001** or **RAK19007**),
then review the transport, ports, ROS domain, sensors, and repository paths.
The ROS namespace defaults to `robot_waffle_1` for Waffle or
`robot_burger_1` for Burger and follows model changes while it still contains
the previous default. The namespace remains editable for custom setups.
Images beside the robot model and firmware selectors reflect the current
profile selections.
Related settings are grouped under **micro-ROS**, **LiDAR**, **OAK-D camera**, **RealSense camera**,
**Visualization**, **Firmware**, and **Paths and build**.
The repository path `.` automatically selects the checkout containing the
running webapp, regardless of its mount location. The firmware app path is
relative to that repository by default; absolute paths can be used to select
another location. These paths must be accessible to the webapp process.
Select **Also flash Zephyr firmware** when the deployment should include the
firmware step. Both deployment flashing and **Flash firmware via USB** build
with the selected robot model's RAK overlay and configuration. Use the profile
controls rather than `ROBOT_MODEL` or `FLASH_FIRMWARE` in extra make variables.
Click **Save profile** before running an action. To start Foxglove with robot
bring-up, enable **Enable Foxglove bridge** and choose **Build & deploy**.
The option is off by default, including for existing profiles. Changing it
requires deployment; restarting alone retains the current configuration.
The bridge listens on the Pi's loopback interface; see the
[Foxglove connection instructions](../../ros2/README.md#foxglove-bridge).
If `ENABLE_FOXGLOVE` is set in extra make variables, remove it and use the
checkbox instead.

To keep settings for multiple robots, enter a **Profile name** and choose
**Save named profile**. The saved-profile list shows the name followed by the
robot model and ROS namespace. Saving the same name, model, and namespace
again asks before replacing that snapshot. Select a saved profile and choose
**Load selected profile** to replace the current settings (including the active
target used by other pages). Loading asks for confirmation because unsaved form
changes will be lost. Named profiles are separate snapshots: ordinary saves and
deployment actions update the active settings but do not update a snapshot.
Named snapshots also include the Firmware tab values, including unsaved edits.
If the Firmware tab has not been opened, the values come from the selected
firmware path's `local.conf` (or its example). Loading a snapshot restores
`local.conf` at that profile's firmware path, backing up an existing file to
`local.conf.bak`. Older profiles without firmware values leave that file alone;
save them again to include firmware values.

Snapshots persist in the Git-ignored `profiles.json` beside `settings.json`;
they are not synchronized between console installations. Wi-Fi credentials
are stored there **unencrypted**, with file permissions restricted to the
console user. Do not share or commit this file.

To deploy with a RealSense D455 on either Burger or Waffle, select
**Enable RealSense D455** under **RealSense camera**, then **Build & deploy**.
It defaults off for new and existing profiles and passes `ENABLE_REALSENSE`
through both normal and firmware deployments. Use this checkbox rather than
setting `ENABLE_REALSENSE` in extra make variables. The existing camera setup
publishes RGB at 640x480/15 FPS; depth and IMU are disabled.
OAK-D remains independent; uncheck **Enable OAK-D** for a D455-only robot.
Changing camera options requires deployment; restarting alone does not apply them.

The lidar selector currently passes `LIDAR_MODEL` to `make`, but the Makefile
does not forward that value to the Pi's Compose invocation. A1 users must
adapt deployment as described in [Robot models](../../docs/robot-models.md);
do not assume choosing A1 here changes the running driver.

### 2. Build and deploy

Use **Build & deploy**. The action panel shows the current phase and follows
the command output. The progress bar is determinate when BuildKit, rsync,
esptool, or another command emits a percentage; otherwise it animates while
the current phase is active. **Cancel job** terminates the local command.

### 3. Verify the robot

Open **Robot** and select **Refresh telemetry**. Confirm CPU, memory, disk,
temperature, and uptime. Use **ROS 2** to refresh the graph and select a topic
for info, rate, or a one-message echo.

Open **Diagnostics** to see every component received on `/diagnostics`, grouped
by namespace. The configured robot's ROS container must be running and able to
discover the other robots in the same ROS domain; the dashboard does not connect
to saved profiles individually. Unrecognized or unnamespaced statuses appear
under **Unassigned**. CPU, memory, and disk percentages are shown as bars;
other diagnostic values are listed with each component. IMU charts show
acceleration magnitude and angular speed from diagnostic messages, not raw IMU
samples. Their history starts when the tab opens and clears when it is reopened.
Each refresh collects messages for five seconds over SSH; components not seen
for 15 seconds are marked stale. Connection errors are shown on the page.

The header displays the model configured in the running robot container and
the running Pi and RAK versions. The model is not inferred from the deployment
profile or detected from physical hardware. It refreshes on startup, after
profile saves and jobs, and every 30 seconds. Hover over an unknown value for
the reason. The **Robot** page also shows the corresponding image when this
running model is known; it does not substitute the selected profile model when
the running model is unknown. A disconnected board, older firmware, a stopped
container, or a failed query is shown as unknown. A development overlay is
also shown as unknown because it modifies the base Pi image.

Versions can also be queried from the local console API:

```bash
curl http://127.0.0.1:8000/api/robot/versions
```

The current firmware publishes `/<robot-namespace>/astro/firmware_version`
every second. The query expects one firmware publisher per robot namespace;
multiple RAK boards must use separate namespaces. Direct USB flashing uses the
namespace in the deployment profile.

### Assign release versions

Edit [`../../ros2/VERSION`](../../ros2/VERSION) for the Pi image and
[`../../firmware/zephyr/astro_mcu_software/FIRMWARE_VERSION`](../../firmware/zephyr/astro_mcu_software/FIRMWARE_VERSION)
for the RAK firmware. Each file must contain one `MAJOR.MINOR.PATCH` version.
The initial values are `0.1.0`; change them when preparing a release. Versions
are not incremented automatically. Build and deploy the Pi image or rebuild and
flash the RAK respectively; editing the files alone does not change what a
running robot reports. Deploying without the flash option does not update the
RAK firmware. The existing firmware build ID remains a separate identifier used
to verify firmware deployments.

### 4. View video

![Video page with numbered arrows pointing to reload, topic selector, and start controls](docs/images/video-current.png)

This offline screenshot shows a failed fetch and no live image; it illustrates
the controls, not a successful stream.

Open **Video**, reload topics, select an uncompressed `sensor_msgs/Image` topic,
and choose **Start stream**. The UI starts `web_video_server` in the robot
container and displays its MJPEG output. Choose **Stop stream** when finished.

### 5. Generate firmware configuration

Open **Firmware**, enter the micro-ROS agent and Wi-Fi values, and choose
**Write local.conf**. The UI writes the file from the example template and
reports whether Git ignores it. Rebuild and reflash firmware after changing
these settings. Never commit Wi-Fi credentials.

## API and security notes

The backend is a small FastAPI application in [`app.py`](app.py). Settings are
stored in [`settings.json`](settings.json), which should remain local. The
console has no authentication and can execute build and power operations, so
keep it on localhost or put it behind an authenticated, carefully configured
reverse proxy before exposing it to a network.

Power operations use `sudo -n` and intentionally accept an SSH disconnect as
success during reboot/shutdown. Topic names are validated before being passed
to the remote ROS shell, and extra make variables are restricted to
`KEY=VALUE` tokens.
