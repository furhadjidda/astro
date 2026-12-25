# Foxglove

Foxglove is independent of the Astro web console. A Foxglove Bridge process
connects Foxglove to the robot's ROS graph:

```mermaid
flowchart LR
    ROS[Pi ROS 2 container] <--> BRIDGE[foxglove_bridge<br/>localhost:8765]
    BRIDGE <-->|SSH tunnel| APP[Foxglove desktop on host]
```

## 1. Install the bridge

Deploy and start the robot first. From the development host, enter its
container:

```bash
make -C ros2 shell PI=pi.local PI_USER=ubuntu
```

Inside the container, check for the package. If it is absent, install it:

```bash
source /opt/ros/jazzy/setup.bash
source /ws/install/setup.bash
ros2 pkg prefix foxglove_bridge
apt-get update
apt-get install -y ros-jazzy-foxglove-bridge
```

The image runs as root; `apt-get` is only needed when the prefix check fails.
This installation is **temporary**: recreating or redeploying the container
loses it. For a persistent installation, add
`ros-jazzy-foxglove-bridge` to the runtime `apt-get install` list in
[`ros2/DockerFile`](../ros2/DockerFile), then rebuild and redeploy the image.

## 2. Start and connect

In the same container shell, run:

```bash
ros2 launch foxglove_bridge foxglove_bridge_launch.xml address:=127.0.0.1 port:=8765
```

Leave it running. The container uses host networking, so this binds to the Pi's
loopback interface. In a **second host terminal**, create an SSH tunnel:

```bash
ssh -N -L 8765:127.0.0.1:8765 ubuntu@pi.local
```

Replace the user and hostname; leave the tunnel open. Install
[Foxglove desktop](https://foxglove.dev/download), open **Open connection**,
choose **Foxglove WebSocket**, enter `ws://localhost:8765`, and select **Open**.
Foxglove's [ROS 2 guide](https://docs.foxglove.dev/docs/getting-started/frameworks/ros2)
shows the connection dialog and topic browser.

The bridge can publish commands and call services. Binding it to loopback and
using SSH avoids exposing its unauthenticated WebSocket to the network. Do
not expose it directly to an untrusted network.

## 3. Inspect and interact

1. Open **Topics** and verify data is arriving. Add a **Raw Messages** panel
   for `/robot1/odom`, a **3D** panel for `/robot1/scan` and transforms, or an
   image panel for an available camera topic. Replace `robot1` with the
   deployed namespace; check `ros2 topic list -t` for actual names.
2. For optional motion, secure or lift the wheels and clear the area. In
   Foxglove's [Teleop panel](https://docs.foxglove.dev/docs/visualization/panels/teleop),
   choose the actual drive's `geometry_msgs/msg/Twist` command topic (normally
   `/robot1/cmd_vel` for the namespaced Dynamixel driver), use low limits, and
   confirm a stop method before testing. The Dynamixel driver has no command
   timeout: a disconnected client can leave the last velocity active. Keep
   motor power accessible. Do not assume another drive firmware uses the same
   topic.
3. Stop the bridge and SSH tunnel with Ctrl+C when finished.

## Troubleshooting

| Symptom | Check |
|---|---|
| Package not found | Install in the running container or rebuild the image with the package. |
| Connection failed | Bridge and SSH tunnel are running; local port 8765 is free; Pi SSH works. |
| Few or no topics | Start the robot, check `ros2 topic list -t` in the same container, namespace, domain and sensor connections. |
| No scan or transforms in 3D | Select the actual scan topic and fixed frame, and check TF and topic QoS. |
| Teleop has no effect | Confirm the message type and a subscriber on the selected command topic; check motor/controller configuration and safety state. |
