# astro_teleop_twist_joy

Keyboard teleoperation node for Astro.

## Node: `teleop_keyboard`

Reads WASD/X keyboard input and publishes velocity commands with ramped profiles. Supports Burger and Waffle velocity limits via `TURTLEBOT3_MODEL` environment variable.

Run it in the same ROS namespace as the robot. For a Waffle deployed with
`ROBOT_NAMESPACE=robot2`, run inside the robot's ROS environment:

```bash
TURTLEBOT3_MODEL=waffle ros2 run astro_teleop teleop_keyboard --ros-args -r __ns:=/robot2
```

Replace `robot2` with the deployed namespace and set `TURTLEBOT3_MODEL` to
`burger` for a Burger. Without the namespace argument, the node publishes to
`/cmd_vel` rather than `/robot2/cmd_vel`, so the namespaced motor node will not
receive its commands.

Test with the wheels safely off the ground and keep motor power accessible.
The Dynamixel driver requests a stop when commands time out, but communication
failures can prevent the stop from reaching the motors. On Linux, teleop
continues publishing the selected velocity after a key is released; use S or
space to stop.

### Published Topics

| Topic | Type | Description |
|-------|------|-------------|
| `cmd_vel` | `geometry_msgs/Twist` | Velocity commands |

### Controls

| Key | Action |
|-----|--------|
| W | Forward |
| A | Turn left |
| S or space | Stop |
| D | Turn right |
| X | Decrease forward velocity / reverse |
