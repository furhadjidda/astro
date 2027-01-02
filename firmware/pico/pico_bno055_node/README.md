# Visualize the BNO055 IMU

To display IMU data in RViz, install the ROS IMU tools package:

```bash
sudo apt install ros-$ROS_DISTRO-imu-tools
```

Publish a static transform in a separate terminal, using the frame IDs from
your robot:

```bash
ros2 run tf2_ros static_transform_publisher 0 0 0 0 0 0 map imu_frame
```

See the [Clearpath RViz tutorial](https://docs.clearpathrobotics.com/docs/ros/tutorials/rviz/).
