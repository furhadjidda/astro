import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    LogInfo,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import (
    FrontendLaunchDescriptionSource,
    PythonLaunchDescriptionSource,
)
from launch.substitutions import (
    LaunchConfiguration,
    PathJoinSubstitution,
    PythonExpression,
)
from launch_ros.actions import Node, PushRosNamespace
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    robot_model = os.environ.get("ASTRO_ROBOT_MODEL", "waffle")
    if robot_model not in ("burger", "waffle"):
        raise ValueError(f"Unsupported robot model: {robot_model}")

    robot_namespace = LaunchConfiguration(
        "robot_namespace",
        default=os.environ.get("ASTRO_ROBOT_NAMESPACE", "robot1"),
    )
    frame_prefix = PythonExpression(["'", robot_namespace, "/'"])
    lidar_model = LaunchConfiguration("lidar_model", default="c1")
    channel_type = LaunchConfiguration("channel_type", default="serial")
    serial_port = LaunchConfiguration("serial_port", default="/dev/rplidar")
    serial_baudrate = LaunchConfiguration(
        "serial_baudrate",
        default=PythonExpression(
            ["{'a1': '115200', 'c1': '460800'}['", lidar_model, "']"]
        ),
    )
    frame_id = LaunchConfiguration(
        "frame_id",
        default=PythonExpression(["'", robot_namespace, "/laser'"]),
    )
    inverted = LaunchConfiguration("inverted", default="false")
    angle_compensate = LaunchConfiguration("angle_compensate", default="true")
    scan_mode = LaunchConfiguration(
        "scan_mode",
        default=PythonExpression(["{'a1': '', 'c1': 'Standard'}['", lidar_model, "']"]),
    )
    use_sim_time = LaunchConfiguration("use_sim_time", default="false")
    diagnostics_disk_path = LaunchConfiguration("diagnostics_disk_path", default="/")
    diagnostics_config = LaunchConfiguration("diagnostics_config")

    urdf_file_name = f"urdf/{robot_model}.urdf"
    urdf = os.path.join(
        get_package_share_directory("astro_robot_description"), urdf_file_name
    )
    with open(urdf, "r") as infp:
        robot_desc = infp.read()

    # Define launch arguments for each node (true/false)
    node_configs = {
        "enable_microros": "true",
        "enable_lidar": "true",
        "enable_realsense": "true",
        "enable_oak": "false",
        "enable_dynamixel": "true",
        "enable_foxglove": "false",
        "enable_diagnostics": "true",
    }

    ld = LaunchDescription()
    ld.add_action(
        DeclareLaunchArgument(
            "diagnostics_disk_path",
            default_value="/",
            description="Filesystem path to monitor for disk usage",
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "diagnostics_config",
            default_value=PathJoinSubstitution(
                [FindPackageShare("astro_sensor"), "config", "diagnostics.yaml"]
            ),
            description="Diagnostics parameter file",
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "robot_namespace",
            default_value=robot_namespace,
            description="Namespace and TF prefix for this robot",
        )
    )

    # Declare launch arguments for each node
    for arg_name, default_value in node_configs.items():
        ld.add_action(DeclareLaunchArgument(arg_name, default_value=default_value))

    ld.add_action(
        DeclareLaunchArgument(
            "publish_odom_tf",
            default_value="true",
            description="Publish robot odometry TF; disable only when another source owns it",
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "oak_camera_mode",
            default_value="rgb",
            choices=["rgb", "rgbd"],
            description="OAK-D Lite: RGB only, or RGB + stereo depth for SLAM",
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "realsense_camera_mode",
            default_value="rgb",
            choices=["rgb", "rgbd"],
            description="RealSense: RGB only, or aligned RGB + depth for SLAM",
        )
    )
    for axis, unit in (
        ("pos_x", "metres"),
        ("pos_y", "metres"),
        ("pos_z", "metres"),
        ("roll", "radians"),
        ("pitch", "radians"),
        ("yaw", "radians"),
    ):
        ld.add_action(
            DeclareLaunchArgument(
                f"realsense_cam_{axis}",
                default_value="0.0",
                description=f"D455 mounting {axis} in {unit}; measure before use",
                condition=IfCondition(LaunchConfiguration("enable_realsense")),
            )
        )
    oak_args = [
        ("oak_name", "oak", "OAK camera node and TF prefix"),
        (
            "oak_parent_frame",
            PythonExpression(["'", robot_namespace, "/base_link'"]),
            "Parent TF frame for the OAK camera",
        ),
        ("oak_cam_pos_x", "0.0", "Camera mount X position in metres"),
        ("oak_cam_pos_y", "0.0", "Camera mount Y position in metres"),
        ("oak_cam_pos_z", "0.0", "Camera mount Z position in metres"),
        ("oak_cam_roll", "0.0", "Camera mount roll in radians"),
        ("oak_cam_pitch", "0.0", "Camera mount pitch in radians"),
        ("oak_cam_yaw", "0.0", "Camera mount yaw in radians"),
        (
            "oak_params_file",
            PathJoinSubstitution(
                [
                    FindPackageShare("astro_oak_d_lite"),
                    "config",
                    [LaunchConfiguration("oak_camera_mode"), "_smoke.yaml"],
                ]
            ),
            "OAK driver YAML; overrides the selected mode's profile",
        ),
    ]
    for arg_name, default_value, description in oak_args:
        ld.add_action(
            DeclareLaunchArgument(
                arg_name,
                default_value=default_value,
                description=description,
                condition=IfCondition(LaunchConfiguration("enable_oak")),
            )
        )

    # Helper function to get IfCondition
    def is_enabled(node_name):
        return IfCondition(LaunchConfiguration(node_name))

    def microros_mode_is(mode_name):
        return IfCondition(
            PythonExpression(
                [
                    "'",
                    LaunchConfiguration("enable_microros"),
                    "' == 'true' and '",
                    LaunchConfiguration("microros_transport"),
                    "' == '",
                    mode_name,
                    "'",
                ]
            )
        )

    # Define launch arguments for lidar node
    ld.add_action(
        DeclareLaunchArgument(
            "lidar_model",
            default_value="c1",
            choices=["a1", "c1"],
            description="RPLidar model: a1 (A1/A1M8) or c1",
        )
    )
    lidar_args = [
        ("channel_type", channel_type, "Specifying channel type of lidar"),
        ("serial_port", serial_port, "Specifying usb port to connected lidar"),
        ("serial_baudrate", serial_baudrate, "Specifying baudrate"),
        ("frame_id", frame_id, "Specifying frame_id of lidar"),
        ("inverted", inverted, "Specifying whether or not to invert scan data"),
        ("angle_compensate", angle_compensate, "enable/disable angle_compensate"),
        ("scan_mode", scan_mode, "Specifying scan mode of lidar"),
    ]

    for arg_name, default_value, description in lidar_args:
        ld.add_action(
            DeclareLaunchArgument(
                arg_name, default_value=default_value, description=description
            )
        )
    DeclareLaunchArgument(
        "use_sim_time",
        default_value="false",
        description="Use simulation (Gazebo) clock if true",
    )

    # Define nodes
    ## Micro-ROS Node
    ld.add_action(
        DeclareLaunchArgument(
            "microros_dev",
            default_value="/dev/ttyACM0",
            description="Serial device path for micro-ROS Agent",
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "microros_transport",
            default_value="serial",
            description="micro-ROS Agent transport: serial or udp",
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "microros_udp_port",
            default_value="8888",
            description="UDP port for micro-ROS Agent when microros_transport:=udp",
        )
    )

    microros_serial_node = Node(
        package="micro_ros_agent",
        executable="micro_ros_agent",
        name="micro_ros_agent_serial",
        arguments=["serial", "--dev", LaunchConfiguration("microros_dev")],
        output="screen",
        condition=microros_mode_is("serial"),
    )
    microros_udp_node = Node(
        package="micro_ros_agent",
        executable="micro_ros_agent",
        name="micro_ros_agent_udp",
        arguments=["udp4", "--port", LaunchConfiguration("microros_udp_port")],
        output="screen",
        condition=microros_mode_is("udp"),
    )
    odometry_tf2_broadcaster = Node(
        package="astro_odometry_tf_broadcaster",
        executable="odometry_tf_broadcaster",
        parameters=[
            {
                "frame_prefix": frame_prefix,
                "publish_odom_tf": ParameterValue(
                    LaunchConfiguration("publish_odom_tf"), value_type=bool
                ),
            }
        ],
        # The Dynamixel node broadcasts this TF itself.
        condition=UnlessCondition(LaunchConfiguration("enable_dynamixel")),
    )
    base_link_to_imu_link = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        arguments=[
            "0",
            "0",
            "0",
            "0",
            "3.1416",
            "0",
            PythonExpression(["'", robot_namespace, "/base_link'"]),
            PythonExpression(["'", robot_namespace, "/imu_link'"]),
        ],
    )
    base_link_to_laser_link = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        arguments=[
            "0",
            "0",
            "0",
            "0",
            "0",
            "1",
            "0",
            PythonExpression(["'", robot_namespace, "/base_link'"]),
            PythonExpression(["'", robot_namespace, "/laser'"]),
        ],
    )

    base_link_to_camera_link = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        arguments=[
            "0",
            "0",
            "0",
            "0",
            "0",
            "0",
            PythonExpression(["'", robot_namespace, "/base_link'"]),
            PythonExpression(["'", robot_namespace, "/camera_link'"]),
        ],
    )
    base_link_to_realsense_link = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="realsense_mount_tf",
        arguments=[
            "--x",
            LaunchConfiguration("realsense_cam_pos_x"),
            "--y",
            LaunchConfiguration("realsense_cam_pos_y"),
            "--z",
            LaunchConfiguration("realsense_cam_pos_z"),
            "--roll",
            LaunchConfiguration("realsense_cam_roll"),
            "--pitch",
            LaunchConfiguration("realsense_cam_pitch"),
            "--yaw",
            LaunchConfiguration("realsense_cam_yaw"),
            "--frame-id",
            PythonExpression(["'", robot_namespace, "/base_link'"]),
            "--child-frame-id",
            "camera_link",
        ],
        condition=is_enabled("enable_realsense"),
    )
    astro_odom_publisher = Node(
        package="astro_dynamixel_odometry",
        executable="astro_ros_odometry",
        name="astro_ros_odometry",
        parameters=[
            {"frame_prefix": frame_prefix},
            {
                "enable_diagnostics": ParameterValue(
                    LaunchConfiguration("enable_diagnostics"), value_type=bool
                ),
                "publish_odom_tf": ParameterValue(
                    LaunchConfiguration("publish_odom_tf"), value_type=bool
                ),
            },
            PathJoinSubstitution(
                [
                    FindPackageShare("astro_dynamixel_odometry"),
                    "param",
                    f"{robot_model}.yaml",
                ]
            ),
        ],
        condition=is_enabled("enable_dynamixel"),
    )
    lidar_node = Node(
        package="sllidar_ros2",
        executable="sllidar_node",
        name="sllidar_node",
        parameters=[
            {
                "channel_type": channel_type,
                "serial_port": serial_port,
                "serial_baudrate": serial_baudrate,
                "frame_id": frame_id,
                "inverted": inverted,
                "angle_compensate": angle_compensate,
                "scan_mode": scan_mode,
            }
        ],
        output="screen",
        condition=is_enabled("enable_lidar"),
    )
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[
            {
                "use_sim_time": use_sim_time,
                "robot_description": robot_desc,
                "frame_prefix": frame_prefix,
            }
        ],
        arguments=[urdf],
    )
    joint_state_publisher = Node(
        package="joint_state_publisher",
        executable="joint_state_publisher",
        name="joint_state_publisher",
        output="screen",
        parameters=[{"use_gui": use_sim_time}],
    )

    # Path to RealSense launch file
    realsense_launch_file = os.path.join(
        get_package_share_directory("realsense2_camera"), "launch", "rs_launch.py"
    )

    # Check if the launch file exists
    if not os.path.exists(realsense_launch_file):
        raise FileNotFoundError(
            f"RealSense launch file not found: {realsense_launch_file}"
        )

    # Include RealSense launch file with parameters
    realsense_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(realsense_launch_file),
        launch_arguments={
            "config_file": os.path.join(
                get_package_share_directory("robot_bringup"),
                "config",
                "realsense.yaml",
            ),
            "enable_gyro": "false",
            "enable_accel": "false",
            "rgb_camera.color_profile": "424x240x15",
            "initial_reset": "true",
            "rgb_camera.power_line_frequency": "1",
            "depth_module.depth_profile": "480x270x15",
            "enable_depth": PythonExpression(
                ["'", LaunchConfiguration("realsense_camera_mode"), "' == 'rgbd'"]
            ),
            "enable_sync": PythonExpression(
                ["'", LaunchConfiguration("realsense_camera_mode"), "' == 'rgbd'"]
            ),
            "align_depth.enable": PythonExpression(
                ["'", LaunchConfiguration("realsense_camera_mode"), "' == 'rgbd'"]
            ),
            "enable_infra1": "false",
            "enable_infra2": "false",
        }.items(),
        condition=is_enabled("enable_realsense"),
    )

    oak_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [
                    FindPackageShare("astro_oak_d_lite"),
                    "launch",
                    "rgb_stereo_smoke.launch.py",
                ]
            )
        ),
        launch_arguments={
            "camera_mode": LaunchConfiguration("oak_camera_mode"),
            "name": LaunchConfiguration("oak_name"),
            "parent_frame": LaunchConfiguration("oak_parent_frame"),
            "cam_pos_x": LaunchConfiguration("oak_cam_pos_x"),
            "cam_pos_y": LaunchConfiguration("oak_cam_pos_y"),
            "cam_pos_z": LaunchConfiguration("oak_cam_pos_z"),
            "cam_roll": LaunchConfiguration("oak_cam_roll"),
            "cam_pitch": LaunchConfiguration("oak_cam_pitch"),
            "cam_yaw": LaunchConfiguration("oak_cam_yaw"),
            "params_file": LaunchConfiguration("oak_params_file"),
        }.items(),
        condition=is_enabled("enable_oak"),
    )

    ros_time_publisher = Node(
        package="ros_time", executable="ros_time", name="ros_time", output="screen"
    )

    astro_sensor_publisher = Node(
        package="astro_sensor",
        executable="astro_sensor",
        name="astro_sensor",
        output="screen",
    )

    astro_diagnostics = Node(
        package="astro_sensor",
        executable="astro_diagnostics",
        name="astro_diagnostics",
        output="screen",
        parameters=[
            diagnostics_config,
            {
                "disk_path": diagnostics_disk_path,
                "watch_motors": ParameterValue(
                    LaunchConfiguration("enable_dynamixel"), value_type=bool
                ),
                "watch_firmware": ParameterValue(
                    LaunchConfiguration("enable_microros"), value_type=bool
                ),
                "watch_streams": ParameterValue(
                    LaunchConfiguration("enable_microros"), value_type=bool
                ),
            },
        ],
        condition=is_enabled("enable_diagnostics"),
    )

    ld.add_action(
        IncludeLaunchDescription(
            FrontendLaunchDescriptionSource(
                PathJoinSubstitution(
                    [
                        FindPackageShare("foxglove_bridge"),
                        "launch",
                        "foxglove_bridge_launch.xml",
                    ]
                )
            ),
            launch_arguments={"address": "127.0.0.1", "port": "8765"}.items(),
            condition=is_enabled("enable_foxglove"),
        )
    )

    ld.add_action(
        GroupAction(
            actions=[
                PushRosNamespace(robot_namespace),
                realsense_launch,
                oak_launch,
                microros_serial_node,
                microros_udp_node,
                odometry_tf2_broadcaster,
                base_link_to_imu_link,
                base_link_to_laser_link,
                base_link_to_camera_link,
                LogInfo(
                    msg=(
                        "D455 mount defaults are unmeasured zeros, for stationary "
                        "testing only; set the measured realsense_cam_* pose "
                        "before navigation or mapping."
                    ),
                    condition=is_enabled("enable_realsense"),
                ),
                base_link_to_realsense_link,
                astro_odom_publisher,
                lidar_node,
                robot_state_publisher,
                joint_state_publisher,
                ros_time_publisher,
                astro_sensor_publisher,
                astro_diagnostics,
            ]
        )
    )

    return ld
