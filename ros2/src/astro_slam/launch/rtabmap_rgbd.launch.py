"""Launch workstation RTAB-Map for one robot RGB-D mapping session."""

import os

from ament_index_python.packages import get_package_prefix
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _include_rtabmap(context):
    robot_namespace = LaunchConfiguration("robot_namespace").perform(context).strip("/")
    camera_profile = LaunchConfiguration("camera_profile").perform(context)
    if not robot_namespace:
        raise ValueError("robot_namespace must not be empty")

    if camera_profile == "oak":
        default_rgb = f"/{robot_namespace}/oak/rgb/image_raw"
        default_depth = f"/{robot_namespace}/oak/stereo/image_raw"
        default_camera_info = f"/{robot_namespace}/oak/rgb/camera_info"
    elif camera_profile == "d455":
        camera_path = f"/{robot_namespace}/camera/camera"
        default_rgb = f"{camera_path}/color/image_raw"
        default_depth = f"{camera_path}/aligned_depth_to_color/image_raw"
        default_camera_info = f"{camera_path}/color/camera_info"
    else:
        raise ValueError(f"Unsupported camera_profile: {camera_profile}")

    database_path = LaunchConfiguration("database_path").perform(context)
    if not database_path:
        database_path = os.path.join(
            os.path.expanduser("~"),
            ".ros",
            "rtabmap",
            f"{robot_namespace}_session.db",
        )
    database_path = os.path.abspath(os.path.expanduser(database_path))
    os.makedirs(os.path.dirname(database_path), exist_ok=True)

    odometry_mode = LaunchConfiguration("odometry_mode").perform(context)
    if odometry_mode not in ("wheel", "rgbd"):
        raise ValueError(f"Unsupported odometry_mode: {odometry_mode}")

    wheel_odom_topic = LaunchConfiguration("odom_topic").perform(context)
    visual_odom_topic = (
        LaunchConfiguration("visual_odom_topic").perform(context)
        or f"/{robot_namespace}/visual_odom"
    )
    if odometry_mode == "rgbd" and visual_odom_topic.lstrip("/") == (
        wheel_odom_topic.lstrip("/")
    ):
        raise ValueError("visual_odom_topic must differ from the wheel odom_topic")
    base_frame = LaunchConfiguration("base_frame").perform(context) or (
        f"{robot_namespace}/base_footprint"
        if odometry_mode == "rgbd"
        else f"{robot_namespace}/base_link"
    )

    rgb_topic = LaunchConfiguration("rgb_topic").perform(context) or default_rgb
    depth_topic = LaunchConfiguration("depth_topic").perform(context) or default_depth
    image_transport = LaunchConfiguration("image_transport").perform(context)
    if image_transport not in ("raw", "compressed"):
        raise ValueError(f"Unsupported image_transport: {image_transport}")
    relays = []
    if image_transport == "compressed":
        # Newer image_transport republish uses parameters, not positional transports.
        for package in (
            "image_transport",
            "compressed_image_transport",
            "compressed_depth_image_transport",
        ):
            get_package_prefix(package)
        qos = LaunchConfiguration("qos").perform(context)
        if qos not in ("0", "1", "2"):
            raise ValueError(f"Unsupported compressed image QoS: {qos}")
        for name, source, transport in (
            ("rgb", rgb_topic, "compressed"),
            ("depth", depth_topic, "compressedDepth"),
        ):
            source_compressed = f"{source}/{transport}"
            output = f"/{robot_namespace}/astro_rtabmap/{name}/image_raw"
            parameters = {"in_transport": transport, "out_transport": "raw"}
            if qos != "0":
                parameters[
                    f"qos_overrides.{source_compressed}.subscription.reliability"
                ] = "best_effort" if qos == "2" else "reliable"
            relays.append(
                Node(
                    package="image_transport",
                    executable="republish",
                    name=f"astro_rtabmap_{name}_relay",
                    output="screen",
                    parameters=[parameters],
                    remappings=[
                        (f"in/{transport}", source_compressed),
                        ("out", output),
                    ],
                )
            )
            if name == "rgb":
                rgb_topic = output
            else:
                depth_topic = output

    launch_file = PathJoinSubstitution(
        [FindPackageShare("rtabmap_launch"), "launch", "rtabmap.launch.py"]
    )
    include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(launch_file),
        launch_arguments={
            "rgb_topic": rgb_topic,
            "depth_topic": depth_topic,
            "compressed": "false",
            "camera_info_topic": LaunchConfiguration("camera_info_topic").perform(
                context
            )
            or default_camera_info,
            "frame_id": base_frame,
            "odom_topic": (
                visual_odom_topic if odometry_mode == "rgbd" else wheel_odom_topic
            ),
            "vo_frame_id": f"{robot_namespace}/odom",
            "database_path": database_path,
            "approx_sync": LaunchConfiguration("approx_sync").perform(context),
            "qos": LaunchConfiguration("qos").perform(context),
            "use_sim_time": LaunchConfiguration("use_sim_time").perform(context),
            "visual_odometry": "true" if odometry_mode == "rgbd" else "false",
            "publish_tf_odom": "true",
            "publish_tf_map": "true",
            "rtabmapviz": "true",
            "rviz": "true",
        }.items(),
    )
    return [*relays, include]


def generate_launch_description():
    """Create the argument declarations and RTAB-Map launch action."""
    default_namespace = os.environ.get("ASTRO_ROBOT_NAMESPACE", "robot1")
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "robot_namespace",
                default_value=default_namespace,
                description=(
                    "Robot namespace for default topics, frames, and database"
                ),
            ),
            DeclareLaunchArgument(
                "camera_profile",
                default_value="oak",
                choices=["oak", "d455"],
                description=(
                    "Camera topic preset; verify topics and depth registration"
                ),
            ),
            DeclareLaunchArgument(
                "odometry_mode",
                default_value="wheel",
                choices=["wheel", "rgbd"],
                description=("Use verified wheel or RTAB-Map RGB-D visual odometry"),
            ),
            DeclareLaunchArgument(
                "image_transport",
                default_value="raw",
                choices=["raw", "compressed"],
                description=("Receive raw images or compressed RGB and aligned depth"),
            ),
            DeclareLaunchArgument(
                "rgb_topic",
                default_value="",
                description="Override the selected camera profile RGB topic",
            ),
            DeclareLaunchArgument(
                "depth_topic",
                default_value="",
                description=("Override the selected profile registered depth topic"),
            ),
            DeclareLaunchArgument(
                "camera_info_topic",
                default_value="",
                description=("Override the selected profile color CameraInfo topic"),
            ),
            DeclareLaunchArgument(
                "base_frame",
                default_value="",
                description=(
                    "Robot base frame; defaults to base_link for wheel mode and "
                    "base_footprint for visual mode"
                ),
            ),
            DeclareLaunchArgument(
                "odom_topic",
                default_value=[
                    "/",
                    LaunchConfiguration("robot_namespace"),
                    "/odom",
                ],
                description="Verified wheel-odometry topic",
            ),
            DeclareLaunchArgument(
                "visual_odom_topic",
                default_value="",
                description=(
                    "Visual odometry output topic; defaults to "
                    "/<namespace>/visual_odom"
                ),
            ),
            DeclareLaunchArgument(
                "database_path",
                default_value="",
                description=(
                    "Database path; defaults to "
                    "~/.ros/rtabmap/<namespace>_session.db"
                ),
            ),
            DeclareLaunchArgument(
                "approx_sync",
                default_value="true",
                description=(
                    "Use approximate sync until stream timestamps are measured"
                ),
            ),
            DeclareLaunchArgument(
                "qos",
                default_value="2",
                description=(
                    "RTAB-Map subscription QoS; 2 is best-effort " "sensor-data QoS"
                ),
            ),
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="false",
                description="Use simulation or rosbag clock",
            ),
            OpaqueFunction(function=_include_rtabmap),
        ]
    )
