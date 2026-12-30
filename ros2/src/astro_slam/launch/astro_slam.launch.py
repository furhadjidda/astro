import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, ThisLaunchFileDir
from launch_ros.actions import Node, PushRosNamespace


def generate_launch_description():
    package_name = "astro_slam"
    slam_config_dir = os.path.join(get_package_share_directory(package_name), "config")
    imu_filter_config = os.path.join(slam_config_dir, "imu_filter.yaml")

    robot_namespace = LaunchConfiguration(
        "robot_namespace",
        default=os.environ.get("ASTRO_ROBOT_NAMESPACE", "robot1"),
    )
    use_sim_time = LaunchConfiguration("use_sim_time", default="false")
    astro_cartographer_prefix = get_package_share_directory(package_name)
    cartographer_config_dir = LaunchConfiguration(
        "cartographer_config_dir",
        default=os.path.join(astro_cartographer_prefix, "config"),
    )
    configuration_basename = LaunchConfiguration(
        "configuration_basename", default="astro_lds_2d.lua"
    )

    resolution = LaunchConfiguration("resolution", default="0.05")
    publish_period_sec = LaunchConfiguration("publish_period_sec", default="1.0")

    rviz_config_dir = os.path.join(
        get_package_share_directory(package_name),
        "rviz",
        "astro_cartographer.rviz",
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "robot_namespace",
                default_value=os.environ.get("ASTRO_ROBOT_NAMESPACE", "robot1"),
                description="Robot namespace and TF frame prefix",
            ),
            DeclareLaunchArgument(
                "cartographer_config_dir",
                default_value=cartographer_config_dir,
                description="Full path to config file to load",
            ),
            DeclareLaunchArgument(
                "configuration_basename",
                default_value=configuration_basename,
                description="Name of lua file for cartographer",
            ),
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="false",
                description="Use simulation (Gazebo) clock if true",
            ),
            DeclareLaunchArgument(
                "resolution",
                default_value=resolution,
                description="Resolution of a grid cell in the published occupancy grid",
            ),
            DeclareLaunchArgument(
                "publish_period_sec",
                default_value=publish_period_sec,
                description="OccupancyGrid publishing period",
            ),
            GroupAction(
                actions=[
                    PushRosNamespace(robot_namespace),
                    Node(
                        package="cartographer_ros",
                        executable="cartographer_node",
                        name="cartographer_node",
                        output="screen",
                        additional_env={
                            "ASTRO_ROBOT_NAMESPACE": robot_namespace,
                        },
                        parameters=[{"use_sim_time": use_sim_time}],
                        remappings=[("imu", "imu/data")],
                        arguments=[
                            "-configuration_directory",
                            cartographer_config_dir,
                            "-configuration_basename",
                            configuration_basename,
                        ],
                    ),
                    IncludeLaunchDescription(
                        PythonLaunchDescriptionSource(
                            [ThisLaunchFileDir(), "/occupancy_grid.launch.py"]
                        ),
                        launch_arguments={
                            "use_sim_time": use_sim_time,
                            "resolution": resolution,
                            "publish_period_sec": publish_period_sec,
                        }.items(),
                    ),
                    Node(
                        package="rviz2",
                        executable="rviz2",
                        name="rviz2",
                        arguments=["-d", rviz_config_dir],
                        parameters=[{"use_sim_time": use_sim_time}],
                        output="screen",
                    ),
                    Node(
                        package="imu_filter_madgwick",
                        executable="imu_filter_madgwick_node",
                        name="imu_filter",
                        output="screen",
                        parameters=[
                            imu_filter_config,
                            {"use_sim_time": use_sim_time},
                        ],
                    ),
                ]
            ),
        ]
    )
