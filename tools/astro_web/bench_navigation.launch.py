"""Workstation-only Nav2 launch with provisional, low-speed bench settings."""

import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def configured_parameters(defaults, namespace, model):
    base = f"{namespace}/base_link"
    odom_frame = f"{namespace}/odom"
    scan_topic = f"/{namespace}/scan"
    odom_topic = f"/{namespace}/odom"
    params = defaults
    amcl = params["amcl"]["ros__parameters"]
    amcl.update(base_frame_id=base, odom_frame_id=odom_frame, scan_topic=scan_topic)
    navigator = params["bt_navigator"]["ros__parameters"]
    navigator.update(robot_base_frame=base, odom_topic=odom_topic)
    radius = 0.15 if model == "burger" else 0.25
    for name in ("local_costmap", "global_costmap"):
        costmap = params[name][name]["ros__parameters"]
        costmap.update(robot_base_frame=base, robot_radius=radius)
        if name == "local_costmap":
            costmap["global_frame"] = odom_frame
        for layer in ("obstacle_layer", "voxel_layer"):
            if layer in costmap and "scan" in costmap[layer]:
                costmap[layer]["scan"]["topic"] = scan_topic
    controller = params["controller_server"]["ros__parameters"]
    if controller["FollowPath"]["plugin"] != "nav2_mppi_controller::MPPIController":
        raise ValueError(
            "unsupported Jazzy Nav2 controller; bench limits were not applied"
        )
    controller["enable_stamped_cmd_vel"] = False
    controller["FollowPath"].update(
        vx_max=0.1,
        vx_min=-0.1,
        vy_max=0.0,
        wz_max=0.3,
        ax_max=0.2,
        ax_min=-0.2,
        ay_max=0.0,
        ay_min=0.0,
        az_max=0.5,
    )
    behavior = params["behavior_server"]["ros__parameters"]
    behavior.update(
        local_frame=odom_frame,
        robot_base_frame=base,
        max_rotational_vel=0.3,
        min_rotational_vel=0.1,
        rotational_acc_lim=0.5,
        enable_stamped_cmd_vel=False,
    )
    smoother = params["velocity_smoother"]["ros__parameters"]
    smoother.update(
        odom_topic=odom_topic,
        max_velocity=[0.1, 0.0, 0.3],
        min_velocity=[-0.1, 0.0, -0.3],
        max_accel=[0.2, 0.0, 0.5],
        max_decel=[-0.2, 0.0, -0.5],
        enable_stamped_cmd_vel=False,
    )
    collision = params["collision_monitor"]["ros__parameters"]
    collision.update(
        base_frame_id=base,
        odom_frame_id=odom_frame,
        cmd_vel_out_topic=f"/{namespace}/cmd_vel",
        enable_stamped_cmd_vel=False,
    )
    collision["scan"]["topic"] = scan_topic
    docking = params["docking_server"]["ros__parameters"]
    docking.update(
        base_frame=base, fixed_frame=odom_frame, enable_stamped_cmd_vel=False
    )
    docking["controller"]["v_linear_max"] = 0.1
    docking["controller"]["v_linear_min"] = 0.05
    return params


def launch_navigation(context):
    namespace = LaunchConfiguration("robot_namespace").perform(context)
    model = LaunchConfiguration("robot_model").perform(context)
    map_path = LaunchConfiguration("map").perform(context)
    if not namespace.isidentifier() or not namespace.isascii():
        raise ValueError("invalid robot namespace")
    if model not in ("burger", "waffle"):
        raise ValueError("invalid robot model")
    bringup = get_package_share_directory("nav2_bringup")
    with open(
        os.path.join(bringup, "params", "nav2_params.yaml"), encoding="utf-8"
    ) as file:
        params = configured_parameters(yaml.safe_load(file), namespace, model)
    with tempfile.NamedTemporaryFile(mode="w", suffix=".yaml", delete=False) as file:
        yaml.safe_dump(params, file)
        params_path = file.name
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", os.path.join(bringup, "rviz", "nav2_default_view.rviz")],
        output="screen",
        condition=IfCondition(LaunchConfiguration("use_rviz")),
    )
    return [
        RegisterEventHandler(
            OnShutdown(
                on_shutdown=[
                    OpaqueFunction(function=lambda _context: os.unlink(params_path))
                ]
            )
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(bringup, "launch", "bringup_launch.py")
            ),
            launch_arguments={
                "map": map_path,
                "params_file": params_path,
                "namespace": "",
                "use_namespace": "false",
                "use_sim_time": "false",
                "use_composition": "False",
            }.items(),
        ),
        RegisterEventHandler(
            OnProcessExit(
                target_action=rviz,
                on_exit=[EmitEvent(event=Shutdown(reason="RViz exited"))],
            )
        ),
        rviz,
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("robot_namespace"),
            DeclareLaunchArgument("robot_model"),
            DeclareLaunchArgument("map"),
            DeclareLaunchArgument("use_rviz", default_value="true"),
            OpaqueFunction(function=launch_navigation),
        ]
    )
