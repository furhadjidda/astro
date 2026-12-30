"""Workstation-only Nav2 launch with provisional, low-speed bench settings."""

import math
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


def configured_parameters(defaults, namespace, model, tuning=None):
    base = f"{namespace}/base_link"
    odom_frame = f"{namespace}/odom"
    scan_topic = f"/{namespace}/scan"
    odom_topic = f"/{namespace}/odom"
    linear_speed, angular_speed = (0.22, 2.84) if model == "burger" else (0.26, 1.82)
    values = {
        "linear_speed": linear_speed,
        "angular_speed": angular_speed,
        "linear_accel": 0.2,
        "angular_accel": 0.5,
        "progress_distance": 0.5,
        "progress_time": 10.0,
        "goal_distance": 0.25,
        "goal_angle": 0.25,
    }
    if tuning:
        values.update(tuning)
    if any(not math.isfinite(value) or value <= 0 for value in values.values()):
        raise ValueError("navigation tuning parameters must be positive finite numbers")
    linear_speed, angular_speed = values["linear_speed"], values["angular_speed"]
    linear_accel, angular_accel = values["linear_accel"], values["angular_accel"]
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
    # MPPI limits acceleration from the current speed, so it needs live odometry.
    controller.update(odom_topic=odom_topic, enable_stamped_cmd_vel=False)
    controller["FollowPath"].update(
        vx_max=linear_speed,
        vx_min=-linear_speed,
        vy_max=0.0,
        wz_max=angular_speed,
        ax_max=linear_accel,
        ax_min=-linear_accel,
        ay_max=0.0,
        ay_min=0.0,
        az_max=angular_accel,
    )
    controller["progress_checker"].update(
        required_movement_radius=values["progress_distance"],
        movement_time_allowance=values["progress_time"],
    )
    controller["general_goal_checker"].update(
        xy_goal_tolerance=values["goal_distance"],
        yaw_goal_tolerance=values["goal_angle"],
    )
    behavior = params["behavior_server"]["ros__parameters"]
    behavior.update(
        local_frame=odom_frame,
        robot_base_frame=base,
        max_rotational_vel=angular_speed,
        min_rotational_vel=min(0.1, angular_speed),
        rotational_acc_lim=angular_accel,
        enable_stamped_cmd_vel=False,
    )
    smoother = params["velocity_smoother"]["ros__parameters"]
    smoother.update(
        odom_topic=odom_topic,
        max_velocity=[linear_speed, 0.0, angular_speed],
        min_velocity=[-linear_speed, 0.0, -angular_speed],
        max_accel=[linear_accel, 0.0, angular_accel],
        max_decel=[-linear_accel, 0.0, -angular_accel],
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
    docking["controller"]["v_linear_max"] = min(0.1, linear_speed)
    docking["controller"]["v_linear_min"] = min(0.05, linear_speed)
    return params


def launch_navigation(context):
    namespace = LaunchConfiguration("robot_namespace").perform(context)
    model = LaunchConfiguration("robot_model").perform(context)
    map_path = LaunchConfiguration("map").perform(context)
    tuning = {}
    for key in (
        "linear_speed",
        "angular_speed",
        "linear_accel",
        "angular_accel",
        "progress_distance",
        "progress_time",
        "goal_distance",
        "goal_angle",
    ):
        value = LaunchConfiguration(key, default="").perform(context)
        if value:
            tuning[key] = float(value)
    if not namespace.isidentifier() or not namespace.isascii():
        raise ValueError("invalid robot namespace")
    if model not in ("burger", "waffle"):
        raise ValueError("invalid robot model")
    bringup = get_package_share_directory("nav2_bringup")
    with open(
        os.path.join(bringup, "params", "nav2_params.yaml"), encoding="utf-8"
    ) as file:
        params = configured_parameters(yaml.safe_load(file), namespace, model, tuning)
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
            *[
                DeclareLaunchArgument(key, default_value="")
                for key in (
                    "linear_speed",
                    "angular_speed",
                    "linear_accel",
                    "angular_accel",
                    "progress_distance",
                    "progress_time",
                    "goal_distance",
                    "goal_angle",
                )
            ],
            OpaqueFunction(function=launch_navigation),
        ]
    )
