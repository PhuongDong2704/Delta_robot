#!/usr/bin/env python3
"""
Entry point chinh de chay mo phong Delta 4DOF:
    ros2 launch delta_bringup delta_robot.launch.py

Khoi dong:
    1. Gazebo Harmonic voi world va model cua robot
    2. delta_bridge2_node   - bridge lenh tu ROS sang Gazebo transport
    3. feedback_bridge_node - bridge feedback tu Gazebo sang ROS
    4. delta_gui            - GUI dieu khien Cartesian (load thong so tu kinematics.yaml)
"""

import os

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    descripe_share = get_package_share_directory("descripe")
    bringup_share = get_package_share_directory("delta_bringup")

    world_default = os.path.join(descripe_share, "worlds", "descripe_test.world")
    model_path = os.path.join(descripe_share, "models")
    controller_lib = os.path.join(
        get_package_prefix("gz_delta_controller2"),
        "lib",
        "gz_delta_controller2",
    )
    kinematics_config = os.path.join(bringup_share, "config", "kinematics.yaml")

    old_plugin_path = os.environ.get("IGN_GAZEBO_SYSTEM_PLUGIN_PATH", "")
    plugin_path = ":".join(v for v in (controller_lib, old_plugin_path) if v)

    world_arg = DeclareLaunchArgument(
        "world",
        default_value=world_default,
        description="Duong dan den file .world cua Gazebo",
    )

    return LaunchDescription([
        world_arg,
        SetEnvironmentVariable(name="IGN_GAZEBO_RESOURCE_PATH", value=model_path),
        SetEnvironmentVariable(name="IGN_GAZEBO_SYSTEM_PLUGIN_PATH", value=plugin_path),
        ExecuteProcess(
            cmd=["ign", "gazebo", "-v", "4", LaunchConfiguration("world")],
            output="screen",
        ),
        Node(
            package="delta_bridge2",
            executable="delta_bridge2_node",
            name="delta_bridge2_node",
            output="screen",
        ),
        Node(
            package="delta_bridge2",
            executable="feedback_bridge_node",
            name="feedback_bridge_node",
            output="screen",
        ),
        Node(
            package="delta_control",
            executable="delta_gui",
            name="delta_control_gui",
            output="screen",
            parameters=[kinematics_config],
        ),
    ])
