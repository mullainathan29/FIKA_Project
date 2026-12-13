#!/usr/bin/env python3
"""
FIKA Workcell - Unified Full-System Offline Simulation Launch File

Launches the complete simulated dual-robot workcell with strict physical parity:
- UR10 cup arm & UR10e kettle arm descriptions, mounting, tables, and fixtures
- Both Robotiq 2F-85 adaptive grippers
- Physical kettle and cup models with 50 Hz kinematic tracking
- RViz2 with FikaWorkcellPanel status telemetry
- Autonomous supervisor server with WebSocket HMI bridge (ws://localhost:8765)
- Mode A simulated vision bridge and dynamic ESP32 virtual scale
"""

import os
from pathlib import Path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def launch_setup(context, *args, **kwargs):
    single_cup = LaunchConfiguration('single_cup').perform(context).lower() in ('true', '1')
    step_mode = LaunchConfiguration('step_mode').perform(context).lower() in ('true', '1')
    vision_mode = LaunchConfiguration('vision_mode').perform(context)
    trajectory_profile = LaunchConfiguration('trajectory_profile').perform(context)

    server_cmd = [
        'python3',
        '/home/mullai/fika/fika_autonomous_core/rviz_hmi_server.py',
        '--vision-mode', vision_mode,
        '--trajectory-profile', trajectory_profile,
    ]
    if single_cup:
        server_cmd.append('--single-cup')
    if step_mode:
        server_cmd.append('--step-mode')

    hmi_bridge_process = ExecuteProcess(
        cmd=server_cmd,
        output='screen'
    )
    return [hmi_bridge_process]


def generate_launch_description():
    pkg_share = FindPackageShare('workcell_urdf')
    default_model_path = PathJoinSubstitution([pkg_share, 'urdf', 'workcell_urdf.urdf.xacro'])
    default_rviz_config_path = PathJoinSubstitution([pkg_share, 'rviz', 'workcell.rviz'])

    model_arg = DeclareLaunchArgument(
        name='model',
        default_value=default_model_path,
        description='Absolute path to robot urdf/xacro file'
    )

    rviz_config_arg = DeclareLaunchArgument(
        name='rvizconfig',
        default_value=default_rviz_config_path,
        description='Absolute path to rviz config file'
    )

    single_cup_arg = DeclareLaunchArgument(
        name='single_cup',
        default_value='false',
        description='Enable single cup mode (replays Cup 1 recorded pose only)'
    )

    step_mode_arg = DeclareLaunchArgument(
        name='step_mode',
        default_value='false',
        description='Enable step-by-step execution mode awaiting step_proceed'
    )

    vision_mode_arg = DeclareLaunchArgument(
        name='vision_mode',
        default_value='mode_a_simulated',
        description='Vision subsystem mode (mode_a_simulated, mode_b_recorded, mode_c_physical)'
    )

    trajectory_profile_arg = DeclareLaunchArgument(
        name='trajectory_profile',
        default_value='balanced',
        description='Trajectory profile (baseline, conservative, balanced, fastest, coordinated)'
    )

    # Robot State Publisher
    robot_description_content = Command([
        PathJoinSubstitution([FindExecutable(name='xacro')]),
        ' ',
        LaunchConfiguration('model')
    ])

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description_content}]
    )

    # RViz2 Node with FikaWorkcellPanel
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', LaunchConfiguration('rvizconfig')]
    )

    return LaunchDescription([
        model_arg,
        rviz_config_arg,
        single_cup_arg,
        step_mode_arg,
        vision_mode_arg,
        trajectory_profile_arg,
        robot_state_publisher_node,
        rviz_node,
        OpaqueFunction(function=launch_setup),
    ])
