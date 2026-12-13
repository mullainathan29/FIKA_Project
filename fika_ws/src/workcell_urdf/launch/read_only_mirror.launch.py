import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_share = FindPackageShare('workcell_urdf')

    default_model_path = PathJoinSubstitution([pkg_share, 'urdf', 'workcell_urdf.urdf.xacro'])
    default_rviz_config_path = PathJoinSubstitution([pkg_share, 'rviz', 'workcell.rviz'])

    model_arg = DeclareLaunchArgument(
        name='model',
        default_value=default_model_path,
        description='Absolute path to workcell urdf/xacro file'
    )

    rviz_config_arg = DeclareLaunchArgument(
        name='rvizconfig',
        default_value=default_rviz_config_path,
        description='Absolute path to rviz config file'
    )

    robot_a_ip_arg = DeclareLaunchArgument(
        name='robot_a_ip',
        default_value='192.168.50.101',
        description='IP address of Robot A (UR10e, kettle arm)'
    )

    robot_b_ip_arg = DeclareLaunchArgument(
        name='robot_b_ip',
        default_value='192.168.50.102',
        description='IP address of Robot B (UR10, mug arm)'
    )

    # Command to run xacro to generate URDF content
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

    # Read-Only Joint State Mirror Node (strictly read-only telemetry)
    read_only_mirror_node = Node(
        package='workcell_urdf',
        executable='read_only_joint_mirror.py',
        name='read_only_joint_mirror',
        output='screen',
        parameters=[{
            'robot_a_ip': LaunchConfiguration('robot_a_ip'),
            'robot_b_ip': LaunchConfiguration('robot_b_ip'),
            'rate_hz': 50.0
        }]
    )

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
        robot_a_ip_arg,
        robot_b_ip_arg,
        read_only_mirror_node,
        robot_state_publisher_node,
        rviz_node
    ])
