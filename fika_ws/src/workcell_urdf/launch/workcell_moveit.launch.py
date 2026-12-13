import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    pkg_share = FindPackageShare('workcell_urdf')

    use_mock_hardware_arg = DeclareLaunchArgument(
        name='use_mock_hardware',
        default_value='true',
        description='Run controllers in mock simulation (true) or physical hardware (false)'
    )

    launch_rviz_arg = DeclareLaunchArgument(
        name='launch_rviz',
        default_value='true',
        description='Launch RViz with MoveIt MotionPlanning plugin'
    )

    use_sim_time_arg = DeclareLaunchArgument(
        name='use_sim_time',
        default_value='false',
        description='Use simulation (Gazebo) clock if true'
    )

    # Build MoveIt configuration for the dual-arm workcell
    moveit_config = (
        MoveItConfigsBuilder(robot_name="workcell_urdf", package_name="workcell_urdf")
        .robot_description(file_path="urdf/workcell_urdf.urdf.xacro", mappings={"use_mock_hardware": "true"})
        .robot_description_semantic(file_path="srdf/workcell_urdf.srdf.xacro")
        .robot_description_kinematics(file_path="config/kinematics.yaml")
        .joint_limits(file_path="config/joint_limits.yaml")
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .planning_pipelines(pipelines=["ompl"], default_planning_pipeline="ompl")
        .to_moveit_configs()
    )

    # 1. Include the underlying workcell_control launch (ros2_control, robot_state_publisher, spawners, gripper bridge)
    # Note: gui:=false so basic RViz does not launch; MoveIt RViz will be launched instead.
    workcell_control_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([pkg_share, 'launch', 'workcell_control.launch.py'])
        ),
        launch_arguments={
            'use_mock_hardware': LaunchConfiguration('use_mock_hardware'),
            'gui': 'false',
        }.items()
    )

    # 2. MoveIt move_group node
    move_group_node = Node(
        package='moveit_ros_move_group',
        executable='move_group',
        output='screen',
        parameters=[
            moveit_config.to_dict(),
            {
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'publish_robot_description_semantic': True,
            },
        ],
    )

    # 3. RViz2 with MoveIt MotionPlanning plugin
    rviz_config_path = PathJoinSubstitution([pkg_share, 'rviz', 'workcell_moveit.rviz'])
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config_path],
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            moveit_config.planning_pipelines,
            moveit_config.joint_limits,
        ],
        condition=IfCondition(LaunchConfiguration('launch_rviz'))
    )

    return LaunchDescription([
        use_mock_hardware_arg,
        launch_rviz_arg,
        use_sim_time_arg,
        workcell_control_launch,
        move_group_node,
        rviz_node,
    ])
