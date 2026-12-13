import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, RegisterEventHandler
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    pkg_share = FindPackageShare('workcell_urdf')

    default_model_path = PathJoinSubstitution([pkg_share, 'urdf', 'workcell_urdf.urdf.xacro'])
    default_rviz_config_path = PathJoinSubstitution([pkg_share, 'rviz', 'workcell.rviz'])
    default_controllers_path = PathJoinSubstitution([pkg_share, 'config', 'workcell_controllers.yaml'])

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

    controllers_arg = DeclareLaunchArgument(
        name='controllers',
        default_value=default_controllers_path,
        description='Absolute path to ros2_control controller parameters file'
    )

    use_mock_hardware_arg = DeclareLaunchArgument(
        name='use_mock_hardware',
        default_value='true',
        description='Start robot with mock hardware mirroring (true) or real physical hardware (false)'
    )

    gui_arg = DeclareLaunchArgument(
        name='gui',
        default_value='true',
        description='Start RViz2 visualization'
    )

    start_bridge_arg = DeclareLaunchArgument(
        name='start_bridge',
        default_value='true',
        description='Start autonomous core and HMI WebSocket bridge server'
    )

    use_real_scale_arg = DeclareLaunchArgument(
        name='use_real_scale',
        default_value='false',
        description='Use live ESP32 scale in simulation mode'
    )

    use_real_vision_arg = DeclareLaunchArgument(
        name='use_real_vision',
        default_value='false',
        description='Use live C922 YOLO vision in simulation mode'
    )

    trajectory_profile_arg = DeclareLaunchArgument(
        name='trajectory_profile',
        default_value='balanced',
        description='Trajectory optimization profile: baseline, conservative, balanced, fastest, coordinated'
    )

    step_mode_arg = DeclareLaunchArgument(
        name='step_mode',
        default_value='false',
        description='Start server in step-by-step commissioning mode'
    )

    # Generate robot_description from xacro
    robot_description_content = Command([
        PathJoinSubstitution([FindExecutable(name='xacro')]),
        ' ',
        LaunchConfiguration('model'),
        ' ',
        'use_mock_hardware:=',
        LaunchConfiguration('use_mock_hardware')
    ])

    robot_description = {'robot_description': ParameterValue(robot_description_content, value_type=str)}

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[robot_description]
    )

    # ros2_control controller_manager node
    ros2_control_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        parameters=[LaunchConfiguration('controllers')],
        remappings=[
            ('~/robot_description', '/robot_description'),
        ],
        output='screen'
    )

    # Joint State Broadcaster spawner
    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager', '--controller-manager-timeout', '30'],
        output='screen'
    )

    # UR10 Trajectory Controller spawner (Robot B - Mug Arm)
    ur10_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['ur10_joint_trajectory_controller', '--controller-manager', '/controller_manager', '--controller-manager-timeout', '30'],
        output='screen'
    )

    # UR10e Trajectory Controller spawner (Robot A - Kettle Arm)
    ur10e_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['ur10e_joint_trajectory_controller', '--controller-manager', '/controller_manager', '--controller-manager-timeout', '30'],
        output='screen'
    )

    # UR10 Gripper Controller spawner (Active in mock simulation mode)
    ur10_gripper_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['ur10_robotiq_controller', '--controller-manager', '/controller_manager', '--controller-manager-timeout', '30'],
        output='screen',
        condition=IfCondition(LaunchConfiguration('use_mock_hardware'))
    )

    # UR10e Gripper Controller spawner (Active in mock simulation mode)
    ur10e_gripper_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['ur10e_robotiq_controller', '--controller-manager', '/controller_manager', '--controller-manager-timeout', '30'],
        output='screen',
        condition=IfCondition(LaunchConfiguration('use_mock_hardware'))
    )

    # Robotiq gripper bridge for real hardware mode (publishes finger transforms)
    robotiq_gripper_bridge_node = Node(
        package='workcell_urdf',
        executable='robotiq_gripper_bridge.py',
        name='robotiq_gripper_bridge',
        output='screen',
        condition=UnlessCondition(LaunchConfiguration('use_mock_hardware'))
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', LaunchConfiguration('rvizconfig')],
        condition=IfCondition(LaunchConfiguration('gui'))
    )

    # Delay RViz start after joint_state_broadcaster is spawned to avoid initial TF errors
    delay_rviz_after_joint_state_broadcaster = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[rviz_node],
        )
    )

    # Autonomous Planning & HMI WebSocket Bridge Process (Mock vs Physical hardware flags)
    hmi_bridge_mock = ExecuteProcess(
        cmd=[
            'python3', '/home/mullai/fika/fika_autonomous_core/rviz_hmi_server.py',
            '--trajectory-profile', LaunchConfiguration('trajectory_profile'),
            PythonExpression(["'--step-mode' if '", LaunchConfiguration('step_mode'), "' == 'true' else ''"]),
            PythonExpression(["'--real-scale' if '", LaunchConfiguration('use_real_scale'), "' == 'true' else ''"]),
            PythonExpression(["'--real-vision' if '", LaunchConfiguration('use_real_vision'), "' == 'true' else ''"]),
        ],
        output='screen',
        condition=IfCondition(PythonExpression([
            "'", LaunchConfiguration('start_bridge'), "' == 'true' and '",
            LaunchConfiguration('use_mock_hardware'), "' == 'true'"
        ]))
    )

    hmi_bridge_real = ExecuteProcess(
        cmd=[
            'python3', '/home/mullai/fika/fika_autonomous_core/rviz_hmi_server.py',
            '--real-robot', '--single-cup', '--real-scale', '--real-vision',
            '--trajectory-profile', LaunchConfiguration('trajectory_profile'),
            PythonExpression(["'--step-mode' if '", LaunchConfiguration('step_mode'), "' == 'true' else ''"]),
        ],
        output='screen',
        condition=IfCondition(PythonExpression([
            "'", LaunchConfiguration('start_bridge'), "' == 'true' and '",
            LaunchConfiguration('use_mock_hardware'), "' == 'false'"
        ]))
    )

    return LaunchDescription([
        model_arg,
        rviz_config_arg,
        controllers_arg,
        use_mock_hardware_arg,
        gui_arg,
        start_bridge_arg,
        use_real_scale_arg,
        use_real_vision_arg,
        trajectory_profile_arg,
        step_mode_arg,
        robot_state_publisher_node,
        ros2_control_node,
        joint_state_broadcaster_spawner,
        ur10_controller_spawner,
        ur10e_controller_spawner,
        ur10_gripper_spawner,
        ur10e_gripper_spawner,
        robotiq_gripper_bridge_node,
        delay_rviz_after_joint_state_broadcaster,
        hmi_bridge_mock,
        hmi_bridge_real,
    ])
