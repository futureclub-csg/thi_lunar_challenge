from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    RegisterEventHandler,
    TimerAction,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import FindExecutable


def generate_launch_description():
    gui = LaunchConfiguration('gui')
    world = LaunchConfiguration('world')
    camera_bridge_enabled = LaunchConfiguration('camera_bridge')
    rviz = LaunchConfiguration('rviz')

    robot_description = ParameterValue(Command([
        FindExecutable(name='xacro'), ' ',
        PathJoinSubstitution([
            FindPackageShare('rover_description'), 'urdf', 'lunar_rover.urdf.xacro'
        ])
    ]), value_type=str)

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
    )

    clock_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        output='screen',
        arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
    )

    scan_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        output='screen',
        arguments=['/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan'],
        parameters=[{'use_sim_time': True}],
    )

    camera_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        output='screen',
        condition=IfCondition(camera_bridge_enabled),
        arguments=[
            '/front_camera@sensor_msgs/msg/Image[gz.msgs.Image',
            '/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
        ],
        remappings=[
            ('/front_camera', '/front_camera/image_raw'),
            ('/camera_info', '/front_camera/camera_info'),
        ],
        parameters=[{'use_sim_time': True}],
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        output='screen',
        condition=IfCondition(rviz),
        arguments=[
            '-d',
            PathJoinSubstitution([
                FindPackageShare('rover_gazebo'), 'rviz', 'rover.rviz'
            ]),
        ],
        parameters=[{'use_sim_time': True}],
    )

    scan_rays = Node(
        package='rover_gazebo',
        executable='scan_rays',
        name='scan_rays',
        output='screen',
        condition=IfCondition(rviz),
        parameters=[{'use_sim_time': True}],
    )

    gz_gui = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            FindPackageShare('ros_gz_sim'), '/launch/gz_sim.launch.py'
        ]),
        condition=IfCondition(gui),
        launch_arguments={'gz_args': ['-r ', world, ' -v 4']}.items(),
    )

    gz_headless = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            FindPackageShare('ros_gz_sim'), '/launch/gz_sim.launch.py'
        ]),
        condition=UnlessCondition(gui),
        launch_arguments={'gz_args': ['-s -r ', world, ' -v 4']}.items(),
    )

    spawn_rover = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=['-name', 'lunar_rover', '-topic', 'robot_description', '-z', '0.30',
                   '-x', LaunchConfiguration('spawn_x'), '-y', LaunchConfiguration('spawn_y'), '-Y', LaunchConfiguration('spawn_yaw')],
    )

    controller_startup = ExecuteProcess(
        cmd=[
            'bash', '-lc',
            # The first /scan means the render context is initialised. Activating controllers earlier can stall behind that
            # initialisation: the controller manager's 5 s switch timeout then expires and leaves the leg controller claimed but inactive.
            'ros2 topic echo --once --qos-reliability best_effort /scan >/dev/null 2>&1; '
            'attempt=1; until '
            'ros2 run controller_manager spawner '
            'joint_state_broadcaster diff_drive_controller leg_position_controller '
            '--controller-manager /controller_manager '
            '--controller-manager-timeout 30 --activate-as-group; do '
            'echo "Controller startup attempt ${attempt} failed; retrying." >&2; '
            'attempt=$((attempt + 1)); '
            'sleep 3; '
            'done',
        ],
        output='screen',
    )

    start_controllers = TimerAction(
        period=8.0,
        actions=[controller_startup],
    )

    hold_legs_neutral = ExecuteProcess(
            cmd=['ros2', 'topic', 'pub', '--once', '/leg_position_controller/commands',
                 'std_msgs/msg/Float64MultiArray', '{data: [0.0, 0.0, 0.0, 0.0]}'],
            output='screen',
    )

    after_controllers = RegisterEventHandler(
        OnProcessExit(
            target_action=controller_startup,
            on_exit=[hold_legs_neutral, rviz_node],
        ),
    )

    motion_command_gate = Node(
        package='rover_gazebo',
        executable='motion_command_gate',
        output='screen',
        parameters=[{'use_sim_time': True}],
    )

    odom_relay = Node(
        package='rover_gazebo',
        executable='odom_relay',
        output='screen',
        parameters=[{
            'input_topic': '/diff_drive_controller/odom',
            'output_topic': '/odom',
            # No use_sim_time: the relay does not use time, and a node on simulation time must process the ~1000 Hz /clock
            # messages in Python (about 0.4 CPU cores).
        }],
    )

    # Terrain, rock and sky meshes referenced as model://<name>/... by the worlds. Appended, so a
    # GZ_SIM_RESOURCE_PATH set by the caller (e.g. terrain variants under test) takes precedence.
    models_path = AppendEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH',
        PathJoinSubstitution([FindPackageShare('rover_gazebo'), 'models']),
    )

    return LaunchDescription([
        models_path,
        DeclareLaunchArgument('gui', default_value='false', description='open the Gazebo window (default: headless Gazebo)'),
        DeclareLaunchArgument(
            'world',
            default_value=PathJoinSubstitution([
                FindPackageShare('rover_gazebo'), 'worlds', 'luna_training_scene_02.sdf'
            ]),
        ),
        DeclareLaunchArgument('camera_bridge', default_value='false'),
        DeclareLaunchArgument('spawn_x', default_value='0.0', description='rover start position x [m]'),
        DeclareLaunchArgument('spawn_y', default_value='0.0', description='rover start position y [m]'),
        DeclareLaunchArgument('spawn_yaw', default_value='0.0', description='rover start heading [rad]'),
        DeclareLaunchArgument('rviz', default_value='false'),
        gz_gui,
        gz_headless,
        clock_bridge,
        scan_bridge,
        camera_bridge,
        robot_state_publisher,
        spawn_rover,
        start_controllers,
        after_controllers,
        motion_command_gate,
        odom_relay,
        scan_rays,
    ])
