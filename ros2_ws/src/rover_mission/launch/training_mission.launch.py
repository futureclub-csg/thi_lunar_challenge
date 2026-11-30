"""Start the simulation with a training mission: rover at the mission's start pose, stations spawned, beacon and evaluation running.

ros2 launch rover_mission training_mission.launch.py mission:=l1_direct      # id or number (see missions/)
Normally started through ./scripts/run_training_simulation.sh --mission <id or number>.
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from rover_mission.mission_definition import find_mission

WORLD_NAME = 'luna_training_scene_02'
GROUND_TRUTH_TOPIC = '/sim/ground_truth/poses'


def mission_actions(context):
    share = Path(get_package_share_directory('rover_mission'))
    models = Path(get_package_share_directory('rover_gazebo')) / 'models'
    mission = find_mission(share / 'missions', LaunchConfiguration('mission').perform(context))
    results_dir = LaunchConfiguration('results_dir').perform(context)

    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(Path(get_package_share_directory('rover_gazebo')) / 'launch' / 'gazebo_rover.launch.py')),
        launch_arguments={
            'gui': LaunchConfiguration('gui'), 'rviz': LaunchConfiguration('rviz'), 'camera_bridge': 'true',
            'spawn_x': str(mission.spawn.x_m), 'spawn_y': str(mission.spawn.y_m), 'spawn_yaw': str(mission.spawn.yaw_rad),
        }.items())

    ground_truth_bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', output='screen',
        arguments=[f'/world/{WORLD_NAME}/dynamic_pose/info@geometry_msgs/msg/PoseArray[gz.msgs.Pose_V'],
        remappings=[(f'/world/{WORLD_NAME}/dynamic_pose/info', GROUND_TRUTH_TOPIC)])

    mission_node = Node(
        package='rover_mission', executable='mission_node', output='screen', emulate_tty=True,
        parameters=[{'mission': mission.id, 'world_name': WORLD_NAME, 'results_dir': results_dir,
                     'ground_truth_topic': GROUND_TRUTH_TOPIC}])

    stations = [
        Node(package='ros_gz_sim', executable='create', output='screen',
             arguments=['-file', str(models / target.model / 'model.sdf'), '-name', target.id, '-x', str(target.x_m), '-y', str(target.y_m),
                        '-z', str(target.z_m), '-Y', str(target.yaw_rad)])
        for target in mission.targets]

    return [LogInfo(msg=f'Mission {mission.number}: {mission.title} (Level {mission.level})\n{mission.summary}'),
            simulation, ground_truth_bridge, mission_node, *stations]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mission', description='mission id or number'),
        DeclareLaunchArgument('gui', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('results_dir', default_value='', description='directory for the mission result file (empty: none)'),
        OpaqueFunction(function=mission_actions),
    ])
