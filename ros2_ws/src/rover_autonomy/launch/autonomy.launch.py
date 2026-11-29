"""Start the autonomy runtime with an autonomy implementation.

ros2 launch rover_autonomy autonomy.launch.py                                    # rover_autonomy/autonomy_implementation.py
ros2 launch rover_autonomy autonomy.launch.py implementation:=rover_autonomy.examples.lidar_report
ros2 launch rover_autonomy autonomy.launch.py implementation:=/workspace/thirover/my_algorithm.py
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('implementation', default_value='rover_autonomy.autonomy_implementation',
                              description='module name or .py file path, optionally followed by :ClassName'),
        DeclareLaunchArgument('control_rate_hz', default_value='20.0'),
        Node(
            package='rover_autonomy',
            executable='autonomy_runtime',
            name='autonomy_runtime',
            output='screen',
            emulate_tty=True,
            parameters=[{
                'use_sim_time': True,
                'implementation': LaunchConfiguration('implementation'),
                'control_rate_hz': LaunchConfiguration('control_rate_hz'),
            }],
        ),
    ])
