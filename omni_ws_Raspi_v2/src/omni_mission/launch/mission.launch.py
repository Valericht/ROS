import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _spawn(context, *a, **k):
    cfg = os.path.join(get_package_share_directory('omni_mission'), 'config', 'mission.yaml')
    sim = LaunchConfiguration('use_sim_time').perform(context) == 'true'
    return [Node(package='omni_mission', executable='omni_mission', name='omni_mission', output='screen',
                 parameters=[cfg, {'use_sim_time': sim}])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        OpaqueFunction(function=_spawn),
    ])
