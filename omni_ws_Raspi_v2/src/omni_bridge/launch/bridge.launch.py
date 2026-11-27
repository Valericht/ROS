import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _spawn(context, *a, **k):
    cfg = os.path.join(get_package_share_directory('omni_bridge'), 'config', 'bridge.yaml')
    prof = LaunchConfiguration('profile').perform(context)
    extra = [prof] if prof and os.path.exists(prof) else []      # profil field.yaml menimpa
    return [Node(package='omni_bridge', executable='bridge_node', name='omni_bridge', output='screen',
                 parameters=[cfg, *extra, {'port': LaunchConfiguration('port').perform(context)}])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='/dev/omni_esp'),
        DeclareLaunchArgument('profile', default_value=''),
        OpaqueFunction(function=_spawn),
    ])
