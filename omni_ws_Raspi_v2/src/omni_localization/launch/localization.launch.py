"""R-R4 + R-R7: EKF odom, EKF map, tag_localizer."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _spawn(context, *a, **k):
    share = get_package_share_directory('omni_localization')
    cfg = lambda n: os.path.join(share, 'config', n)  # noqa: E731
    sim = LaunchConfiguration('use_sim_time').perform(context) == 'true'
    prof = LaunchConfiguration('profile').perform(context)
    extra = [prof] if prof and os.path.exists(prof) else []
    return [
        Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node_odom',
             output='screen', parameters=[cfg('ekf_odom.yaml'), {'use_sim_time': sim}],
             remappings=[('set_pose', '/_unused_set_pose')]),       # jangan terima /set_pose lapis map
        Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node_map',
             output='screen', parameters=[cfg('ekf_map.yaml'), {'use_sim_time': sim}],
             remappings=[('odometry/filtered', '/odometry/global')]),
        Node(package='omni_localization', executable='tag_localizer', name='tag_localizer', output='screen',
             parameters=[cfg('localization.yaml'), *extra,
                         {'tag_map_file': LaunchConfiguration('tag_map').perform(context), 'use_sim_time': sim}]),
    ]


def generate_launch_description():
    share = get_package_share_directory('omni_localization')
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('tag_map', default_value=os.path.join(share, 'config', 'tag_map.yaml')),
        DeclareLaunchArgument('profile', default_value=''),   # field.yaml dari omni_bringup (menimpa)
        OpaqueFunction(function=_spawn),
    ])
