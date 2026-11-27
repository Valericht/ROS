"""R-R1/F6: tumpukan minimal robot nyata untuk misi v2 — TANPA Nav2, TANPA box_detector.

Kamera -> rektifikasi -> apriltag + floor_seg (omni_vision), bridge serial ESP, deskripsi robot,
lalu omni_mission (FSM hold-based). Inferensi kotak dijalankan di laptop (omni_infer -> /box/tracks).
ros2 launch omni_bringup real_vision.launch.py  [profile:=... camera_driver:=camera_ros record_bag:=false]"""
import os

from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _inc(pkg, name, args=None):
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(share(pkg), 'launch', name)),
                                    launch_arguments=(args or {}).items())


def generate_launch_description():
    prof = LaunchConfiguration('profile')
    common = {'use_sim_time': 'false', 'profile': prof}
    return LaunchDescription([
        DeclareLaunchArgument('profile', default_value=os.path.join(share('omni_bringup'), 'config', 'field.yaml')),
        DeclareLaunchArgument('camera_driver', default_value='camera_ros'),
        DeclareLaunchArgument('port', default_value='/dev/omni_esp'),
        DeclareLaunchArgument('record_bag', default_value='true'),
        _inc('omni_description', 'description.launch.py', {'use_sim_time': 'false'}),
        _inc('omni_bridge', 'bridge.launch.py', {'port': LaunchConfiguration('port'), 'profile': prof}),
        _inc('omni_vision', 'vision.launch.py', {**common, 'camera_driver': LaunchConfiguration('camera_driver')}),
        _inc('omni_mission', 'mission.launch.py', common),
        # sengaja TIDAK meng-include omni_localization, omni_nav, atau box_detector (AGENTS §1.2, §8).
        Node(package='omni_bringup', executable='system_monitor', name='system_monitor', output='screen'),
        ExecuteProcess(cmd=['ros2', 'run', 'omni_bringup', 'bag_ring'], output='log',
                       condition=IfCondition(LaunchConfiguration('record_bag'))),
    ])
