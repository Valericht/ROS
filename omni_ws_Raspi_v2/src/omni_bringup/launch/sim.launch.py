"""R-R16: tumpukan yang SAMA dengan robot nyata di atas simulator (use_sim_time).
Simulator (repo/paket omni_sim, terpisah) harus menerbitkan: /odom_raw, /imu/data, /range/*, /camera/image_raw +
/camera/camera_info, dan menerima /cmd_vel. Argumen sim_pkg/sim_launch menunjuk launch simulator.
BELUM diuji (simulator tidak ada di paket yang diterima)."""
import os

from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _inc(pkg, name, args=None):
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(share(pkg), 'launch', name)),
                                    launch_arguments=(args or {}).items())


def _spawn(context, *a, **k):
    out = []
    sim_pkg = LaunchConfiguration('sim_pkg').perform(context)
    if sim_pkg:
        out.append(_inc(sim_pkg, LaunchConfiguration('sim_launch').perform(context)))
    return out


def generate_launch_description():
    prof = LaunchConfiguration('profile')
    common = {'use_sim_time': 'true', 'profile': prof}
    return LaunchDescription([
        DeclareLaunchArgument('profile', default_value=os.path.join(share('omni_bringup'), 'config', 'field.yaml')),
        DeclareLaunchArgument('sim_pkg', default_value=''),
        DeclareLaunchArgument('sim_launch', default_value='sim.launch.py'),
        DeclareLaunchArgument('model', default_value=''),
        OpaqueFunction(function=_spawn),
        _inc('omni_description', 'description.launch.py', {'use_sim_time': 'true'}),
        Node(package='omni_bringup', executable='sim_stub', name='omni_bridge', output='screen',
             parameters=[{'use_sim_time': True}]),
        _inc('omni_vision', 'vision.launch.py', {**common, 'model': LaunchConfiguration('model')}),
        _inc('omni_localization', 'localization.launch.py', common),
        _inc('omni_nav', 'nav.launch.py', {'use_sim_time': 'true'}),
        _inc('omni_mission', 'mission.launch.py', common),
    ])
