"""DESIGN §8.3: launch inferensi kotak di laptop (omni_infer -> /box/tracks).

ros2 launch omni_infer infer.launch.py [model:=/path/boxes_320.onnx] [rviz:=true]
Model default: share/omni_infer/models/boxes_320.onnx (taruh di models/, di-ignore git)."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _spawn(context, *a, **k):
    share = get_package_share_directory('omni_infer')
    cfg = os.path.join(share, 'config', 'infer.yaml')
    model = LaunchConfiguration('model').perform(context) or os.path.join(share, 'models', 'boxes_320.onnx')
    sim = LaunchConfiguration('use_sim_time').perform(context) == 'true'
    out = [Node(package='omni_infer', executable='infer', name='omni_infer', output='screen',
                parameters=[cfg, {'model_path': model, 'use_sim_time': sim}])]
    if LaunchConfiguration('rviz').perform(context) == 'true':
        out.append(Node(package='rviz2', executable='rviz2', name='rviz2', output='screen',
                        arguments=['-d', os.path.join(share, 'rviz', 'omni.rviz')]))
    return out


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('model', default_value=''),
        DeclareLaunchArgument('rviz', default_value='false'),
        OpaqueFunction(function=_spawn),
    ])
