"""R-R2: robot_state_publisher dari xacro + parameter config/robot.yaml."""
import os

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def build_urdf(share_dir, overrides=None):
    """Kembalikan teks URDF. overrides: dict argumen xacro (profil field.yaml)."""
    with open(os.path.join(share_dir, 'config', 'robot.yaml')) as f:
        cfg = yaml.safe_load(f)['robot']
    cam, us = cfg['camera'], cfg['ultrasonic']
    args = {
        'body_radius': cfg['body_radius_m'], 'wheel_radius': cfg['wheel_radius_m'],
        'wheel_width': cfg['wheel_width_m'], 'body_height': cfg['body_height_m'],
        'wheel_angle0_fw_deg': cfg['wheel_angles_fw_deg'][0],
        'wheel_angle1_fw_deg': cfg['wheel_angles_fw_deg'][1],
        'wheel_angle2_fw_deg': cfg['wheel_angles_fw_deg'][2],
        'cam_x': cam['x'], 'cam_y': cam['y'], 'cam_z': cam['z'],
        'cam_roll_deg': cam['roll_deg'], 'cam_pitch_deg': cam['pitch_deg'],
        'cam_yaw_deg': cam['yaw_deg'], 'us_z': us['z'], 'us_radius': us['radius_m'],
    }
    args.update(overrides or {})
    mappings = {k: str(v) for k, v in args.items()}
    doc = xacro.process_file(os.path.join(share_dir, 'urdf', 'omni3x.urdf.xacro'), mappings=mappings)
    return doc.toxml()


def _spawn(context, *a, **k):
    share = get_package_share_directory('omni_description')
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context) == 'true'
    return [Node(package='robot_state_publisher', executable='robot_state_publisher',
                 parameters=[{'robot_description': build_urdf(share), 'use_sim_time': use_sim_time}],
                 output='screen')]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        OpaqueFunction(function=_spawn),
    ])
