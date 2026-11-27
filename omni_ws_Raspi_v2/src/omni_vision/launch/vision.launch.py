"""R-R1/R-R6/R-R7/R-R9: kamera -> rektifikasi -> apriltag, floor_seg (/vision/scan + /vision/obstacles).

v2: box_detector TIDAK dijalankan di Pi (RAM 1 GB). Inferensi kotak ada di laptop (omni_infer -> /box/tracks)."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _nodes(context, *a, **k):
    share = get_package_share_directory('omni_vision')
    cfg = lambda n: os.path.join(share, 'config', n)  # noqa: E731
    sim = LaunchConfiguration('use_sim_time').perform(context) == 'true'
    driver = LaunchConfiguration('camera_driver').perform(context)
    cam_info = LaunchConfiguration('camera_info').perform(context) or cfg('camera_info.yaml')
    use_sim = {'use_sim_time': sim}
    prof = LaunchConfiguration('profile').perform(context)
    extra = [prof] if prof and os.path.exists(prof) else []      # profil field.yaml menimpa
    out = []
    if not sim:     # di simulasi, Gazebo yang menerbitkan /camera/image_raw
        if driver == 'v4l2_camera':
            out.append(Node(package='v4l2_camera', executable='v4l2_camera_node', name='camera', output='screen',
                            parameters=[{'image_size': [640, 480], 'camera_frame_id': 'camera_optical_frame'}],
                            remappings=[('image_raw', '/camera/image_raw'), ('camera_info', '/camera/camera_info')]))
        else:       # camera_ros (libcamera, CSI)
            out.append(Node(package='camera_ros', executable='camera_node', name='camera', output='screen',
                            parameters=[{'width': 640, 'height': 480, 'format': 'BGR888', 'camera_frame_id': 'camera_optical_frame'}],
                            remappings=[('~/image_raw', '/camera/image_raw'), ('~/camera_info', '/camera/camera_info')]))
    out += [
        Node(package='omni_vision', executable='image_rectifier', name='image_rectifier', output='screen',
             parameters=[cfg('vision.yaml'), *extra, {'camera_info_file': cam_info}, use_sim]),
        Node(package='apriltag_ros', executable='apriltag_node', name='apriltag', output='screen',
             parameters=[cfg('apriltag.yaml'), *extra, use_sim],
             remappings=[('image_rect', '/camera/image_rect'), ('camera_info', '/camera/camera_info_rect')]),
        Node(package='omni_vision', executable='floor_seg', name='floor_seg', output='screen',
             parameters=[cfg('vision.yaml'), *extra, use_sim]),
    ]
    return out


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('camera_driver', default_value='camera_ros'),   # diverifikasi di Fase 0 (R-R1)
        DeclareLaunchArgument('camera_info', default_value=''),
        DeclareLaunchArgument('profile', default_value=''),
        OpaqueFunction(function=_nodes),
    ])
