"""R-R8: Nav2 (map_server, planner, controller MPPI Omni, behavior, bt_navigator, velocity_smoother,
collision_monitor) dengan rantai cmd_vel dan peta tetap."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    share = get_package_share_directory('omni_nav')
    sim = LaunchConfiguration('use_sim_time')
    params = RewrittenYaml(
        source_file=LaunchConfiguration('params_file'),
        root_key='',
        param_rewrites={
            'use_sim_time': sim,
            'yaml_filename': LaunchConfiguration('map'),
            'default_nav_to_pose_bt_xml': LaunchConfiguration('bt_xml'),
        },
        convert_types=True)
    common = {'output': 'screen', 'parameters': [params]}
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('map', default_value=os.path.join(share, 'config', 'maps', 'field.yaml')),
        DeclareLaunchArgument('params_file', default_value=os.path.join(share, 'config', 'nav2_params.yaml')),
        DeclareLaunchArgument('bt_xml', default_value=os.path.join(share, 'behavior_trees', 'navigate_limited_recovery.xml')),
        Node(package='nav2_map_server', executable='map_server', name='map_server', **common),
        Node(package='nav2_controller', executable='controller_server', name='controller_server',
             remappings=[('cmd_vel', 'cmd_vel_nav')], **common),
        Node(package='nav2_planner', executable='planner_server', name='planner_server', **common),
        Node(package='nav2_behaviors', executable='behavior_server', name='behavior_server',
             remappings=[('cmd_vel', 'cmd_vel_nav')], **common),
        Node(package='nav2_bt_navigator', executable='bt_navigator', name='bt_navigator', **common),
        Node(package='nav2_velocity_smoother', executable='velocity_smoother', name='velocity_smoother',
             remappings=[('cmd_vel', 'cmd_vel_nav'), ('cmd_vel_smoothed', 'cmd_vel_smoothed')], **common),
        Node(package='nav2_collision_monitor', executable='collision_monitor', name='collision_monitor', **common),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_navigation',
             output='screen', parameters=[params]),
    ])
