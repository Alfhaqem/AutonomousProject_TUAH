import os

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

NAV2_NODES = ['controller_server', 'smoother_server', 'planner_server', 'route_server', 'behavior_server',
              'velocity_smoother', 'collision_monitor', 'bt_navigator', 'waypoint_follower',
              'docking_server', 'following_server']
JAZZY = os.environ.get('ROS_DISTRO') == 'jazzy'


def generate_launch_description():
    gz = FindPackageShare('tuah_gazebo')
    return LaunchDescription([
        Node(package='nav2_map_server', executable='map_server', name='map_server',
             parameters=[{'yaml_filename': PathJoinSubstitution([gz, 'maps', 'campus_nav.yaml']), 'use_sim_time': True}]),

        Node(package='tf2_ros', executable='static_transform_publisher', name='map_to_odom',
             arguments=['--frame-id', 'map', '--child-frame-id', 'odom']),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([FindPackageShare('nav2_bringup'), 'launch', 'navigation_launch.py'])),
            launch_arguments={'params_file': PathJoinSubstitution([gz, 'config', 'nav2_params.yaml']),
                              'use_sim_time': 'true',
                              'use_keepout_zones': 'False', 'use_speed_zones': 'False'}.items()),

        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_map' if JAZZY else 'lifecycle_manager_navigation',
             parameters=[{'autostart': True, 'use_sim_time': True,
                          'node_names': ['map_server'] + ([] if JAZZY else NAV2_NODES)}]),
    ])
