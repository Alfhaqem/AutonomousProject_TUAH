"""Start everything for a patrol: Gazebo, RViz, the EKF and the patrol node."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    patrol = FindPackageShare('tuah_patrol')
    gz = FindPackageShare('tuah_gazebo')
    return LaunchDescription([
        DeclareLaunchArgument('laps', default_value='5', description='laps to drive (replaces laps in patrol.yaml)'),

        # 1. Gazebo, TUAH, the bridge, the EKF, GPS and RViz
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([gz, 'launch', 'gazebo.launch.py']))),

        # 2. The patrol node. No delay needed: it waits until the position and the LiDAR arrive
        Node(package='tuah_patrol', executable='patrol', output='screen',
             parameters=[PathJoinSubstitution([patrol, 'config', 'patrol.yaml']),
                         {'laps': ParameterValue(LaunchConfiguration('laps'), value_type=int)}]),
    ])
