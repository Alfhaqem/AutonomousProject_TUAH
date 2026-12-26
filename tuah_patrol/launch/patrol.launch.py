"""Start everything for a patrol: Gazebo, RViz, the EKF and the patrol node."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EqualsSubstitution, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    patrol = FindPackageShare('tuah_patrol')
    gz = FindPackageShare('tuah_gazebo')
    return LaunchDescription([
        DeclareLaunchArgument('laps', default_value='5', description='laps to drive (replaces laps in patrol.yaml)'),
        DeclareLaunchArgument('mode', default_value='follow_route', description='follow_route or nav2'),

        # 1. Gazebo, TUAH, the bridge, the EKF, GPS and RViz
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([gz, 'launch', 'gazebo.launch.py']))),

        # 2. Nav2, only in nav2 mode, once Gazebo and the EKF are up (the EKF starts after 8 s)
        TimerAction(period=15.0, condition=IfCondition(EqualsSubstitution(LaunchConfiguration('mode'), 'nav2')), actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(PathJoinSubstitution([gz, 'launch', 'nav2.launch.py'])))]),

        # 3. The patrol node. No delay needed: it waits until its data (and Nav2) are there
        Node(package='tuah_patrol', executable='patrol', output='screen',
             parameters=[PathJoinSubstitution([patrol, 'config', 'patrol.yaml']),
                         {'laps': ParameterValue(LaunchConfiguration('laps'), value_type=int),
                          'mode': LaunchConfiguration('mode')}]),
    ])
