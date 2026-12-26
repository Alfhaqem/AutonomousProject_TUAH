"""Start everything for a patrol: Gazebo, RViz, the EKF and the patrol nodes."""
import os
import time

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EqualsSubstitution, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    patrol = FindPackageShare('tuah_patrol')
    gz = FindPackageShare('tuah_gazebo')
    bag = os.path.expanduser(time.strftime('~/tuah_ws/bags/%Y-%m-%d_%H-%M-%S'))    # one new folder per run
    route = {'route_file': ['patrol_route_', LaunchConfiguration('route'), '.json']}
    return LaunchDescription([
        DeclareLaunchArgument('laps', default_value='5', description='laps to drive (replaces laps in patrol.yaml)'),
        DeclareLaunchArgument('mode', default_value='follow_route', description='follow_route or nav2'),
        DeclareLaunchArgument('route', default_value='north', description='north or south (south: follow_route only)'),
        DeclareLaunchArgument('record', default_value='false', description='true = record the run in ~/tuah_ws/bags'),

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
                         route, {'laps': ParameterValue(LaunchConfiguration('laps'), value_type=int),
                                 'mode': LaunchConfiguration('mode')}]),

        # 4. The logger: a CSV row and photos at every checkpoint
        Node(package='tuah_patrol', executable='patrol_logger', output='screen',
             parameters=[PathJoinSubstitution([patrol, 'config', 'patrol.yaml']), route]),

        # 5. Checkpoint names and the driven trail for RViz
        Node(package='tuah_patrol', executable='route_markers', output='screen',
             parameters=[PathJoinSubstitution([patrol, 'config', 'patrol.yaml']), route]),

        # 6. Alerts: road blocked, off the route, steep ground
        Node(package='tuah_patrol', executable='patrol_alerts', output='screen',
             parameters=[PathJoinSubstitution([patrol, 'config', 'patrol.yaml']),
                         route, {'mode': LaunchConfiguration('mode')}]),

        # 7. Record the run for the Phase 8 plots. No camera pictures: they are huge and the logger saves photos
        ExecuteProcess(
            cmd=['ros2', 'bag', 'record', '-o', bag, '--topics',
                 '/odom', '/odometry/filtered', '/ground_truth', '/cmd_vel', '/scan', '/imu', '/patrol_status',
                 '/patrol_alert', '/camera_pan', '/tf', '/tf_static', '/clock'],
            output='screen', condition=IfCondition(LaunchConfiguration('record'))),
    ])
