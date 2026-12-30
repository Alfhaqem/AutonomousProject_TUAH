"""Start everything for a patrol: Gazebo, RViz, the EKF and the patrol nodes."""
import os
import time

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, GroupAction, IncludeLaunchDescription, TimerAction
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
    return LaunchDescription([
        DeclareLaunchArgument('laps', default_value='1', description='laps to drive (replaces laps in patrol.yaml)'),
        DeclareLaunchArgument('mode', default_value='follow_route', description='follow_route or nav2'),
        DeclareLaunchArgument('record', default_value='false', description='true = record the run in ~/tuah_ws/bags'),
        DeclareLaunchArgument('people', default_value='false', description='true = people walk across the road'),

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

        # 4. The logger: a CSV row and photos at every checkpoint
        Node(package='tuah_patrol', executable='patrol_logger', output='screen',
             parameters=[PathJoinSubstitution([patrol, 'config', 'patrol.yaml'])]),

        # 5. Checkpoint names and the driven trail for RViz
        Node(package='tuah_patrol', executable='route_markers', output='screen',
             parameters=[PathJoinSubstitution([patrol, 'config', 'patrol.yaml'])]),

        # 6. Alerts: road blocked, off the route, steep ground
        Node(package='tuah_patrol', executable='patrol_alerts', output='screen',
             parameters=[PathJoinSubstitution([patrol, 'config', 'patrol.yaml']),
                         {'mode': LaunchConfiguration('mode')}]),

        # 7. Look for people in the camera image
        Node(package='tuah_patrol', executable='people_detector', output='screen',
             parameters=[PathJoinSubstitution([patrol, 'config', 'patrol.yaml'])]),

        # 8. Only with people:=true: one person, moved to random places in front of TUAH
        GroupAction(condition=IfCondition(LaunchConfiguration('people')), actions=[
            Node(package='ros_gz_sim', executable='create', output='screen',
                 arguments=['-world', 'umpsa_campus', '-name', 'walker', '-z', '-50',
                            '-file', PathJoinSubstitution([gz, 'models', 'person', 'model.sdf'])]),
            Node(package='ros_gz_bridge', executable='parameter_bridge', name='walker_bridge',
                 arguments=['/world/umpsa_campus/set_pose@ros_gz_interfaces/srv/SetEntityPose']),
            Node(package='tuah_patrol', executable='random_people', output='screen',
                 parameters=[PathJoinSubstitution([patrol, 'config', 'patrol.yaml'])])]),

        # 9. Record the run for the Phase 8 plots. No camera pictures: they are huge and the logger saves photos
        ExecuteProcess(
            cmd=['ros2', 'bag', 'record', '-o', bag, '--topics',
                 '/odom', '/odometry/filtered', '/ground_truth', '/cmd_vel', '/scan', '/low_scan', '/low_scan_down',
                 '/imu', '/patrol_status', '/patrol_alert', '/camera_pan', '/joint_states',
                 '/tf', '/tf_static', '/clock'],
            output='screen', condition=IfCondition(LaunchConfiguration('record'))),
    ])
