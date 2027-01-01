from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, RegisterEventHandler, SetEnvironmentVariable, TimerAction
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    desc = FindPackageShare('tuah_description')
    gz = FindPackageShare('tuah_gazebo')

    xacro_file = PathJoinSubstitution([desc, 'urdf', 'tuah.urdf.xacro'])
    world = PathJoinSubstitution([gz, 'worlds', 'umpsa_campus.sdf'])
    bridge_file = PathJoinSubstitution([gz, 'config', 'bridge.yaml'])
    gui_file = PathJoinSubstitution([gz, 'config', 'gui.config'])
    rviz_file = PathJoinSubstitution([desc, 'rviz', 'tuah_sim.rviz'])

    robot_description = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)

    spawn = Node(package='ros_gz_sim', executable='create',
                 arguments=['-topic', 'robot_description', '-name', 'tuah',
                            '-x', '-973.2', '-y', '-617.4', '-z', '0.0', '-Y', '0.393'])

    return LaunchDescription([
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', PathJoinSubstitution([gz, 'models'])),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py'])),
            launch_arguments={'gz_args': ['-r ', world, ' --gui-config ', gui_file]}.items()),

        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description, 'use_sim_time': True}]),

        spawn,

        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[
            Node(package='ros_gz_bridge', executable='parameter_bridge',
                 parameters=[{'config_file': bridge_file, 'use_sim_time': True}]),
            TimerAction(period=5.0, actions=[
                Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node',
                     parameters=[PathJoinSubstitution([gz, 'config', 'ekf.yaml'])])]),
        ])),

        Node(package='tuah_gazebo', executable='gps_to_odom.py',
             parameters=[{'origin_lat': 3.5478545, 'origin_lon': 103.4340008,
                          'spawn_x': -973.2, 'spawn_y': -617.4, 'spawn_yaw': 0.393,
                          'stddev': 0.02}]),

        Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_file],
             parameters=[{'use_sim_time': True}]),
    ])
