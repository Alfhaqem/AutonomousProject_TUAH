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
    gui_file = PathJoinSubstitution([gz, 'config', 'gui.config'])  # Gazebo window layout, camera starts at the gate
    rviz_file = PathJoinSubstitution([desc, 'rviz', 'tuah_sim.rviz'])  # odom view for driving; display.launch.py keeps tuah.rviz

    robot_description = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)

    spawn = Node(package='ros_gz_sim', executable='create',
                 arguments=['-topic', 'robot_description', '-name', 'tuah',
                            '-x', '-973.2', '-y', '-617.4', '-z', '0.0', '-Y', '0.393'])

    return LaunchDescription([
        # 1. Where Gazebo finds model://umpsa_pekan
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', PathJoinSubstitution([gz, 'models'])),

        # 2. Gazebo with the campus world (-r = start running, not paused)
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py'])),
            launch_arguments={'gz_args': ['-r ', world, ' --gui-config ', gui_file]}.items()),

        # 3. Robot description + TF (same as Phase 2, but on simulation time)
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description, 'use_sim_time': True}]),

        # 4. Spawn TUAH at the main campus entrance (west gate), on the inbound lane 10 m inside the gate,
        #    facing into campus. Ground there is at z = -0.10, so spawn 10 cm above it. Yaw 0.393 rad = 23 deg.
        spawn,

        # 5. Once TUAH is in the world, so Gazebo is ready: the Gazebo <-> ROS bridge. Started together with
        #    Gazebo it sometimes never got /clock.
        # 6. EKF: wheel odometry + IMU + GPS -> odom -> base_footprint. 5 s after the bridge, because without
        #    /clock it can hang on "Waiting for clock to start..."
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[
            Node(package='ros_gz_bridge', executable='parameter_bridge',
                 parameters=[{'config_file': bridge_file, 'use_sim_time': True}]),
            TimerAction(period=5.0, actions=[
                Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node',
                     parameters=[PathJoinSubstitution([gz, 'config', 'ekf.yaml'])])]),
        ])),

        # 7. GPS latitude/longitude -> x, y in the odom frame, for the EKF. It also switches the EKF on
        Node(package='tuah_gazebo', executable='gps_to_odom.py',
             parameters=[{'origin_lat': 3.5478545, 'origin_lon': 103.4340008,   # same as umpsa_campus.sdf
                          'spawn_x': -973.2, 'spawn_y': -617.4, 'spawn_yaw': 0.393,
                          'stddev': 0.02}]),

        # 8. RViz
        Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_file],
             parameters=[{'use_sim_time': True}]),
    ])
