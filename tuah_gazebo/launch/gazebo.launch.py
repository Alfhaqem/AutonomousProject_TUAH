from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable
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
    rviz_file = PathJoinSubstitution([desc, 'rviz', 'tuah.rviz'])

    robot_description = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)

    return LaunchDescription([
        # 1. Where Gazebo finds model://umpsa_pekan
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', PathJoinSubstitution([gz, 'models'])),

        # 2. Gazebo with the campus world (-r = start running, not paused)
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py'])),
            launch_arguments={'gz_args': ['-r ', world]}.items()),

        # 3. Robot description + TF (same as Phase 2, but on simulation time)
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description, 'use_sim_time': True}]),

        # 4. Spawn TUAH at the main campus entrance (east gate), on the inbound lane 8 m inside the gate,
        #    facing into campus. Ground there is at z = -0.23, so spawn 10 cm above it. Yaw -2.74 rad = -157 deg.
        Node(package='ros_gz_sim', executable='create',
             arguments=['-topic', 'robot_description', '-name', 'tuah',
                        '-x', '153.8', '-y', '-167.8', '-z', '-0.13', '-Y', '-2.74']),

        # 5. Gazebo <-> ROS bridge
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             parameters=[{'config_file': bridge_file, 'use_sim_time': True}]),

        # 6. RViz
        Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_file],
             parameters=[{'use_sim_time': True}]),
    ])
