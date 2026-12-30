"""Start the dashboard, next to patrol.launch.py or gazebo.launch.py: http://localhost:8080 ."""
from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        Node(package='tuah_patrol', executable='dashboard', output='screen',
             parameters=[PathJoinSubstitution([FindPackageShare('tuah_patrol'), 'config', 'patrol.yaml'])]),
    ])
