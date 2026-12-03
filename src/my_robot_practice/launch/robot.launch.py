import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

controllers_yaml = os.path.join(
    get_package_share_directory('my_robot_practice'), 'config', 'controllers.yaml')

def generate_launch_description():
    urdf_path = os.path.join(
        get_package_share_directory('my_robot_practice'), 'urdf', 'my_robot.urdf')
    with open(urdf_path) as f:
        robot_description = f.read()

    return LaunchDescription([
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description}]),
        Node(package='controller_manager', executable='ros2_control_node',
            parameters=[controllers_yaml],
            remappings=[('~/robot_description', '/robot_description')]),
        Node(package='controller_manager', executable='spawner',
            arguments=['joint_state_broadcaster']),
        Node(package='controller_manager', executable='spawner',
            arguments=['diff_drive_controller']),
        Node(package='my_robot_practice', executable='urdf_inspector',
             parameters=[{'robot_description': robot_description}]),
    ])