from launch import LaunchDescription
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode


def generate_launch_description():
    container = ComposableNodeContainer(
        name='temperature_container',
        namespace='',
        package='rclcpp_components',
        executable='component_container',
        composable_node_descriptions=[
            ComposableNode(
                package='my_robot_practice',
                plugin='my_robot_practice::TemperatureSensor',
                name='temperature_sensor',
                extra_arguments=[{'use_intra_process_comms': True}],
            ),
            # TODO: TemperatureMonitor కోసం ఇలాగే ఇంకో ComposableNode రాయండి
            ComposableNode(
                package='my_robot_practice',
                plugin='my_robot_practice::TemperatureMonitor',
                name='temperature_monitor',
                extra_arguments=[{'use_intra_process_comms': True}],
            )
        ],
    )
    return LaunchDescription([container])