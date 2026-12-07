from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription(
        [
            Node(
                package='robot_sensors',
                executable='imu_data_node',
                name='imu_data_node',
                output='screen',
            ),
            Node(
                package='robot_sensors',
                executable='imu_plot_node',
                name='imu_plot_node',
                output='screen',
            ),
        ]
    )
