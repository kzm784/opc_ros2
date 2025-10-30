# launch/opc_visible_publisher.launch.py
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    default_params = os.path.join(
        get_package_share_directory('opc_ros2'), 'config', 'opc_publisher_params.yaml'
    )

    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default_params),
        Node(
            package='opc_ros2',
            executable='opc_publisher_node',
            name='opc_publisher_node',
            output='screen',
            parameters=[LaunchConfiguration('params_file')],
        )
    ])