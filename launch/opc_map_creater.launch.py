import os
import launch
import launch_ros

from launch import LaunchDescription
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():

    ld = LaunchDescription()

    opc_map_creater_params = LaunchConfiguration(
        'opc_map_creater_params',
        default=os.path.join(
            get_package_share_directory('opc_ros2'),
            'config',
            'params.yaml'
        )
    )

    opc_map_creater_node = Node(
        package='opc_ros2',
        executable='opc_map_creater_node',
        name='opc_map_creater_node',
        output='screen',
        parameters=[opc_map_creater_params]
    )

    ld.add_action(opc_map_creater_node)

    return ld