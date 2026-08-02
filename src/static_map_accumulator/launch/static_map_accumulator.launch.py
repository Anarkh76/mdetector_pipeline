"""Launch static_map_accumulator with config."""
import os
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    pkg_dir = get_package_share_directory('static_map_accumulator')
    config_path = os.path.join(pkg_dir, 'config', 'static_map_accumulator.yaml')

    return LaunchDescription([
        Node(
            package='static_map_accumulator',
            executable='static_map_accumulator',
            name='static_map_accumulator',
            output='screen',
            parameters=[config_path],
        ),
    ])
