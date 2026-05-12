import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    pkg_dir = get_package_share_directory('yolo_coord_transform')
    
    # Path to the parameters YAML file
    config_file = os.path.join(pkg_dir, 'config', 'transform_params.yaml')

    node = Node(
        package='yolo_coord_transform',
        executable='yolo_coord_transform_node',
        name='yolo_coord_transform_node',
        output='screen',
        parameters=[config_file]
    )

    return LaunchDescription([
        node
    ])
