from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config = Path(
        get_package_share_directory('usb_cam'),
        'config', 'params_webcam.yaml'
    )

    return LaunchDescription([
        Node(
            package='usb_cam',
            executable='usb_cam_node_exe',
            name='webcam',
            output='screen',
            parameters=[config],
            remappings=[
                ('image_raw',              '/webcam/image_raw'),
                ('image_raw/compressed',   '/webcam/image_compressed'),
                ('camera_info',            '/webcam/camera_info'),
            ],
        )
    ])
