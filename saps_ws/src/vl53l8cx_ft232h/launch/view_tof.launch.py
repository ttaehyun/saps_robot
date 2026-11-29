import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    try:
        pkg_share = get_package_share_directory('vl53l8cx_ft232h')
        rviz_config = os.path.join(pkg_share, 'rviz', 'vl53l8cx.rviz')
    except Exception:
        pkg_dir = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        rviz_config = os.path.join(pkg_dir, 'rviz', 'vl53l8cx.rviz')

    return LaunchDescription([
        Node(
            package='vl53l8cx_ft232h',
            executable='vl53l8cx_node.py',
            name='vl53l8cx_node',
            output='screen'
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_config],
            output='screen'
        ),
    ])
