import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('saps_arm_can')
    default_config_path = os.path.join(pkg_share, 'config', 'arm_params.yaml')

    config_arg = DeclareLaunchArgument(
        'config_file',
        default_value=default_config_path,
        description='Path to arm_params.yaml configuration file'
    )
    fake_hw_arg = DeclareLaunchArgument(
        'use_fake_hardware',
        default_value='false',
        description='Run MKS CAN bridge in simulation mode without SocketCAN hardware'
    )

    mks_can_bridge_node = Node(
        package='saps_arm_can',
        executable='mks_can_bridge_node',
        name='mks_can_bridge_node',
        output='screen',
        parameters=[
            LaunchConfiguration('config_file'),
            {'use_fake_hardware': LaunchConfiguration('use_fake_hardware')},
        ]
    )

    return LaunchDescription([
        config_arg,
        fake_hw_arg,
        mks_can_bridge_node,
    ])
