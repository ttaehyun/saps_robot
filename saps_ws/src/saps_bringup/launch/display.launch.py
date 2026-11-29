import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.substitutions import Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory('saps_bringup')
    urdf_path = os.path.join(pkg_share, 'urdf', 'saps_robot.xacro')
    rviz_config_path = os.path.join(pkg_share, 'rviz', 'urdf_display.rviz')

    robot_description = {
        'robot_description': ParameterValue(Command(['xacro ', urdf_path]), value_type=str)
    }

    return LaunchDescription([
        # 1. 로봇 URDF 및 TF 트리(/robot_description, /tf, /tf_static) 발행 노드
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[robot_description]
        ),

        # 2. 모든 가동 관절(4륜 바퀴 + 6축 로봇팔 + 그리퍼) 기본 상태(/joint_states) 발행 노드
        #    /arm/joint_states를 source_list로 병합하여 실제 CAN 로봇팔 및 시뮬레이션 모션을 RViz에 즉시 반영
        Node(
            package='joint_state_publisher',
            executable='joint_state_publisher',
            name='joint_state_publisher',
            output='screen',
            parameters=[{'source_list': ['/arm/joint_states']}]
        ),

        # 3. RobotModel과 TF가 사전 설정된 RViz2 실행
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_config_path],
            output='screen'
        )
    ])
