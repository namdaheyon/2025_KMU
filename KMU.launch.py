# KMU.launch.py (터미널 분리 버전)

from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    """런치 파일이 실행될 때 호출되는 메인 함수"""

    return LaunchDescription([
        
        Node(
            package='xycar_humble',
            executable='state_node',
            name='state_machine',
            output='screen',
            # ▼▼▼▼▼ 이 줄을 추가하여 새 터미널에서 실행 ▼▼▼▼▼
            prefix='gnome-terminal --' 
        ),

        Node(
            package='xycar_humble',
            executable='cone_node',
            name='cone_detector',
            output='screen',
            # ▼▼▼▼▼ 이 줄을 추가하여 새 터미널에서 실행 ▼▼▼▼▼
            prefix='gnome-terminal --'
        ),

        Node(
            package='xycar_humble',
            executable='lane_node',
            name='lane_follower',
            output='screen',
            # ▼▼▼▼▼ 이 줄을 추가하여 새 터미널에서 실행 ▼▼▼▼▼
            prefix='gnome-terminal --'
        ),

        Node(
            package='xycar_humble',
            executable='obs_node',
            name='obstacle_avoider',
            output='screen',
            # ▼▼▼▼▼ 이 줄을 추가하여 새 터미널에서 실행 ▼▼▼▼▼
            prefix='gnome-terminal --'
        ),
    ])
