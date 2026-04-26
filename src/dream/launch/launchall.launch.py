#!/usr/bin/env python3
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        # 예시: global_path_publisher 노드 실행
        Node(
            package='dream',             # setup.py에 등록한 패키지 이름
            executable='waypoint_publisher',  # entry_point에 등록한 실행 명령어
            name='waypoint_publisher', # 노드 이름 (선택 사항)
            output='screen'               # 터미널에 출력
        ),
        Node(
            package='dream',             # setup.py에 등록한 패키지 이름
            executable='global_path_publisher',  # entry_point에 등록한 실행 명령어
            name='global_path_publisher', # 노드 이름 (선택 사항)
            output='screen'               # 터미널에 출력
        ),
        Node(
            package='dream',             # setup.py에 등록한 패키지 이름
            executable='rrt',  # entry_point에 등록한 실행 명령어
            name='rrt', # 노드 이름 (선택 사항)
            output='screen'               # 터미널에 출력
        ),

    ])

