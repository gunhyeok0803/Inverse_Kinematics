# URDF 확인용: RViz에 로봇을 띄우고 관절 슬라이더 창으로 관절을 돌려 본다.
# 실행: ros2 launch symphony5_sim display.launch.py
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('symphony5_sim')
    with open(os.path.join(share, 'urdf', 'symphony5.urdf'), encoding='utf-8') as urdf_file:
        robot_description = urdf_file.read()
    return LaunchDescription([
        # URDF와 관절 각도로 링크마다 좌표계(TF)를 계산해 보냄
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description}]),
        # 관절 슬라이더 창. 움직이면 /joint_states 토픽으로 관절 각도를 보냄
        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui'),
        # 3D 화면
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', os.path.join(share, 'rviz', 'display.rviz')]),
    ])
