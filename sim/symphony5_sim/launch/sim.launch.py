# 시뮬레이터 실행: rosbridge(웹 페이지 연결, ws://localhost:9090)와 MuJoCo 노드를 같이 켠다.
# 실행: ros2 launch symphony5_sim sim.launch.py
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, IncludeLaunchDescription
from launch.launch_description_sources import AnyLaunchDescriptionSource

SIM_PYTHON = os.path.expanduser('~/sim_venv/bin/python')  # mujoco가 설치된 가상환경


def generate_launch_description():
    rosbridge_launch = os.path.join(get_package_share_directory('rosbridge_server'),
                                    'launch', 'rosbridge_websocket_launch.xml')
    return LaunchDescription([
        IncludeLaunchDescription(AnyLaunchDescriptionSource(rosbridge_launch)),
        ExecuteProcess(cmd=[SIM_PYTHON, '-m', 'symphony5_sim.mujoco_node'], output='screen',
                       additional_env={'GALLIUM_DRIVER': 'd3d12'}),
    ])
