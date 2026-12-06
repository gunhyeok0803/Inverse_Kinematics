# MuJoCo 노드: joint_targets 토픽(관절 목표)을 받아 MuJoCo 로봇을 움직이고
# joint_states 토픽(시뮬레이터의 실제 관절 각도, 속도, 힘)을 보낸다.
# 실행은 launch/sim.launch.py가 ~/sim_venv 파이썬으로 한다(mujoco가 그 가상환경에 있음).
import math
import os
import time

import mujoco
import mujoco.viewer
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from sensor_msgs.msg import JointState

from symphony5_sim.scene import JOINT_NAMES, POSITION_GAIN, VELOCITY_GAIN, build_model

MAX_JOINT_SPEED = math.radians(180)  # 관절 목표가 움직이는 최고 속도, 심포니 5 사양 rad/s
STATE_RATE = 60                      # joint_states 보내는 횟수 Hz
START_DEGREES = [-9, 18, 99, -27, -90, 0]  # 페이지 index.html의 시작 자세


class MujocoNode(Node):
    def __init__(self):
        super().__init__('mujoco_sim')
        urdf_path = os.path.join(get_package_share_directory('symphony5_sim'), 'urdf', 'symphony5.urdf')
        self.model = build_model(urdf_path)
        self.data = mujoco.MjData(self.model)
        self.joint_index = {name: i for i, name in enumerate(JOINT_NAMES)}
        self.joint_range = self.model.jnt_range[:6]
        # 위치 모터의 브레이크(kv) 때문에 생기는 늦음을 없애려고 목표 속도 × kv / kp만큼 앞선 값을 넣는다
        self.lead_time = np.array([VELOCITY_GAIN[name] / POSITION_GAIN[name] for name in JOINT_NAMES])

        start = np.radians(START_DEGREES)
        self.target = start.copy()   # 받은 관절 목표
        self.command = start.copy()  # 최고 속도 안에서 목표를 따라가는 명령
        self.data.qpos[:6] = start
        self.data.ctrl[:6] = start
        mujoco.mj_forward(self.model, self.data)

        self.create_subscription(JointState, 'joint_targets', self.on_joint_targets, 10)
        self.state_publisher = self.create_publisher(JointState, 'joint_states', 10)
        self.get_logger().info('MuJoCo ready: joint_targets -> MuJoCo -> joint_states')

    def on_joint_targets(self, message):
        for name, position in zip(message.name, message.position):
            i = self.joint_index.get(name)
            if i is not None:
                self.target[i] = min(max(position, self.joint_range[i][0]), self.joint_range[i][1])

    def step(self):
        timestep = self.model.opt.timestep
        max_change = MAX_JOINT_SPEED * timestep
        change = np.clip(self.target - self.command, -max_change, max_change)
        self.command += change
        command_velocity = change / timestep
        self.data.ctrl[:6] = self.command + self.lead_time * command_velocity
        mujoco.mj_step(self.model, self.data)

    def publish_state(self):
        message = JointState()
        message.header.stamp = self.get_clock().now().to_msg()
        message.name = JOINT_NAMES
        message.position = self.data.qpos[:6].tolist()
        message.velocity = self.data.qvel[:6].tolist()
        message.effort = self.data.actuator_force[:6].tolist()
        self.state_publisher.publish(message)


def main():
    rclpy.init()
    node = MujocoNode()
    with mujoco.viewer.launch_passive(node.model, node.data) as viewer:
        viewer.cam.lookat[:] = [0.25, 0, 0.35]
        viewer.cam.distance = 2.0
        viewer.cam.azimuth = 135
        viewer.cam.elevation = -20
        wall_start = time.monotonic()
        next_publish = 0.0
        while rclpy.ok() and viewer.is_running():
            rclpy.spin_once(node, timeout_sec=0)
            elapsed = time.monotonic() - wall_start
            with viewer.lock():
                while node.data.time < elapsed:  # 실제 시간에 맞춰 물리 계산
                    node.step()
            if node.data.time >= next_publish:
                node.publish_state()
                next_publish += 1 / STATE_RATE
            viewer.sync()
            time.sleep(0.002)
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
