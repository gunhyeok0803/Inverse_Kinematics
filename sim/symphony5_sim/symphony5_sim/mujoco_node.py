# MuJoCo 노드: joint_targets 토픽(관절 목표와 그리퍼 목표)을 받아 MuJoCo 로봇을 움직이고
# joint_states 토픽(시뮬레이터의 실제 관절 각도, 속도, 힘과 그리퍼 각도)을 보낸다.
# 실행은 launch/sim.launch.py가 ~/sim_venv 파이썬으로 한다(mujoco가 그 가상환경에 있음).
# 그리퍼는 이름 'gripper', 값은 너클 각도(rad, 0 열림 ~ 0.8 닫힘)로 주고받는다. 페이지 gripper 컴포넌트 각도와 같은 뜻이다.
# 상자 위치와 방향은 cube_pose 토픽(geometry_msgs/PoseStamped, 로봇 받침 기준, z 위, m)으로 보낸다.
import math
import os
import time
from copy import copy

import mujoco
import mujoco.viewer
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from sensor_msgs.msg import JointState

from symphony5_sim.command import JointCommand, MAX_JOINT_ACCELERATION, MAX_JOINT_SPEED
from symphony5_sim.desk_clearance import DeskClearance
from symphony5_sim.scene import (GRIPPER_ACTUATOR, GRIPPER_CLOSED_ANGLE, GRIPPER_CLOSED_CTRL, GRIPPER_JOINT, JOINT_NAMES,
                                 POSITION_GAIN, VELOCITY_GAIN, build_model, page_direction_to_sim, page_to_sim)

STATE_RATE = 60                      # joint_states 보내는 횟수 Hz
START_DEGREES = [-9, 18, 99, -27, -90, 0]  # 페이지 index.html의 시작 자세
GRIPPER_NAME = 'gripper'
PAGE_CAMERA = (0, 1.6, 0)            # 페이지 카메라 시작 위치(index.html), 30도 내려다봄(start-view)
PAGE_CAMERA_PITCH = math.radians(-30)
PATH_CHECK_TIMESTEP = 0.01  # 목표를 받았을 때 경로를 미리 확인하는 간격(s)


class MujocoNode(Node):
    def __init__(self):
        super().__init__('mujoco_sim')
        urdf_path = os.path.join(get_package_share_directory('symphony5_sim'), 'urdf', 'symphony5.urdf')
        self.model = build_model(urdf_path)
        self.data = mujoco.MjData(self.model)
        self.joint_index = {name: i for i, name in enumerate(JOINT_NAMES)}
        # 모터와 관절 값 자리는 이름으로 찾는다(그리퍼와 상자가 들어가서 순서를 가정하지 않음)
        self.arm_actuators = [self.model.actuator(name).id for name in JOINT_NAMES]
        self.arm_qpos = [self.model.joint(name).qposadr[0] for name in JOINT_NAMES]
        self.arm_qvel = [self.model.joint(name).dofadr[0] for name in JOINT_NAMES]
        self.joint_range = np.array([self.model.joint(name).range for name in JOINT_NAMES])
        self.desk_clearance = DeskClearance(self.model, self.arm_qpos)
        self.gripper_actuator = self.model.actuator(GRIPPER_ACTUATOR).id
        self.gripper_qpos = self.model.joint(GRIPPER_JOINT).qposadr[0]
        self.gripper_qvel = self.model.joint(GRIPPER_JOINT).dofadr[0]
        # 위치 모터의 kv 항 때문에 생기는 늦음을 없애려고 목표 속도 × kv / kp만큼 앞선 값을 넣는다
        self.lead_time = np.array([VELOCITY_GAIN[name] / POSITION_GAIN[name] for name in JOINT_NAMES])

        start = np.radians(START_DEGREES)
        self.target = start.copy()   # 받은 관절 목표
        self.joint_command = JointCommand(start)  # 최고 속도와 가속도 안에서 목표를 따라가는 명령(command.py)
        self.gripper_target = 0.0    # 받은 그리퍼 목표 각도
        self.data.qpos[self.arm_qpos] = start
        self.data.ctrl[self.arm_actuators] = start
        mujoco.mj_forward(self.model, self.data)

        self.create_subscription(JointState, 'joint_targets', self.on_joint_targets, 10)
        self.state_publisher = self.create_publisher(JointState, 'joint_states', 10)
        self.cube_publisher = self.create_publisher(PoseStamped, 'cube_pose', 10)
        self.get_logger().info('MuJoCo ready: joint_targets -> MuJoCo -> joint_states')

    def on_joint_targets(self, message):
        target = self.target.copy()
        arm_changed = False
        for name, position in zip(message.name, message.position):
            if name == GRIPPER_NAME:
                self.gripper_target = min(max(position, 0.0), GRIPPER_CLOSED_ANGLE)
                continue
            i = self.joint_index.get(name)
            if i is not None:
                target[i] = min(max(position, self.joint_range[i][0]), self.joint_range[i][1])
                arm_changed = True
        safe_command = self.command_for_target(target) if arm_changed else None
        if safe_command is not None:
            self.target = target
            self.joint_command = safe_command

    def command_for_target(self, target):
        if not self.desk_clearance.allows(self.data.qpos, target):
            return None
        command = copy(self.joint_command)
        command.speed_scale = 1.0
        command.set_target(target, self.data.time)
        if self.allows_path(command, target):
            return command
        # 평소 경로가 책상에 닿으면 관절별 이동량에 비례해 함께 움직여 본다.
        delta = np.abs(target - self.joint_command.command)
        distance = np.max(delta)
        if distance == 0:
            return None
        command = JointCommand(self.joint_command.command, speed_scale=delta / distance)
        command.set_target(target, self.data.time)
        if self.allows_path(command, target):
            return command
        return None

    def allows_path(self, command, target):
        # 관절마다 속도가 다를 수 있으므로 실제 명령과 같은 방식으로 경로를 미리 계산한다.
        preview = copy(command)
        travel = np.max(np.abs(target - preview.command))
        seconds = travel / MAX_JOINT_SPEED + 2 * MAX_JOINT_SPEED / MAX_JOINT_ACCELERATION + preview.interval
        speed_at_rest = MAX_JOINT_ACCELERATION * PATH_CHECK_TIMESTEP
        for index in range(math.ceil(seconds / PATH_CHECK_TIMESTEP)):
            command, velocity = preview.step(self.data.time + index * PATH_CHECK_TIMESTEP, PATH_CHECK_TIMESTEP)
            if not self.desk_clearance.allows(self.data.qpos, command):
                return False
            if np.max(np.abs(velocity)) <= speed_at_rest and np.max(np.abs(command - target)) <= speed_at_rest * PATH_CHECK_TIMESTEP:
                break
        return True

    def step(self):
        previous_command = self.joint_command.command
        command, velocity = self.joint_command.step(self.data.time, self.model.opt.timestep)
        if not self.desk_clearance.allows(self.data.qpos, command):
            # 이동 도중 책상에 닿을 자세면 직전 명령 위치에서 멈춘다.
            self.joint_command.command = previous_command
            self.joint_command.velocity.fill(0)
            command = previous_command
        motor_target = np.clip(command + self.lead_time * velocity, self.joint_range[:, 0], self.joint_range[:, 1])
        if not self.desk_clearance.allows(self.data.qpos, motor_target):
            # 각도 보정을 더했을 때만 책상에 닿으면 보정 없이 명령 위치를 쓴다.
            motor_target = command
        self.data.ctrl[self.arm_actuators] = motor_target
        # 그리퍼 모터는 0~255 입력. 물체에 닿으면 손가락이 거기서 멈추고 모터 힘으로 쥔다
        self.data.ctrl[self.gripper_actuator] = self.gripper_target / GRIPPER_CLOSED_ANGLE * GRIPPER_CLOSED_CTRL
        mujoco.mj_step(self.model, self.data)

    def publish_state(self):
        message = JointState()
        message.header.stamp = self.get_clock().now().to_msg()
        message.name = JOINT_NAMES + [GRIPPER_NAME]
        message.position = self.data.qpos[self.arm_qpos].tolist() + [float(self.data.qpos[self.gripper_qpos])]
        message.velocity = self.data.qvel[self.arm_qvel].tolist() + [float(self.data.qvel[self.gripper_qvel])]
        message.effort = (self.data.actuator_force[self.arm_actuators].tolist()
                          + [float(self.data.actuator_force[self.gripper_actuator])])
        self.state_publisher.publish(message)

        cube = self.data.body('cube')
        pose = PoseStamped()
        pose.header.stamp = message.header.stamp
        pose.header.frame_id = 'base_link'
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = (float(v) for v in cube.xpos)
        orientation = pose.pose.orientation
        orientation.w, orientation.x, orientation.y, orientation.z = (float(v) for v in cube.xquat)
        self.cube_publisher.publish(pose)


def main():
    rclpy.init()
    node = MujocoNode()
    with mujoco.viewer.launch_passive(node.model, node.data) as viewer:
        # 페이지를 처음 열었을 때와 같은 자리, 같은 방향에서 본다(책상 윗면 높이를 바라봄)
        forward = page_direction_to_sim((0, math.sin(PAGE_CAMERA_PITCH), -math.cos(PAGE_CAMERA_PITCH)))
        eye = page_to_sim(PAGE_CAMERA)
        distance = -eye[2] / forward[2]
        viewer.cam.lookat[:] = [e + distance * f for e, f in zip(eye, forward)]
        viewer.cam.distance = distance
        viewer.cam.azimuth = math.degrees(math.atan2(forward[1], forward[0]))
        viewer.cam.elevation = math.degrees(PAGE_CAMERA_PITCH)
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
