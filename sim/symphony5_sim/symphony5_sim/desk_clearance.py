import mujoco

from symphony5_sim.scene import ARM_BODIES


DESK_CLEARANCE = 0.001  # m, 웹 페이지의 책상 간격과 같은 값


class DeskClearance:
    def __init__(self, model, arm_qpos):
        self.model = model
        self.pose = mujoco.MjData(model)  # 자세를 확인할 때 실제 시뮬레이션 값은 건드리지 않는다
        self.arm_qpos = arm_qpos
        self.desk = model.geom('desk').id
        self.desk_top = model.geom_pos[self.desk, 2] + model.geom_size[self.desk, 2]
        self.robot_geoms = [
            geom for geom, body in enumerate(model.geom_bodyid)
            if self.can_hit_desk(geom) and self.is_moving_arm(body)
        ]

    def can_hit_desk(self, geom):
        return (
            self.model.geom_contype[geom] & self.model.geom_conaffinity[self.desk]
            or self.model.geom_conaffinity[geom] & self.model.geom_contype[self.desk]
        )

    def is_moving_arm(self, body):
        # 연결판과 그리퍼까지 포함하고 책상을 지지하는 고정 받침은 뺀다.
        while body:
            if self.model.body(body).name in ARM_BODIES:
                return True
            body = self.model.body_parentid[body]
        return False

    def allows(self, current_pose, arm_angles):
        self.pose.qpos[:] = current_pose
        self.pose.qpos[self.arm_qpos] = arm_angles
        mujoco.mj_kinematics(self.model, self.pose)
        for geom in self.robot_geoms:
            lowest_bound = self.pose.geom_xpos[geom, 2] - self.model.geom_rbound[geom]
            if lowest_bound >= self.desk_top + DESK_CLEARANCE:
                continue
            distance = mujoco.mj_geomDistance(self.model, self.pose, self.desk, geom, DESK_CLEARANCE, None)
            if distance < DESK_CLEARANCE:
                return False
        return True
