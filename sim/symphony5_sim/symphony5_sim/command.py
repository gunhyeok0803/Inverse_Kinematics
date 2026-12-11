# 관절 명령 만들기: 페이지에서 프레임마다 끊겨 오는 관절 목표를 실제 로봇 제어기처럼 속도와 가속도 안에서 부드럽게 따라간다.
# 속도만 제한하면 명령 속도가 0과 최고 속도를 오가며 팔이 덜컥거려서 쥔 상자가 손가락 사이에서 미끄러졌다
# (12/06 시험: 30 Hz 계단 목표로 들 때 2.5 mm, 옆으로 옮긴 뒤 4.8 mm). 실제 관절 속도도 순간 264°/s까지 올라갔다.
# 1 받은 목표 두 개 사이를 메시지 간격 동안 곧게 이어 기준 각도를 만든다(한 간격 늦게 따라가는 대신 계단이 없어진다)
# 2 명령 속도 = 기준 속도 + 남은 각도를 가속도 제한 안에서 줄이는 속도. 최고 속도로 자르고 한 단계에 가속도 × 시간만큼만 바꾼다
# 기준 속도를 넣지 않으면 움직이는 목표를 늘 멈출 거리만큼 뒤에서 따라가서 손을 따라가는 지연이 46 ms까지 늘었다.
# 결과(12/06 시험): 미끄러짐 0.05 mm, 0.07 mm. 90° 명령 0.76초(속도만일 때 0.50초).
# 60 Hz로 흔드는 손을 따라가는 지연 18 ms, 평균 거리 31 mm(속도만일 때 24 ms, 35 mm).
import math

import numpy as np

# 시뮬레이터 관절 기준 180°/s에 여유를 두고 명령 속도를 제한한다.
MAX_JOINT_SPEED = math.radians(170)
# rad/s². 심포니 5 값은 찾지 못해서 Franka Research 3가 공개한 관절 최대 가속도 10 rad/s²(573°/s²)를 쓴다(12/06 사용자 결정).
# 정지에서 최고 속도까지 0.31초 걸린다. 심포니 5 값을 찾으면 바꾼다
MAX_JOINT_ACCELERATION = math.radians(573)
# 메시지 간격으로 쓰는 범위(s). 손을 멈췄다가 다시 움직이면 간격이 길게 재지므로 50 ms로 자른다
MIN_INTERVAL, MAX_INTERVAL = 1 / 240, 0.05


class JointCommand:
    def __init__(self, start, speed_scale=1.0):
        self.command = np.array(start, dtype=float)  # 모터에 넣는 관절 명령
        self.velocity = np.zeros_like(self.command)  # 명령 속도
        self.previous = self.command.copy()          # 앞 목표(선형 보간 시작점)
        self.latest = self.command.copy()            # 마지막으로 받은 목표
        self.latest_time = 0.0
        self.interval = MAX_INTERVAL
        self.speed_scale = speed_scale

    def set_target(self, target, time):
        """관절 목표를 받은 시각(시뮬레이터 시간)과 함께 넣는다."""
        self.previous, _ = self.reference(time)  # 선형 보간이 덜 끝났으면 지금 기준 자리에서 다시 시작
        self.latest = np.array(target, dtype=float)
        self.interval = min(max(time - self.latest_time, MIN_INTERVAL), MAX_INTERVAL)
        self.latest_time = time

    def reference(self, time):
        """앞 목표에서 마지막 목표까지 메시지 간격 동안 곧게 잇는 기준 각도와 기준 속도."""
        progress = (time - self.latest_time) / self.interval
        if progress >= 1:
            return self.latest.copy(), np.zeros_like(self.latest)
        return self.previous + (self.latest - self.previous) * progress, (self.latest - self.previous) / self.interval

    def step(self, time, timestep):
        """한 물리 단계 뒤의 관절 명령과 명령 속도를 돌려준다."""
        reference, reference_velocity = self.reference(time)
        error = reference - self.command
        # 남은 각도를 가속도 제한으로 멈출 수 있는 속도(√(2 × 가속도 × 남은 각도))로 줄인다
        acceleration = MAX_JOINT_ACCELERATION * self.speed_scale
        speed_limit = MAX_JOINT_SPEED * self.speed_scale
        wanted = reference_velocity + np.sign(error) * np.sqrt(2 * acceleration * np.abs(error))
        wanted = np.clip(wanted, -speed_limit, speed_limit)
        max_change = acceleration * timestep
        self.velocity = self.velocity + np.clip(wanted - self.velocity, -max_change, max_change)
        self.command = self.command + self.velocity * timestep
        return self.command, self.velocity
