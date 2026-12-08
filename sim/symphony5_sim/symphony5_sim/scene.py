# URDF를 읽어 MuJoCo 장면을 만든다: 바닥, 책상, 관절 위치 모터, 중력 보상, 그리퍼, 상자, 말단 표시.
# 좌표는 로봇 받침 기준(z 위, m). 책상 윗면이 z = 0이고 받침이 그 위에 놓인다.
# armature와 힘 한계는 MuJoCo Menagerie의 UR5e 모델 값을 따른다(치수가 거의 같은 로봇).
# 책상과 상자는 페이지(index.html)와 같은 자리에 둔다. 페이지 좌표를 바꾸는 식은 page_to_sim이다.
import math
import os

import mujoco

JOINT_NAMES = [f'joint{i}' for i in range(1, 7)]
ARM_BODIES = ['link1', 'link2', 'link3', 'link4', 'link5', 'link6']

# 위치 모터: 힘 = kp × (목표 각도 − 각도) − kv × 각속도, 힘 한계는 URDF effort
# Menagerie UR5e 값(kp 2000, kv 400)은 kv가 커서 60 Hz로 오는 목표를 약 0.13~0.19초 늦게 따라왔다.
# 12/06에 비교해서 아래 값으로 바꿈: 말단 0.7 m/s 흔들기에서 늦음 약 14 ms, 평균 차이 약 10 mm(앞선 값 포함)
POSITION_GAIN = {'joint1': 5000, 'joint2': 5000, 'joint3': 5000, 'joint4': 1000, 'joint5': 1000, 'joint6': 1000}
VELOCITY_GAIN = {'joint1': 140, 'joint2': 140, 'joint3': 140, 'joint4': 22, 'joint5': 22, 'joint6': 22}
FORCE_LIMIT = {'joint1': 150, 'joint2': 150, 'joint3': 150, 'joint4': 28, 'joint5': 28, 'joint6': 28}
ARMATURE = 0.1  # 감속기 회전자 관성(kg m2)

# 충돌 묶음: 팔과 그리퍼끼리는 부딪히지 않고 팔, 그리퍼와 책상, 상자는 부딪힌다
ARM_CONTYPE, ARM_CONAFFINITY = 2, 1
WORLD_CONTYPE, WORLD_CONAFFINITY = 1, 3

# 페이지 배치(index.html). 페이지는 y가 위, z가 사용자 쪽이고 로봇 모델은 장착점에서 y축으로 70도 돌아 있다
PAGE_ROBOT_YAW = math.radians(70)         # #robot rotation="0 70 0"
DESK_WIDTH, DESK_DEPTH, DESK_HEIGHT = 1.2, 0.8, 0.75  # #desk desk 속성
PAGE_DESK_Z = -0.75                       # #desk position z
PAGE_MOUNT = (-0.45, DESK_HEIGHT, PAGE_DESK_Z - DESK_DEPTH / 2 + 0.30)  # 장착점 장면 위치(mountX, 윗면, mountBack)
PAGE_CUBE = (0.116, 0.78, -0.62)          # #cube position
PAGE_CUBE_YAW = math.radians(61)          # #cube rotation="0 61 0". 시작 자세 손가락 방향(로봇 70° + joint1 −9°)에 면을 맞춤
CUBE_SIZE = 0.06                          # #cube 한 변(m)
CUBE_MASS = 0.1                           # kg. 페이지 상자에는 질량이 없어서 정함(나무 6 cm 상자 약 0.13 kg)

# 그리퍼: MuJoCo Menagerie의 Robotiq 2F-85(models/robotiq_2f85, BSD-2). 손가락 링크, 힘줄, 구속 조건, 모터가 들어 있다.
# 모델은 z가 공구 방향이고 손가락이 x로 벌어진다. 플랜지는 x가 공구 방향이고 페이지 그리퍼는 손가락이 y로 벌어진다.
# 그래서 (1, 1, 1) 축으로 120도 돌려 z를 x로, x를 y로 보낸다.
GRIPPER_FILE = os.path.join('models', 'robotiq_2f85', '2f85.xml')
GRIPPER_PREFIX = 'gripper/'
GRIPPER_QUAT = [0.5, 0.5, 0.5, 0.5]
GRIPPER_ACTUATOR = GRIPPER_PREFIX + 'fingers_actuator'
GRIPPER_JOINT = GRIPPER_PREFIX + 'right_driver_joint'  # 너클 각도 0(열림)~0.8 rad(닫힘), 페이지 gripper 각도와 같은 뜻
GRIPPER_CLOSED_ANGLE = 0.8
GRIPPER_CLOSED_CTRL = 255  # Menagerie 모터 입력 0~255(Robotiq 명령과 같은 범위)
# 말단: 페이지 gripper.js처럼 다 닫힌 두 패드 사이 가운데. 페이지 값 0.27423 − 플랜지 0.1135 = 0.16073 m
TCP_FROM_FLANGE = 0.16073
# Menagerie 모델은 붙이는 면에서 닫힌 패드 가운데까지 0.15468 m(12/06 측정)라서 페이지 그리퍼보다 6.05 mm 짧다.
# 페이지 모델의 UR 연결판(16.9 mm)이 Menagerie 받침(10.8 mm)보다 두꺼운 만큼이라 그 두께의 연결판을 플랜지와 그리퍼 사이에 넣는다
ADAPTER_THICKNESS = TCP_FROM_FLANGE - 0.15468
ADAPTER_RADIUS = 0.0375  # 2F-85 몸통 지름 75 mm


def page_direction_to_sim(vector):
    """페이지 장면 방향(y 위)을 시뮬레이터 방향(z 위, 로봇 받침 기준)으로 바꾼다."""
    x, y, z = vector
    c, s = math.cos(PAGE_ROBOT_YAW), math.sin(PAGE_ROBOT_YAW)
    # 장착점 기준에서 로봇 모델 기준으로 y축 −70도 돌린 뒤 모델 (x, y, z)를 URDF (x, −z, y)로 옮긴다
    return [c * x - s * z, -(s * x + c * z), y]


def page_to_sim(point):
    """페이지 장면 위치를 시뮬레이터 위치로 바꾼다. 페이지 장착점이 시뮬레이터 원점이다."""
    return page_direction_to_sim([p - m for p, m in zip(point, PAGE_MOUNT)])


def build_spec(urdf_path):
    spec = mujoco.MjSpec.from_file(urdf_path)
    # URDF의 discardvisual은 URDF를 읽을 때 팔의 표시용 메시를 빼 주는데(팔은 충돌용 메시로 보임) 컴파일할 때도
    # 붙인 그리퍼의 표시용 모양, 재질, 배경, 바닥 무늬를 지워서 컴파일 설정에서는 끈다
    spec.compiler.discardvisual = False
    spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    spec.option.timestep = 0.002
    # Menagerie 그리퍼 모델이 쓰는 마찰 계산 설정(붙일 때 부모 값이 남아서 여기서 정함). 집은 물체가 덜 미끄러진다
    spec.option.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
    spec.option.impratio = 10

    world = spec.worldbody
    # 배경: 페이지 a-scene 배경 #ECECEC. 기본 검은 배경에서는 검은 그리퍼와 팔이 보이지 않았다
    spec.add_texture(name='sky', type=mujoco.mjtTexture.mjTEXTURE_SKYBOX, builtin=mujoco.mjtBuiltin.mjBUILTIN_FLAT,
                     rgb1=[0.925, 0.925, 0.925], rgb2=[0.925, 0.925, 0.925], width=32, height=32)
    spec.add_texture(name='grid', type=mujoco.mjtTexture.mjTEXTURE_2D, builtin=mujoco.mjtBuiltin.mjBUILTIN_CHECKER,
                     rgb1=[0.78, 0.80, 0.82], rgb2=[0.70, 0.72, 0.75], width=300, height=300)
    spec.add_material(name='floor', textures=['', 'grid'], texrepeat=[8, 8])
    world.add_light(pos=[0.5, -0.5, 2.5], dir=[-0.2, 0.2, -1], diffuse=[0.8, 0.8, 0.8])
    world.add_geom(name='floor', type=mujoco.mjtGeom.mjGEOM_PLANE, size=[3, 3, 0.05], pos=[0, 0, -DESK_HEIGHT],
                   material='floor', contype=WORLD_CONTYPE, conaffinity=WORLD_CONAFFINITY)
    # 책상: 페이지 책상과 같은 크기, 위치, 방향(윗면 색 #D9DCE0). 다리는 빼고 통 상자로 둔다
    desk_yaw = -PAGE_ROBOT_YAW
    world.add_geom(name='desk', type=mujoco.mjtGeom.mjGEOM_BOX, size=[DESK_WIDTH / 2, DESK_DEPTH / 2, DESK_HEIGHT / 2],
                   pos=page_to_sim([0, DESK_HEIGHT / 2, PAGE_DESK_Z]),
                   quat=[math.cos(desk_yaw / 2), 0, 0, math.sin(desk_yaw / 2)], rgba=[0.85, 0.86, 0.88, 1],
                   contype=WORLD_CONTYPE, conaffinity=WORLD_CONAFFINITY)

    for geom in spec.geoms:
        if geom.parent.name in ARM_BODIES or geom.parent.name == 'base_link':
            geom.contype, geom.conaffinity = ARM_CONTYPE, ARM_CONAFFINITY
            geom.rgba = [0.16, 0.17, 0.19, 1]

    # 실제 로봇 제어기처럼 중력은 보상하고 모터 힘 한계 안에서 계산
    for body_name in ARM_BODIES:
        spec.body(body_name).gravcomp = 1
    for joint_name in JOINT_NAMES:
        joint = spec.joint(joint_name)
        joint.armature = ARMATURE
        joint.actgravcomp = True
        actuator = spec.add_actuator(name=joint_name, target=joint_name, trntype=mujoco.mjtTrn.mjTRN_JOINT)
        actuator.set_to_position(kp=POSITION_GAIN[joint_name], kv=VELOCITY_GAIN[joint_name])
        actuator.forcelimited = mujoco.mjtLimited.mjLIMITED_TRUE
        actuator.forcerange = [-FORCE_LIMIT[joint_name], FORCE_LIMIT[joint_name]]
        actuator.ctrllimited = mujoco.mjtLimited.mjLIMITED_TRUE
        actuator.ctrlrange = list(joint.range)

    add_gripper(spec, os.path.join(os.path.dirname(os.path.dirname(urdf_path)), GRIPPER_FILE))
    add_cube(spec)

    # 말단(tcp) 주황 공, 페이지와 같은 색. URDF tcp도 12/08부터 닫힌 패드 사이 가운데(플랜지 + 0.16073)지만
    # 연결판 두께와 같은 값을 쓰도록 여기서 한 번 더 넣는다
    tcp = spec.body('tcp')
    tcp.pos = [TCP_FROM_FLANGE, 0, 0]
    tcp.add_site(name='tcp', type=mujoco.mjtGeom.mjGEOM_SPHERE, size=[0.012, 0, 0], rgba=[1, 0.55, 0.1, 1])
    return spec


def add_gripper(spec, gripper_path):
    flange = spec.body('flange')
    # 연결판: 플랜지 면에서 공구 방향(x)으로 ADAPTER_THICKNESS 두께의 알루미늄 원판
    flange.add_geom(name='adapter', type=mujoco.mjtGeom.mjGEOM_CYLINDER, size=[ADAPTER_RADIUS, ADAPTER_THICKNESS / 2, 0],
                    pos=[ADAPTER_THICKNESS / 2, 0, 0], quat=[math.sqrt(0.5), 0, math.sqrt(0.5), 0], density=2700,
                    rgba=[0.16, 0.17, 0.19, 1], contype=ARM_CONTYPE, conaffinity=ARM_CONAFFINITY)
    gripper = mujoco.MjSpec.from_file(gripper_path)
    frame = flange.add_frame(pos=[ADAPTER_THICKNESS, 0, 0], quat=GRIPPER_QUAT)
    mount = frame.attach_body(gripper.body('base_mount'), GRIPPER_PREFIX, '')

    # 그리퍼 몸은 팔과 같은 충돌 묶음(팔, 자기 몸과 안 부딪힘)이고 무게는 팔처럼 제어기가 보상한다(공구 무게 설정)
    bodies = [mount]
    while bodies:
        body = bodies.pop()
        body.gravcomp = 1
        for geom in body.geoms:
            if geom.contype or geom.conaffinity:
                geom.contype, geom.conaffinity = ARM_CONTYPE, ARM_CONAFFINITY
        bodies.extend(body.bodies)


def add_cube(spec):
    # 상자: 페이지 #cube와 같은 자리(책상 윗면 위), 같은 크기, 같은 색. 자유롭게 움직이고 마찰은 기본값 1
    # 페이지 y축 회전 61°는 시뮬레이터 z축 회전 61° − 70° = −9°다(joint1 시작 각도와 같아서 손가락이 면과 나란함)
    yaw = PAGE_CUBE_YAW - PAGE_ROBOT_YAW
    cube = spec.worldbody.add_body(name='cube', pos=page_to_sim(PAGE_CUBE), quat=[math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)])
    cube.add_freejoint(name='cube')
    half = CUBE_SIZE / 2
    cube.add_geom(name='cube', type=mujoco.mjtGeom.mjGEOM_BOX, size=[half, half, half], mass=CUBE_MASS,
                  rgba=[0.23, 0.48, 0.84, 1], contype=WORLD_CONTYPE, conaffinity=WORLD_CONAFFINITY)


def build_model(urdf_path):
    return build_spec(urdf_path).compile()
