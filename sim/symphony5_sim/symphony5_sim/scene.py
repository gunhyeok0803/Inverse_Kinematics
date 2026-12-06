# URDF를 읽어 MuJoCo 장면을 만든다: 바닥, 책상, 관절 위치 모터, 중력 보상, 말단 표시.
# 좌표는 로봇 받침 기준(z 위, m). 책상 윗면이 z = 0이고 받침이 그 위에 놓인다.
# armature와 힘 한계는 MuJoCo Menagerie의 UR5e 모델 값을 따른다(치수가 거의 같은 로봇).
import mujoco

JOINT_NAMES = [f'joint{i}' for i in range(1, 7)]
ARM_BODIES = ['link1', 'link2', 'link3', 'link4', 'link5', 'link6']
DESK_HEIGHT = 0.75

# 위치 모터: 힘 = kp × (목표 각도 − 각도) − kv × 각속도, 힘 한계는 URDF effort
# Menagerie UR5e 값(kp 2000, kv 400)은 브레이크가 커서 60 Hz로 오는 목표를 약 0.13~0.19초 늦게 따라왔다.
# 12/06에 비교해서 아래 값으로 바꿈: 말단 0.7 m/s 흔들기에서 늦음 약 14 ms, 평균 차이 약 10 mm(앞선 값 포함)
POSITION_GAIN = {'joint1': 5000, 'joint2': 5000, 'joint3': 5000, 'joint4': 1000, 'joint5': 1000, 'joint6': 1000}
VELOCITY_GAIN = {'joint1': 140, 'joint2': 140, 'joint3': 140, 'joint4': 22, 'joint5': 22, 'joint6': 22}
FORCE_LIMIT = {'joint1': 150, 'joint2': 150, 'joint3': 150, 'joint4': 28, 'joint5': 28, 'joint6': 28}
ARMATURE = 0.1  # 감속기 회전자 관성(kg m2)

# 충돌 묶음: 팔끼리는 부딪히지 않고 팔과 책상, 물체는 부딪힌다
ARM_CONTYPE, ARM_CONAFFINITY = 2, 1
WORLD_CONTYPE, WORLD_CONAFFINITY = 1, 3


def build_spec(urdf_path):
    spec = mujoco.MjSpec.from_file(urdf_path)
    spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    spec.option.timestep = 0.002

    world = spec.worldbody
    spec.add_texture(name='grid', type=mujoco.mjtTexture.mjTEXTURE_2D, builtin=mujoco.mjtBuiltin.mjBUILTIN_CHECKER,
                     rgb1=[0.78, 0.80, 0.82], rgb2=[0.70, 0.72, 0.75], width=300, height=300)
    spec.add_material(name='floor', textures=['', 'grid'], texrepeat=[8, 8])
    world.add_light(pos=[0.5, -0.5, 2.5], dir=[-0.2, 0.2, -1], diffuse=[0.8, 0.8, 0.8])
    world.add_geom(name='floor', type=mujoco.mjtGeom.mjGEOM_PLANE, size=[3, 3, 0.05], pos=[0, 0, -DESK_HEIGHT],
                   material='floor', contype=WORLD_CONTYPE, conaffinity=WORLD_CONAFFINITY)
    world.add_geom(name='desk', type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.6, 0.45, DESK_HEIGHT / 2],
                   pos=[0.35, 0, -DESK_HEIGHT / 2], rgba=[0.37, 0.41, 0.45, 1],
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

    # 말단(tcp) 주황 공, 페이지와 같은 색
    spec.body('tcp').add_site(name='tcp', type=mujoco.mjtGeom.mjGEOM_SPHERE, size=[0.012, 0, 0], rgba=[1, 0.55, 0.1, 1])
    return spec


def build_model(urdf_path):
    return build_spec(urdf_path).compile()
