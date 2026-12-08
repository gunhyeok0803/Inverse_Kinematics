# 심포니 5 도면 모델(assets/models/symphony-5-drawing.glb)로 URDF와 링크 메시(STL)를 만든다.
# WSL Ubuntu의 ~/sim_venv 파이썬으로 실행: ~/sim_venv/bin/python tools/make_symphony5_urdf.py
# - 관절 위치와 축은 GLB 노드에서 읽는다. 관절 각도의 뜻(0 자세, 도는 방향)은 페이지 모델과 같다.
# - GLB는 y가 위, URDF는 z가 위라서 모든 좌표를 (x, y, z) -> (x, -z, y)로 바꾼다(x축으로 +90도 회전).
# - 질량은 치수가 거의 같은 UR5e 공개 값(Universal_Robots_ROS2_Description physical_parameters.yaml),
#   질량 중심과 관성은 각 링크 메시를 밀도가 고르다고 보고 계산한다.
# - 관절 범위는 도면대로 joint3 ±160도, 나머지 ±360도. 속도는 사양 180도/s. 토크 한계는 UR5e 값.
import json
import math
import os
import struct

import numpy as np
import trimesh

PROJECT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
GLB_PATH = os.path.join(PROJECT, 'assets', 'models', 'symphony-5-drawing.glb')
PACKAGE = os.path.join(PROJECT, 'sim', 'symphony5_sim')
MESH_DIR = os.path.join(PACKAGE, 'meshes')
URDF_PATH = os.path.join(PACKAGE, 'urdf', 'symphony5.urdf')
PACKAGE_NAME = 'symphony5_sim'

# GLB 노드 이름 -> URDF 링크 이름, UR5e 질량(kg)
LINKS = [
    ('base', 'base_link', 4.0),
    ('joint1', 'link1', 3.761),
    ('joint2', 'link2', 8.058),
    ('joint3', 'link3', 2.846),
    ('joint4', 'link4', 1.37),
    ('joint5', 'link5', 1.3),
    ('joint6', 'link6', 0.365),
]
JOINT_LIMIT_DEGREES = {'joint3': 160}  # 나머지는 360
DEFAULT_LIMIT_DEGREES = 360
MAX_VELOCITY = math.radians(180)  # rad/s
MAX_EFFORT = {'joint1': 150, 'joint2': 150, 'joint3': 150, 'joint4': 28, 'joint5': 28, 'joint6': 28}  # N·m, UR5e
FLANGE_FROM_JOINT6 = 0.1135  # joint6 기준 x, 플랜지 면
GLB_TCP_FROM_FLANGE = 0.04   # GLB의 tcp 노드는 그리퍼를 달기 전 말단이라 플랜지 4 cm 앞
# 말단(tcp): 페이지 gripper.js와 fk.js처럼 2F-85의 다 닫힌 두 패드 사이 가운데.
# 페이지 joint6 기준 0.27423 − 플랜지 0.1135 = 0.16073 m (12/08, RViz와 12/03 FK 말단을 맞춤)
TCP_FROM_FLANGE = 0.16073
COLORS = {'body': '#1E2023', 'joint': '#2A2D31', 'ring': '#C4C8CC', 'tool': '#ECEEF0', 'metal': '#A7ADB4'}

COMPONENT_TYPE = {5126: np.float32, 5123: np.uint16, 5125: np.uint32, 5121: np.uint8}
COMPONENT_COUNT = {'SCALAR': 1, 'VEC3': 3}


def glb_to_urdf(points):
    """GLB(y 위) 좌표를 URDF(z 위) 좌표로: (x, y, z) -> (x, -z, y)."""
    points = np.asarray(points, dtype=float)
    return np.stack([points[..., 0], -points[..., 2], points[..., 1]], axis=-1)


def read_glb(path):
    data = open(path, 'rb').read()
    json_length = struct.unpack('<I', data[12:16])[0]
    gltf = json.loads(data[20:20 + json_length])
    bin_start = 20 + json_length + 8
    binary = data[bin_start:]
    return gltf, binary


def read_accessor(gltf, binary, index):
    accessor = gltf['accessors'][index]
    view = gltf['bufferViews'][accessor['bufferView']]
    dtype = COMPONENT_TYPE[accessor['componentType']]
    count = accessor['count'] * COMPONENT_COUNT[accessor['type']]
    offset = view.get('byteOffset', 0) + accessor.get('byteOffset', 0)
    values = np.frombuffer(binary, dtype=dtype, count=count, offset=offset)
    return values.reshape(accessor['count'], -1) if accessor['type'] != 'SCALAR' else values


def node_by_name(gltf, name):
    return next(node for node in gltf['nodes'] if node.get('name') == name)


def link_meshes(gltf, binary, glb_name):
    """링크 하나의 메시를 재질별 trimesh로. 메시 노드는 관절 노드 바로 아래이고 변환이 없어서 좌표가 곧 관절 기준이다."""
    mesh_node = node_by_name(gltf, glb_name + '_mesh')
    assert 'translation' not in mesh_node and 'rotation' not in mesh_node
    parts = {}
    for primitive in gltf['meshes'][mesh_node['mesh']]['primitives']:
        vertices = glb_to_urdf(read_accessor(gltf, binary, primitive['attributes']['POSITION']))
        faces = read_accessor(gltf, binary, primitive['indices']).reshape(-1, 3)
        material = gltf['materials'][primitive['material']]['name']
        parts[material] = trimesh.Trimesh(vertices=vertices, faces=faces, process=True)
    return parts


def rgba(hex_color):
    h = hex_color.lstrip('#')
    return ' '.join(f'{int(h[i:i + 2], 16) / 255:.3f}' for i in (0, 2, 4)) + ' 1'


def number(value):
    return f'{value + 0.0:.6g}'  # + 0.0은 -0을 0으로 바꿈


def vector(values):
    return ' '.join(number(v) for v in values)


def main():
    gltf, binary = read_glb(GLB_PATH)
    os.makedirs(MESH_DIR, exist_ok=True)
    os.makedirs(os.path.dirname(URDF_PATH), exist_ok=True)

    lines = ['<?xml version="1.0"?>',
             '<!-- tools/make_symphony5_urdf.py로 만든 파일. 직접 고치지 말고 스크립트를 고친다. -->',
             '<robot name="symphony5">',
             '  <!-- MuJoCo가 URDF를 읽을 때 쓰는 설정(ROS는 무시함) -->',
             '  <mujoco>',
             '    <compiler meshdir="../meshes/" strippath="true" balanceinertia="true" discardvisual="true" fusestatic="false"/>',
             '  </mujoco>']
    for material, color in COLORS.items():
        lines.append(f'  <material name="{material}"><color rgba="{rgba(color)}"/></material>')

    report = []
    for glb_name, link_name, mass in LINKS:
        parts = link_meshes(gltf, binary, glb_name)
        whole = trimesh.util.concatenate(list(parts.values()))
        whole.export(os.path.join(MESH_DIR, f'{link_name}.stl'))
        for material, part in parts.items():
            part.export(os.path.join(MESH_DIR, f'{link_name}_{material}.stl'))

        # 질량 중심과 관성: 메시가 닫혀 있지 않으면 볼록 껍질로 계산
        solid = whole if whole.is_watertight else whole.convex_hull
        solid.density = mass / solid.volume
        center = solid.center_mass
        inertia = solid.moment_inertia  # 질량 중심 기준, 링크 축 방향
        report.append((link_name, whole.is_watertight, solid.volume, center, np.diag(inertia)))

        lines.append(f'  <link name="{link_name}">')
        for material in parts:
            lines += [f'    <visual>',
                      f'      <geometry><mesh filename="package://{PACKAGE_NAME}/meshes/{link_name}_{material}.stl"/></geometry>',
                      f'      <material name="{material}"/>',
                      f'    </visual>']
        lines += [f'    <collision>',
                  f'      <geometry><mesh filename="package://{PACKAGE_NAME}/meshes/{link_name}.stl"/></geometry>',
                  f'    </collision>',
                  f'    <inertial>',
                  f'      <origin xyz="{vector(center)}"/>',
                  f'      <mass value="{number(mass)}"/>',
                  f'      <inertia ixx="{number(inertia[0, 0])}" ixy="{number(inertia[0, 1])}" ixz="{number(inertia[0, 2])}"'
                  f' iyy="{number(inertia[1, 1])}" iyz="{number(inertia[1, 2])}" izz="{number(inertia[2, 2])}"/>',
                  f'    </inertial>',
                  f'  </link>']

    # 관절: GLB 노드의 부모 기준 위치와 축(joint1 y, joint2~4 x, joint5 y, joint6 x)을 URDF 좌표로
    glb_axes = {'joint1': (0, 1, 0), 'joint2': (1, 0, 0), 'joint3': (1, 0, 0),
                'joint4': (1, 0, 0), 'joint5': (0, 1, 0), 'joint6': (1, 0, 0)}
    for index in range(1, 7):
        joint_name = f'joint{index}'
        node = node_by_name(gltf, joint_name)
        assert 'rotation' not in node
        origin = glb_to_urdf(node.get('translation', [0, 0, 0]))
        axis = glb_to_urdf(glb_axes[joint_name])
        limit = math.radians(JOINT_LIMIT_DEGREES.get(joint_name, DEFAULT_LIMIT_DEGREES))
        parent = LINKS[index - 1][1]
        child = LINKS[index][1]
        lines += [f'  <joint name="{joint_name}" type="revolute">',
                  f'    <parent link="{parent}"/>',
                  f'    <child link="{child}"/>',
                  f'    <origin xyz="{vector(origin)}"/>',
                  f'    <axis xyz="{vector(axis)}"/>',
                  f'    <limit lower="{number(-limit)}" upper="{number(limit)}" velocity="{number(MAX_VELOCITY)}" effort="{MAX_EFFORT[joint_name]}"/>',
                  f'  </joint>']

    # 플랜지 면과 말단(tcp): 질량 없는 링크와 고정 관절
    tcp_node = node_by_name(gltf, 'tcp')
    tcp_from_joint6 = tcp_node['translation'][0]
    assert abs(tcp_from_joint6 - (FLANGE_FROM_JOINT6 + GLB_TCP_FROM_FLANGE)) < 1e-4
    lines += ['  <link name="flange"/>',
              '  <joint name="flange_fixed" type="fixed">',
              '    <parent link="link6"/>',
              '    <child link="flange"/>',
              f'    <origin xyz="{number(FLANGE_FROM_JOINT6)} 0 0"/>',
              '  </joint>',
              '  <link name="tcp"/>',
              '  <joint name="tcp_fixed" type="fixed">',
              '    <parent link="flange"/>',
              '    <child link="tcp"/>',
              f'    <origin xyz="{number(TCP_FROM_FLANGE)} 0 0"/>',
              '  </joint>',
              '</robot>', '']
    open(URDF_PATH, 'w', encoding='utf-8').write('\n'.join(lines))

    print('link       닫힘  부피(L)  질량중심(m)                 주관성(kg m2)')
    for link_name, watertight, volume, center, diagonal in report:
        print(f'{link_name:10s} {str(watertight):5s} {volume * 1000:7.3f}  {vector(np.round(center, 4)):28s} {vector(np.round(diagonal, 5))}')
    print('wrote', URDF_PATH)


if __name__ == '__main__':
    main()
