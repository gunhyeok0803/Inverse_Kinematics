# Blender에서 실행: Robotiq 2F-85 그리퍼를 실제 모양 메시로 만든다. 연구실 그리퍼 사양을 받기 전까지 쓴다(계획서 v2.3 3주).
# 메시와 관절 위치는 PickNik Robotics의 ros2_robotiq_gripper 저장소(robotiq_description, BSD-3-Clause)에서 가져왔다.
#   https://github.com/PickNikRobotics/ros2_robotiq_gripper
#   Copyright (c) 2022, PickNik Robotics. All rights reserved. 라이선스 전문은 SOURCE_DIR/LICENSE.txt
# 메시 원본(.dae 10개)은 저장소 밖 SOURCE_DIR에 둔다. Blender 5에는 .dae 불러오기가 없어서 이 스크립트가 XML을 직접 읽는다.
# 관절(robotiq_2f_85_macro.urdf.xacro): 너클 축 ±0.03060114, 0, 0.05490452 / 손가락 ±0.03152616, 0, -0.00376347
#   손가락 끝 축 ±0.00563134, 0, 0.04718515 / 안쪽 너클 축 ±0.0127, 0, 0.06142 / 모두 축 0, -1, 0, 각도 0(열림)~0.8(닫힘)
#   left는 너클과 안쪽 너클이 +각도, 손가락 끝이 -각도로 닫히고 right는 부호가 반대다(mimic multiplier -1).
# ROS 모델은 z가 공구 방향, x가 손가락이 벌어지는 방향(left가 +x)이다. 여기서는 심포니 5 joint6처럼 x를 공구 방향으로 두려고
#   ROS (x, y, z)를 glTF (z, -y, x)로 옮긴다. 그러면 관절 축은 glTF +y가 되고 left 손가락은 glTF +z 쪽이다.
# 연결판(ur_to_robotiq_adapter.dae)은 UR 플랜지용이다. UR 플랜지는 심포니 5와 같은 ISO 9409-1-50-4-M6이라 그대로 쓴다.
#   메시로 잰 두께는 16.9 mm이고(아래 면 z -0.003, 그리퍼가 앉는 윗면 z 0.0139) 그리퍼 바탕의 기준점이 연결판 윗면에 온다.
# 기준점(gripper 노드)은 로봇 플랜지 면 가운데이고 gripper_tcp는 다 닫혔을 때 두 손가락 끝 패드 사이 가운데다. 이 점이 말단이 된다.
# DECIMATE에 1보다 작은 값을 넣으면 그 부품의 삼각형을 그 비율로 줄여 내보낸다(Quest가 무거울 때).
import bpy, bmesh, math, os
import xml.etree.ElementTree as ET
from mathutils import Vector, Matrix

SCENE_NAME = "Gripper2F85"
COLL_NAME = "gripper_2f85"
SOURCE_DIR = r"C:\Users\rnsgu\Desktop\경희\학부연구생\과제\Inverse_Kinematics\기록\모델\robotiq_2f85"
OUT = r"C:\Users\rnsgu\Desktop\경희\학부연구생\과제\Inverse_Kinematics\프로젝트 1\assets\models\gripper-2f85.glb"

ADAPTER_BOTTOM = -0.003   # 연결판 메시에서 로봇 플랜지에 닿는 면 (ROS z)
ADAPTER_TOP = 0.0139      # 연결판 메시에서 그리퍼 바탕이 앉는 면 (ROS z)
CLOSED_ANGLE = 0.8
DECIMATE = {}             # 예: {"robotiq_base": 0.3}

# (노드 이름, 부모, ROS 기준 위치, 메시 파일, 관절 부호). 관절 부호는 닫힐 때 glTF y축 회전 방향이다
LINKS = []
for side, sign in (("left", 1), ("right", -1)):
    LINKS += [
        (f"{side}_knuckle", "gripper_base", (sign * 0.03060114, 0.0, 0.05490452), f"{side}_knuckle", sign),
        (f"{side}_finger", f"{side}_knuckle", (sign * 0.03152616, 0.0, -0.00376347), f"{side}_finger", 0),
        (f"{side}_finger_tip", f"{side}_finger", (sign * 0.00563134, 0.0, 0.04718515), f"{side}_finger_tip", -sign),
        (f"{side}_inner_knuckle", "gripper_base", (sign * 0.0127, 0.0, 0.06142), f"{side}_inner_knuckle", sign),
    ]


def ros2bl(p):
    """ROS (x, y, z) → glTF (z, -y, x) → Blender (glTF x, -glTF z, glTF y) = (z, -x, -y)."""
    return Vector((p[2], -p[0], -p[1]))


def gl2bl(p):
    return Vector((p[0], -p[2], p[1]))


def read_dae(path):
    """Blender가 내보낸 단순한 .dae에서 점, 삼각형, 삼각형마다 색을 읽는다. 노드 행렬도 곱한다."""
    root = ET.parse(path).getroot()
    ns = {'c': root.tag.split('}')[0].strip('{')}
    colors = {}
    for eff in root.findall('.//c:library_effects/c:effect', ns):
        d = eff.find('.//c:diffuse/c:color', ns)
        colors[eff.get('id')] = tuple(float(v) for v in d.text.split()) if d is not None else (0.5, 0.5, 0.5, 1)
    material_color = {}
    for mat in root.findall('.//c:library_materials/c:material', ns):
        material_color[mat.get('id')] = colors[mat.find('c:instance_effect', ns).get('url').lstrip('#')]
    node = root.find('.//c:library_visual_scenes/c:visual_scene/c:node', ns)
    matrix_el = node.find('c:matrix', ns)
    node_matrix = Matrix([[float(v) for v in matrix_el.text.split()][r * 4:r * 4 + 4] for r in range(4)]) if matrix_el is not None else Matrix.Identity(4)
    symbol_color = {im.get('symbol'): material_color[im.get('target').lstrip('#')] for im in node.findall('.//c:instance_material', ns)}

    mesh = root.find('.//c:library_geometries/c:geometry/c:mesh', ns)
    src = mesh.find('c:vertices/c:input[@semantic="POSITION"]', ns).get('source').lstrip('#')
    values = [float(v) for v in mesh.find(f'c:source[@id="{src}"]/c:float_array', ns).text.split()]
    points = [node_matrix @ Vector(values[i:i + 3]) for i in range(0, len(values), 3)]
    triangles = []
    for prim in list(mesh):
        kind = prim.tag.split('}')[1]
        if kind not in ('triangles', 'polylist'):
            continue
        inputs = prim.findall('c:input', ns)
        stride = max(int(i.get('offset')) for i in inputs) + 1
        vertex_offset = int(next(i for i in inputs if i.get('semantic') == 'VERTEX').get('offset'))
        indices = [int(v) for v in prim.find('c:p', ns).text.split()]
        color = symbol_color.get(prim.get('material'), (0.5, 0.5, 0.5, 1))
        for t in range(int(prim.get('count'))):
            base = t * 3 * stride
            triangles.append(((indices[base + vertex_offset], indices[base + stride + vertex_offset],
                               indices[base + 2 * stride + vertex_offset]), color))
    return points, triangles


def run():
    scene = bpy.data.scenes.get(SCENE_NAME) or bpy.data.scenes.new(SCENE_NAME)
    bpy.context.window.scene = scene
    coll = bpy.data.collections.get(COLL_NAME)
    if coll:
        for o in list(coll.objects):
            bpy.data.objects.remove(o, do_unlink=True)
    else:
        coll = bpy.data.collections.new(COLL_NAME)
        scene.collection.children.link(coll)
    for m in [m for m in bpy.data.meshes if m.users == 0]:
        bpy.data.meshes.remove(m)

    materials = {}

    def material_for(color):
        key = tuple(round(c, 3) for c in color[:3])
        if key in materials:
            return materials[key]
        name = "gripper_dark" if key[0] < 0.1 else ("gripper_mid" if key[0] < 0.5 else "gripper_light")
        name = f"{name}_{len(materials)}"
        mat = bpy.data.materials.get(name) or bpy.data.materials.new(name)
        mat.use_nodes = True
        bsdf = next(n for n in mat.node_tree.nodes if n.type == "BSDF_PRINCIPLED")
        sock = {s.identifier: s for s in bsdf.inputs}
        sock['Base Color'].default_value = (*key, 1.0)   # .dae 색은 이미 linear 값이다
        sock['Metallic'].default_value = 0.0
        sock['Roughness'].default_value = 0.55 if key[0] < 0.1 else 0.4
        mat.diffuse_color = (*key, 1.0)
        materials[key] = mat
        return mat

    def empty(name, parent, location_bl):
        e = bpy.data.objects.new(name, None)
        e.empty_display_size = 0.01
        e.empty_display_type = 'ARROWS'
        coll.objects.link(e)
        e.parent = parent
        e.matrix_parent_inverse.identity()
        e.location = location_bl
        return e

    def mesh_object(name, parent, source, z_shift=0.0):
        points, triangles = read_dae(os.path.join(SOURCE_DIR, source + ".dae"))
        bm = bmesh.new()
        verts = [bm.verts.new(ros2bl((p.x, p.y, p.z + z_shift))) for p in points]
        mats = []
        skipped = 0
        for (a, b, c), color in triangles:
            mat = material_for(color)
            if mat not in mats:
                mats.append(mat)
            try:
                f = bm.faces.new((verts[a], verts[b], verts[c]))
            except ValueError:
                skipped += 1
                continue
            f.material_index = mats.index(mat)
            f.smooth = True
        bmesh.ops.remove_doubles(bm, verts=bm.verts[:], dist=1e-7)
        for ed in bm.edges:
            if len(ed.link_faces) != 2 or ed.calc_face_angle(0.0) > math.radians(35):
                ed.smooth = False
        me = bpy.data.meshes.new(name + "_mesh")
        bm.to_mesh(me)
        bm.free()
        for mat in mats:
            me.materials.append(mat)
        mo = bpy.data.objects.new(name + "_mesh", me)
        coll.objects.link(mo)
        mo.parent = parent
        mo.matrix_parent_inverse.identity()
        ratio = DECIMATE.get(source, 1.0)
        if ratio < 1.0:
            mod = mo.modifiers.new("decimate", 'DECIMATE')
            mod.ratio = ratio
        if skipped:
            print(name, "skipped faces", skipped)
        return mo

    root = empty("gripper", None, Vector((0, 0, 0)))
    root["note"] = ("Robotiq 2F-85(PickNik ros2_robotiq_gripper 메시, BSD-3-Clause). 기준점은 로봇 플랜지 면 가운데, 공구 방향 +x, "
                    "손가락은 ±z로 벌어짐. 관절은 y축 회전, 0 열림 0.8 닫힘")
    adapter_thickness = ADAPTER_TOP - ADAPTER_BOTTOM
    # 연결판: 메시를 옮겨 로봇에 닿는 면이 기준점에 오게 한다
    mesh_object("adapter", root, "ur_to_robotiq_adapter", z_shift=-ADAPTER_BOTTOM)
    base = empty("gripper_base", root, gl2bl((adapter_thickness, 0, 0)))
    mesh_object("gripper_base", base, "robotiq_base")
    nodes = {"gripper_base": base}
    joint_signs = {}
    for name, parent, origin, source, sign in LINKS:
        node = empty(name, nodes[parent], ros2bl(origin))
        nodes[name] = node
        joint_signs[name] = sign
        mesh_object(name, node, source)

    def set_angle(angle):
        for name, sign in joint_signs.items():
            nodes[name].rotation_euler = (0, 0, sign * angle)   # glTF y축 = Blender z축, 방향 같음
        bpy.context.view_layer.update()

    def tip_points(side):
        mo = bpy.data.objects[f"{side}_finger_tip_mesh"]
        return [mo.matrix_world @ v.co for v in mo.data.vertices]

    # 확인: 열림과 닫힘에서 두 손가락 끝 안쪽 면 사이 거리, 닫혔을 때 안쪽 면의 가운데를 잰다.
    # Blender y = -glTF z라서 left(glTF +z)는 Blender y가 음수다
    result = {}
    for angle in (0.0, CLOSED_ANGLE):
        set_angle(angle)
        left, right = tip_points("left"), tip_points("right")
        left_inner = max(p.y for p in left)
        right_inner = min(p.y for p in right)
        face = [p for p in left if p.y > left_inner - 0.0005]
        result[angle] = {
            "gap_mm": round((right_inner - left_inner) * 1000, 2),
            "face_x_mm": (round(min(p.x for p in face) * 1000, 2), round(max(p.x for p in face) * 1000, 2)),
            "face_width_mm": round((max(p.z for p in face) - min(p.z for p in face)) * 1000, 2),
            "tip_end_mm": round(max(p.x for p in left + right) * 1000, 2),
        }
        print("angle", angle, result[angle])
    closed_face = result[CLOSED_ANGLE]["face_x_mm"]
    tcp_x = (closed_face[0] + closed_face[1]) / 2000
    set_angle(0.0)
    tcp = empty("gripper_tcp", root, gl2bl((tcp_x, 0, 0)))
    print(f"adapter {adapter_thickness * 1000:.1f} mm, tcp along tool {tcp_x * 1000:.2f} mm from robot flange")

    depsgraph = bpy.context.evaluated_depsgraph_get()
    total = 0
    for o in coll.objects:
        if o.type == 'MESH':
            ev = o.evaluated_get(depsgraph).to_mesh()
            total += sum(len(p.vertices) - 2 for p in ev.polygons)
            o.evaluated_get(depsgraph).to_mesh_clear()
    print("total tris after decimate", total, "materials", len(materials))
    export(coll, root)


def export(coll, root):
    for sc in bpy.data.scenes:
        for vl in sc.view_layers:
            for o in sc.objects:
                o.select_set(False, view_layer=vl)
    for o in coll.objects:
        o.select_set(True)
    bpy.context.view_layer.objects.active = root
    bpy.ops.export_scene.gltf(filepath=OUT, export_format='GLB', use_selection=True, use_active_scene=True, export_yup=True,
                              export_apply=True, export_texcoords=False, export_normals=True, export_tangents=False,
                              export_materials='EXPORT', export_extras=True, export_cameras=False, export_lights=False,
                              export_animations=False, export_skins=False, export_morph=False, export_vertex_color='NONE')
    print("exported", OUT, os.path.getsize(OUT), "bytes")


run()
