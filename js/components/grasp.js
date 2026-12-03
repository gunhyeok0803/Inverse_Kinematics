import AFRAME from 'aframe';
import * as THREE from 'three';
import { pointInTcp, isInsideRegion } from '../lib/grasp.js';
import { invertMatrix, multiplyMatrices } from '../lib/transform.js';
import { rowsFromMatrix4 } from '../lib/matrix-rows.js';

// 집기 (3주 12/01). 그리퍼가 닫히기 시작하는 순간 물체가 두 손가락 사이에 있는지 판정하고, 집히면 물체가 말단을 따라가게 한다.
// 판정 계산(pointInTcp, isInsideRegion)은 사용자가 js/lib/grasp.js에 짰다.
// 집기 유지 계산(hold, follow)은 사용자가 이 파일에 짠다. 나머지 틀과 표시는 AI가 짰다.
// 손가락 사이 범위는 말단 기준 좌표(x 손가락 끝 방향, y 패드 폭 방향, z 손가락이 벌어지는 방향)로 정한다.
// 물체 중심만 보므로 패드 범위를 물체 반 변만큼 넓혀서, 물체 어디든 패드에 걸리면 집히게 한다.
// 범위는 말단에 반투명 초록 상자로 띄운다. 집히면 물체가 잠깐 초록, 아니면 잠깐 빨강으로 바뀐다.
// 집히면 그리퍼에 물체 폭을 알려 패드가 물체 면에서 멈추게 하고, 집은 순간 말단 기준 물체 행렬을 기억한다.
// 말단이 움직일 때마다 물체를 그 말단 기준 자리에 놓는다(ghost-copy와 같은 계산). 그리퍼가 열리기 시작하면 놓는다.

// 그리퍼 모델(tools/build_gripper_2f85.py)에서 잰 값. 말단 기준이고 단위는 m다
const PAD_START = -0.0325;     // 열린 패드 면이 시작하는 곳(그리퍼 바탕 쪽) x
const PAD_END = 0.0055;        // 열린 패드 면이 끝나는 곳(손가락 끝 쪽) x
const BASE_TOP = -0.0538;      // 그리퍼 바탕 윗면 x. 물체가 이보다 깊이 들어갈 수 없다
const PAD_HALF_WIDTH = 0.011;  // 패드 폭 22 mm의 반
const OPEN_HALF_GAP = 0.0425;  // 다 열렸을 때 두 패드 안쪽 면 사이 85 mm의 반

AFRAME.registerComponent('grasp', {
  schema: {
    robot: { type: 'selector' },   // 로봇 엔티티. 모델의 tcp 노드가 말단이다
    gripper: { type: 'selector' }, // 그리퍼 엔티티. gripper-closing을 보낸다
    object: { type: 'selector' },  // 집을 물체(a-box)
    enabled: { default: true },    // false면(DRAW 모드, 펜 도구) 판정하지 않고 손가락 사이 범위 상자도 숨긴다
  },

  init() {
    this.objectInTcp = null; // 집은 순간 말단 기준 물체 행렬. 집고 있지 않으면 null
    this.objectColor = null; // 물체 원래 색. 물체의 material이 init 뒤에 준비될 수 있어서 처음 바꿀 때 읽는다
    this.flashTimer = null;

    this.onClosing = () => this.check();
    this.onOpening = () => this.release();
    // 로봇은 IK가 끝날 때마다 drag-move를 보낸다. evt.detail.tcpMatrix는 말단이 실제로 간 장면 행렬이다
    this.onDragMove = (evt) => {
      if (this.objectInTcp) this.follow(rowsFromMatrix4(evt.detail.tcpMatrix));
    };
    if (this.data.gripper) {
      this.data.gripper.addEventListener('gripper-closing', this.onClosing);
      this.data.gripper.addEventListener('gripper-opening', this.onOpening);
    }
    if (this.data.robot) this.data.robot.addEventListener('drag-move', this.onDragMove);
  },

  update() {
    if (this.regionBox) this.regionBox.visible = this.data.enabled;
  },

  remove() {
    if (this.data.gripper) {
      this.data.gripper.removeEventListener('gripper-closing', this.onClosing);
      this.data.gripper.removeEventListener('gripper-opening', this.onOpening);
    }
    if (this.data.robot) this.data.robot.removeEventListener('drag-move', this.onDragMove);
    if (this.regionBox && this.regionBox.parent) this.regionBox.parent.remove(this.regionBox);
    clearTimeout(this.flashTimer);
  },

  // 손가락 사이 범위. 물체 반 변(halfSize)만큼 패드 범위를 넓히고 물체가 패드 사이에 들어갈 만큼만 z를 남긴다
  region() {
    const halfSize = this.data.object.getAttribute('geometry').width / 2;
    return {
      x: { min: Math.max(PAD_START - halfSize, BASE_TOP + halfSize), max: PAD_END + halfSize },
      y: { min: -(PAD_HALF_WIDTH + halfSize), max: PAD_HALF_WIDTH + halfSize },
      z: { min: -(OPEN_HALF_GAP - halfSize), max: OPEN_HALF_GAP - halfSize },
    };
  },

  tcpNode() {
    const model = this.data.robot && this.data.robot.getObject3D('mesh');
    return model ? model.getObjectByName('tcp') : null;
  },

  // 범위를 말단에 반투명 초록 상자로 붙인다. 그리퍼를 붙인 뒤에 한 번만 만든다
  tick() {
    if (this.regionBox) return;
    const tcp = this.tcpNode();
    if (!tcp || !this.data.gripper.components.gripper || !this.data.gripper.components.gripper.attached) return;
    const region = this.region();
    this.regionBox = new THREE.Mesh(
      new THREE.BoxGeometry(region.x.max - region.x.min, region.y.max - region.y.min, region.z.max - region.z.min),
      new THREE.MeshBasicMaterial({ color: '#2BB673', transparent: true, opacity: 0.18, depthWrite: false })
    );
    this.regionBox.position.set((region.x.min + region.x.max) / 2, (region.y.min + region.y.max) / 2, (region.z.min + region.z.max) / 2);
    this.regionBox.userData.deskCollision = false; // 표시용이라 robot-mvp의 책상 충돌에서 뺀다
    this.regionBox.visible = this.data.enabled;
    tcp.add(this.regionBox);
  },

  // 그리퍼가 닫히기 시작한 순간
  check() {
    const tcp = this.tcpNode();
    if (!tcp || !this.data.enabled) return;
    tcp.updateWorldMatrix(true, false);
    const tcpInScene = rowsFromMatrix4(tcp.matrixWorld);
    const objectCenter = this.data.object.object3D.getWorldPosition(new THREE.Vector3());
    const pointInScene = { x: objectCenter.x, y: objectCenter.y, z: objectCenter.z };

    const point = pointInTcp(tcpInScene, pointInScene);
    if (!point) {
      console.log('[집기] pointInTcp가 아직 비어 있음');
      return;
    }
    const inside = isInsideRegion(point, this.region());
    console.log('[집기] 말단 기준 물체 중심 (m)', point.x.toFixed(4), point.y.toFixed(4), point.z.toFixed(4), '손가락 사이', inside);
    if (inside) {
      this.hold(tcpInScene);
      this.data.gripper.emit('gripper-close-to', { width: this.data.object.getAttribute('geometry').width });
    }
    this.el.emit(inside ? 'grasp-start' : 'grasp-miss', { point });
    this.flash(inside ? '#2BB673' : '#D64545');
  },

  // 집은 순간. tcpInScene은 이 순간 장면 기준 말단 행렬이다.
  // 이 순간 말단 기준으로 물체가 어디 있는지 기억해 둔다(ghost-copy의 dragStart와 같은 계산)
  hold(tcpInScene) {
    const objectInScene = rowsFromMatrix4(this.objectMatrix()); // 장면 기준 물체 행렬
    // 1단계: 장면 기준 물체 행렬을 말단 기준으로 바꿔 this.objectInTcp에 저장
    this.objectInTcp = multiplyMatrices(invertMatrix(tcpInScene), objectInScene);
  },

  // 집고 있는 동안 말단이 움직일 때마다. tcpInScene은 말단이 실제로 간 장면 행렬이다.
  // 물체를 기억해 둔 말단 기준 자리에 놓는다(ghost-copy의 dragMove와 같은 계산)
  follow(tcpInScene) {
    let objectInScene = null; // 장면 기준 물체 행렬
    // 1단계: 지금 장면 기준 말단 행렬과 저장한 말단 기준 물체 행렬로 장면 기준 물체 행렬을 구해 objectInScene에 넣음
    objectInScene = multiplyMatrices(tcpInScene, this.objectInTcp);
    // 2단계: 물체를 그 자리에 놓음
    if (objectInScene) this.placeObject(objectInScene);
  },

  // 그리퍼가 열리기 시작한 순간 놓는다. 물체는 놓은 자리에 그대로 남는다(중력은 없다)
  release() {
    if (!this.objectInTcp) return;
    this.objectInTcp = null;
    this.el.emit('grasp-end');
  },

  // 아래 두 함수는 three.js와 행렬을 주고받는 틀이라 AI가 짰다(ghost-copy와 같다).

  // 물체의 장면 행렬(three.js Matrix4). 화면을 그리기 전이라도 최신 값을 쓰도록 먼저 갱신한다
  objectMatrix() {
    const object3D = this.data.object.object3D;
    object3D.updateWorldMatrix(true, false);
    return object3D.matrixWorld;
  },

  // 행마다 배열 하나인 4x4 장면 행렬 rows대로 물체의 위치와 방향을 정한다.
  // 물체가 장면 바로 아래에 있어서 장면 행렬이 곧 물체의 부모 기준 행렬이다
  placeObject(rows) {
    const matrix4 = new THREE.Matrix4().set(...rows.flat()); // set은 행 순서로 16개 값을 받는다
    const object3D = this.data.object.object3D;
    matrix4.decompose(object3D.position, object3D.quaternion, object3D.scale);
  },

  // 물체 색을 잠깐 바꿨다가 되돌린다
  flash(color) {
    if (!this.objectColor) this.objectColor = this.data.object.getAttribute('material').color;
    clearTimeout(this.flashTimer);
    this.data.object.setAttribute('material', 'color', color);
    this.flashTimer = setTimeout(() => this.data.object.setAttribute('material', 'color', this.objectColor), 800);
  },
});
