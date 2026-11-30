import AFRAME from 'aframe';
import * as THREE from 'three';
import { pushOutOfCapsule } from '../lib/capsule.js';

// 로봇 MVP. 말단(모델의 tcp 노드)을 핀치로 끌면 관절이 따라온다.
// 핀치는 클러치다. 어디서 핀치하든 핀치를 쥐는 동안 손이 움직인 양만큼 말단 목표를 옮기고 놓으면 멈춘다.
// 그래서 손과 말단이 떨어져 있어도 조작하는 점은 늘 말단 한 점이다(계획서 v2.3 3주).
// AI가 만든 기준 코드다. 5~6주에 직접 짤 CCD와 Jacobian IK를 이 결과와 비교한다.
// IK는 위치만 맞추는 CCD이고 joint1~joint5만 돌린다. joint6은 말단을 감는 축이라 위치에 영향이 없다.
// 핀치 위치는 reference space 기준이다. #rig가 원점에 있어서 장면 좌표와 같다고 본다.
// IK에 넘기기 전에 목표점을 책상 위, 로봇 몸 밖으로 옮긴다. 그래서 말단이 책상이나 로봇 몸을 뚫고 지나가지 않는다.
const JOINT_AXES = { 1: 'y', 2: 'x', 3: 'x', 4: 'x', 5: 'y' };
const AXIS_VECTORS = { x: new THREE.Vector3(1, 0, 0), y: new THREE.Vector3(0, 1, 0), z: new THREE.Vector3(0, 0, 1) };
// 관절 회전 범위. 심포니 5 도면 사양대로 joint3만 ±160°이고 나머지는 ±360°다
const JOINT_LIMITS = {
  1: THREE.MathUtils.degToRad(360),
  2: THREE.MathUtils.degToRad(360),
  3: THREE.MathUtils.degToRad(160),
  4: THREE.MathUtils.degToRad(360),
  5: THREE.MathUtils.degToRad(360),
};
const DESK_CLEARANCE = 0.03; // 말단이 책상 윗면에서 이만큼 위로만 가게 한다 (m)
const BODY_CLEARANCE = 0.02; // 말단이 로봇 몸 캡슐 표면에서 이만큼 떨어지게 한다 (m)

// 로봇 몸을 감싸는 캡슐 세 개. 말단이 닿을 수 있는 기둥, 위팔, 아래팔만 감싼다.
// 말단은 손목보다 앞에 붙어 있어서 손목 쪽으로는 들어가지 못한다.
// start, end는 node 기준 좌표이고 치수는 tools/build_symphony5_drawing.py의 부품 값(심포니 5 도면)에서 가져왔다(단위 m).
// 위팔과 아래팔은 관절 축 방향(x)으로 0.1378 m, 0.0066 m 비켜 있어서 선분도 그만큼 옮긴다.
// 반지름은 그 마디에서 가장 굵은 부품에 맞췄다(기둥은 받침 고리, 위팔은 아래 고리, 아래팔은 팔꿈치 굽은 관).
const BODY_CAPSULES = [
  { name: '기둥', node: 'joint1', start: [0, -0.095, 0], end: [0, 0.072, 0], radius: 0.082 },       // 받침 바닥에서 어깨 축까지
  { name: '위팔', node: 'joint2', start: [0.1378, 0, 0], end: [0.1378, 0.425, 0], radius: 0.0592 },  // 어깨에서 팔꿈치까지
  { name: '아래팔', node: 'joint3', start: [0.0066, 0, 0], end: [0.0066, 0.3923, 0], radius: 0.057 }, // 팔꿈치에서 손목까지
];

AFRAME.registerComponent('robot-mvp', {
  schema: {
    left: { type: 'selector' },    // 왼손 엔티티
    right: { type: 'selector' },   // 오른손 엔티티
    desk: { type: 'selector' },    // 책상 엔티티. 말단이 책상을 뚫지 않게 높이를 읽는다
    iterations: { default: 12 },   // 한 번 움직일 때 CCD 반복 횟수
  },

  init() {
    this.joints = null;
    this.tcp = null;
    this.draggingHand = null;                 // 지금 끌고 있는 손 엔티티
    this.dragStartTcp = new THREE.Vector3();  // 끌기를 시작한 순간 말단 위치
    this.dragStartHand = new THREE.Vector3(); // 끌기를 시작한 순간 핀치 위치
    this.target = new THREE.Vector3();        // IK에 넘기는 말단 목표

    // 계산용 그릇
    this.tcpPosition = new THREE.Vector3();
    this.jointPosition = new THREE.Vector3();
    this.jointAxis = new THREE.Vector3();
    this.jointToTcp = new THREE.Vector3();
    this.jointToTarget = new THREE.Vector3();
    this.crossProduct = new THREE.Vector3();
    this.parentRotation = new THREE.Quaternion();

    this.onLoaded = () => this.setupModel();
    this.el.addEventListener('model-loaded', this.onLoaded);
    if (this.el.getObject3D('mesh')) this.setupModel();

    // 끌기를 시작한 순간. 핀치 위치는 어디든 상관없다
    this.onPinchStart = (evt) => {
      if (!this.tcp || this.draggingHand) return;
      const pinchPosition = evt.detail.position.clone(); // A-Frame이 detail 객체를 다시 쓰므로 복사한다
      this.draggingHand = evt.currentTarget;
      this.tcp.getWorldPosition(this.dragStartTcp);
      this.dragStartHand.copy(pinchPosition);
      this.setTcpMarkerLook(true);
      // 끌기를 시작한 순간의 말단 위치와 장면 행렬, 핀치 위치를 알린다. 받는 쪽이 저장해도 되도록 복사본을 보낸다
      this.el.emit('drag-start', { tcpPosition: this.dragStartTcp.clone(), tcpMatrix: this.tcpMatrix(), handPosition: pinchPosition });
    };
    // 끄는 동안 매 프레임. 말단 목표 = 끌기를 시작한 순간 말단 위치 + 그때부터 손이 움직인 양
    this.onPinchMove = (evt) => {
      if (evt.currentTarget !== this.draggingHand) return;
      this.target.subVectors(evt.detail.position, this.dragStartHand).add(this.dragStartTcp);
      // 목표점을 로봇 몸 밖, 책상 위로 옮긴 뒤 IK를 푼다.
      // IK를 풀면 팔이 움직여 몸 캡슐 자리도 바뀌므로 바뀐 자리로 한 번 더 한다
      for (let pass = 0; pass < 2; pass++) {
        this.keepTargetOutsideBody(this.target);
        this.target.y = Math.max(this.target.y, this.minTargetHeight());
        this.solve(this.target);
      }
      // IK가 끝난 뒤 말단이 실제로 간 위치와 장면 행렬, 이번 프레임의 핀치 위치를 알린다.
      // 목표에 못 닿으면 말단은 목표와 다를 수 있다. 핀치 위치는 A-Frame이 다시 쓰는 객체라 복사한다
      this.tcp.getWorldPosition(this.tcpPosition);
      this.el.emit('drag-move', { tcpPosition: this.tcpPosition.clone(), tcpMatrix: this.tcpMatrix(), handPosition: evt.detail.position.clone() });
    };
    // 끌기를 끝낸 순간
    this.onPinchEnd = (evt) => {
      if (evt.currentTarget !== this.draggingHand) return;
      this.draggingHand = null;
      this.setTcpMarkerLook(false);
      this.el.emit('drag-end');
    };
    for (const handEl of [this.data.left, this.data.right]) {
      if (!handEl) continue;
      handEl.addEventListener('pinchstarted', this.onPinchStart);
      handEl.addEventListener('pinchmoved', this.onPinchMove);
      handEl.addEventListener('pinchended', this.onPinchEnd);
    }
  },

  remove() {
    this.el.removeEventListener('model-loaded', this.onLoaded);
    for (const handEl of [this.data.left, this.data.right]) {
      if (!handEl) continue;
      handEl.removeEventListener('pinchstarted', this.onPinchStart);
      handEl.removeEventListener('pinchmoved', this.onPinchMove);
      handEl.removeEventListener('pinchended', this.onPinchEnd);
    }
    if (this.tcpMarker && this.tcpMarker.parent) this.tcpMarker.parent.remove(this.tcpMarker);
  },

  // 모델에서 관절과 말단을 찾고 말단 자리에 작은 표시 공을 붙인다.
  setupModel() {
    const model = this.el.getObject3D('mesh');
    this.joints = [1, 2, 3, 4, 5].map((i) => model.getObjectByName(`joint${i}`));
    this.tcp = model.getObjectByName('tcp');
    this.bodyCapsules = BODY_CAPSULES.map((capsule) => ({
      name: capsule.name,
      node: model.getObjectByName(capsule.node),
      start: new THREE.Vector3(...capsule.start),
      end: new THREE.Vector3(...capsule.end),
      radius: capsule.radius,
    }));
    if (this.tcpMarker) return;
    // 말단이 어디인지만 보여 주는 공이라 작게 만든다. 잡는 범위와는 상관없다
    this.tcpMarker = new THREE.Mesh(
      new THREE.SphereGeometry(0.012, 20, 12),
      new THREE.MeshStandardMaterial({ color: '#FF8A3D', roughness: 0.5 })
    );
    this.tcp.add(this.tcpMarker);
  },

  // 끄는 동안에는 표시 공을 조금 키우고 더 밝게 한다.
  setTcpMarkerLook(dragging) {
    if (!this.tcpMarker) return;
    this.tcpMarker.scale.setScalar(dragging ? 1.4 : 1);
    this.tcpMarker.material.color.set(dragging ? '#FFB27A' : '#FF8A3D');
  },

  // 말단의 장면 행렬 복사본. 왼쪽 위 3x3이 말단 방향, 마지막 열이 말단 위치다(three.js Matrix4).
  tcpMatrix() {
    this.tcp.updateWorldMatrix(true, false);
    return this.tcp.matrixWorld.clone();
  },

  // 말단이 책상을 뚫지 않도록 목표점 높이의 아래 한계를 정한다.
  minTargetHeight() {
    const desk = this.data.desk;
    const deskHeight = desk && desk.components.desk ? desk.components.desk.data.height : 0;
    return deskHeight + DESK_CLEARANCE;
  },

  // 목표점이 로봇 몸 캡슐 안이면 캡슐 표면 밖(BODY_CLEARANCE만큼 더)으로 밀어낸다. target을 직접 바꾼다.
  // 캡슐 선분은 관절 기준 좌표라서 지금 자세의 장면 좌표로 바꿔서 쓴다.
  keepTargetOutsideBody(target) {
    for (const capsule of this.bodyCapsules) {
      const start = capsule.node.localToWorld(capsule.start.clone());
      const end = capsule.node.localToWorld(capsule.end.clone());
      pushOutOfCapsule(target, start, end, capsule.radius + BODY_CLEARANCE);
    }
  },

  // 위치만 맞추는 CCD. 끝 관절부터 하나씩, 말단이 목표 쪽을 보도록 그 관절 축으로 돌린다.
  solve(target) {
    for (let iteration = 0; iteration < this.data.iterations; iteration++) {
      for (let jointIndex = this.joints.length - 1; jointIndex >= 0; jointIndex--) {
        const joint = this.joints[jointIndex];
        const axisName = JOINT_AXES[jointIndex + 1];

        // 관절 축을 장면 좌표로 바꾼다. 한 축으로만 도는 노드라 부모 회전을 곱하면 된다.
        joint.parent.getWorldQuaternion(this.parentRotation);
        this.jointAxis.copy(AXIS_VECTORS[axisName]).applyQuaternion(this.parentRotation).normalize();
        joint.getWorldPosition(this.jointPosition);
        this.tcp.getWorldPosition(this.tcpPosition);

        // 두 방향을 축에 수직인 평면에 내린 뒤 그 사이 각을 부호까지 구한다.
        this.jointToTcp.subVectors(this.tcpPosition, this.jointPosition).projectOnPlane(this.jointAxis);
        this.jointToTarget.subVectors(target, this.jointPosition).projectOnPlane(this.jointAxis);
        if (this.jointToTcp.lengthSq() < 1e-10 || this.jointToTarget.lengthSq() < 1e-10) continue;
        this.crossProduct.crossVectors(this.jointToTcp, this.jointToTarget);
        const angle = Math.atan2(this.crossProduct.dot(this.jointAxis), this.jointToTcp.dot(this.jointToTarget));

        const jointLimit = JOINT_LIMITS[jointIndex + 1];
        joint.rotation[axisName] = THREE.MathUtils.clamp(joint.rotation[axisName] + angle, -jointLimit, jointLimit);
        joint.updateMatrixWorld(true);
      }
      this.tcp.getWorldPosition(this.tcpPosition);
      if (this.tcpPosition.distanceTo(target) < 0.001) break;
    }
  },
});
