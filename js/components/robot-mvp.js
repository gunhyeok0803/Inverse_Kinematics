import AFRAME from 'aframe';
import * as THREE from 'three';
import { pushOutOfCapsule } from '../lib/capsule.js';
import { solveLinearSystem } from '../lib/linear-solve.js';

// 로봇 MVP. 세 손가락(중지, 약지, 새끼)을 쥐는 동안 말단(모델의 tcp 노드)이 손목을 따라오게 관절을 돌린다.
// 쥐기는 클러치이자 활성화 스위치다. 쥐는 동안 손목이 움직이고 돈 만큼 말단 목표를 옮기고 돌리며 손가락을 펴면 그 자리에 멈춘다.
// 그래서 손과 말단이 떨어져 있어도 조작하는 점은 늘 말단 한 점이다. 쥐기 판정은 손마다 붙은 hand-grip이 한다.
// 엄지와 검지 핀치는 그리퍼를 여닫는 데 쓴다(gripper). 12/01에 핀치 클러치에서 쥐기 클러치로 바꿨다.
// AI가 만든 기준 코드다. 5~6주에 직접 짤 CCD와 Jacobian IK를 이 결과와 비교한다.
// IK는 말단 위치와 방향을 함께 맞추는 감쇠 최소제곱(DLS)이고 joint1~joint6을 모두 돌린다(12/01, 그 전에는 위치만 맞추는 CCD).
// 손목 위치와 방향은 reference space 기준이다. #rig가 원점에 있어서 장면 좌표와 같다고 본다.
// IK에 넘기기 전에 목표점을 책상 위, 로봇 몸 밖으로 옮긴다. 그래서 말단이 책상이나 로봇 몸을 뚫고 지나가지 않는다.
const JOINT_AXES = { 1: 'y', 2: 'x', 3: 'x', 4: 'x', 5: 'y', 6: 'x' };
const AXIS_VECTORS = { x: new THREE.Vector3(1, 0, 0), y: new THREE.Vector3(0, 1, 0), z: new THREE.Vector3(0, 0, 1) };
// 관절 회전 범위. 심포니 5 도면 사양대로 joint3만 ±160°이고 나머지는 ±360°다
const JOINT_LIMITS = {
  1: THREE.MathUtils.degToRad(360),
  2: THREE.MathUtils.degToRad(360),
  3: THREE.MathUtils.degToRad(160),
  4: THREE.MathUtils.degToRad(360),
  5: THREE.MathUtils.degToRad(360),
  6: THREE.MathUtils.degToRad(360),
};
const DESK_CLEARANCE = 0.03; // 말단이 책상 윗면에서 이만큼 위로만 가게 한다 (m)
const BODY_CLEARANCE = 0.02; // 말단이 로봇 몸 캡슐 표면에서 이만큼 떨어지게 한다 (m)

// DLS IK 설정
const ROTATION_WEIGHT = 0.1;   // 방향 오차 1 rad를 위치 오차 0.1 m처럼 본다. 단위가 다른 위치와 방향을 한 식에 넣으려고 곱한다
const DAMPING = 0.01;          // 감쇠 λ. 팔이 다 펴지는 자세(특이점) 근처에서 관절이 크게 튀지 않게 한다
const MAX_STEP = 0.1;          // 한 번 반복에서 관절 하나가 도는 최대 각도 (rad)
const POSITION_TOLERANCE = 0.0001;                     // 위치 오차가 0.1 mm보다 작으면 멈춘다(계획서 IK 오차 목표)
const ROTATION_TOLERANCE = THREE.MathUtils.degToRad(0.1); // 방향 오차가 0.1°보다 작으면 멈춘다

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
    iterations: { default: 20 },   // 한 번 움직일 때 DLS 반복 횟수의 최대값. 오차가 기준보다 작아지면 먼저 멈춘다
  },

  init() {
    this.joints = null;
    this.tcp = null;
    this.draggingHand = null;                              // 지금 끌고 있는 손 엔티티
    this.dragStartTcp = new THREE.Vector3();               // 끌기를 시작한 순간 말단 위치
    this.dragStartHand = new THREE.Vector3();              // 끌기를 시작한 순간 손목 위치
    this.dragStartTcpRotation = new THREE.Quaternion();    // 끌기를 시작한 순간 말단 방향
    this.dragStartWristInverse = new THREE.Quaternion();   // 끌기를 시작한 순간 손목 방향의 역회전
    this.target = new THREE.Vector3();                     // IK에 넘기는 말단 목표 위치
    this.targetRotation = new THREE.Quaternion();          // IK에 넘기는 말단 목표 방향

    // 계산용 그릇
    this.tcpPosition = new THREE.Vector3();
    this.tcpRotation = new THREE.Quaternion();
    this.jointPosition = new THREE.Vector3();
    this.jointAxis = new THREE.Vector3();
    this.jointToTcp = new THREE.Vector3();
    this.linearPart = new THREE.Vector3();
    this.parentRotation = new THREE.Quaternion();
    this.positionError = new THREE.Vector3();
    this.rotationError = new THREE.Vector3();
    this.errorRotation = new THREE.Quaternion();
    this.wristTurn = new THREE.Quaternion();

    this.onLoaded = () => this.setupModel();
    this.el.addEventListener('model-loaded', this.onLoaded);
    if (this.el.getObject3D('mesh')) this.setupModel();

    // 끌기(쥐기)를 시작한 순간. 손이 어디에 있든 상관없다
    this.onGripStart = (evt) => {
      if (!this.tcp || this.draggingHand) return;
      const wristPosition = evt.detail.position.clone();
      this.draggingHand = evt.currentTarget;
      this.tcp.getWorldPosition(this.dragStartTcp);
      this.tcp.getWorldQuaternion(this.dragStartTcpRotation);
      this.dragStartHand.copy(wristPosition);
      this.dragStartWristInverse.copy(evt.detail.rotation).invert();
      this.setTcpMarkerLook(true);
      // 끌기를 시작한 순간의 말단 위치와 장면 행렬, 손목 위치를 알린다. 받는 쪽이 저장해도 되도록 복사본을 보낸다
      this.el.emit('drag-start', { tcpPosition: this.dragStartTcp.clone(), tcpMatrix: this.tcpMatrix(), handPosition: wristPosition });
    };
    // 쥐는 동안 매 프레임.
    // 말단 목표 위치 = 끌기를 시작한 순간 말단 위치 + 그때부터 손목이 움직인 양
    // 말단 목표 방향 = 끌기를 시작한 순간 말단 방향을 그때부터 손목이 장면 기준으로 돈 만큼 돌린 것
    this.onGripMove = (evt) => {
      if (evt.currentTarget !== this.draggingHand) return;
      this.target.subVectors(evt.detail.position, this.dragStartHand).add(this.dragStartTcp);
      this.wristTurn.multiplyQuaternions(evt.detail.rotation, this.dragStartWristInverse);
      this.targetRotation.multiplyQuaternions(this.wristTurn, this.dragStartTcpRotation);
      // 목표점을 로봇 몸 밖, 책상 위로 옮긴 뒤 IK를 푼다.
      // IK를 풀면 팔이 움직여 몸 캡슐 자리도 바뀌므로 바뀐 자리로 한 번 더 한다
      for (let pass = 0; pass < 2; pass++) {
        this.keepTargetOutsideBody(this.target);
        this.target.y = Math.max(this.target.y, this.minTargetHeight());
        this.solve(this.target, this.targetRotation);
      }
      // IK가 끝난 뒤 말단이 실제로 간 위치와 장면 행렬, 이번 프레임의 손목 위치를 알린다.
      // 목표에 못 닿으면 말단은 목표와 다를 수 있다
      this.tcp.getWorldPosition(this.tcpPosition);
      this.el.emit('drag-move', { tcpPosition: this.tcpPosition.clone(), tcpMatrix: this.tcpMatrix(), handPosition: evt.detail.position.clone() });
    };
    // 끌기를 끝낸 순간. 손가락을 펴거나 손 추적이 끊기면 온다
    this.onGripEnd = (evt) => {
      if (evt.currentTarget !== this.draggingHand) return;
      this.draggingHand = null;
      this.setTcpMarkerLook(false);
      this.el.emit('drag-end');
    };
    for (const handEl of [this.data.left, this.data.right]) {
      if (!handEl) continue;
      handEl.addEventListener('gripstarted', this.onGripStart);
      handEl.addEventListener('gripmoved', this.onGripMove);
      handEl.addEventListener('gripended', this.onGripEnd);
    }
  },

  remove() {
    this.el.removeEventListener('model-loaded', this.onLoaded);
    for (const handEl of [this.data.left, this.data.right]) {
      if (!handEl) continue;
      handEl.removeEventListener('gripstarted', this.onGripStart);
      handEl.removeEventListener('gripmoved', this.onGripMove);
      handEl.removeEventListener('gripended', this.onGripEnd);
    }
    if (this.tcpMarker && this.tcpMarker.parent) this.tcpMarker.parent.remove(this.tcpMarker);
  },

  // 모델에서 관절과 말단을 찾고 말단 자리에 작은 표시 공을 붙인다.
  setupModel() {
    const model = this.el.getObject3D('mesh');
    this.joints = [1, 2, 3, 4, 5, 6].map((i) => model.getObjectByName(`joint${i}`));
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

  // 위치와 방향을 함께 맞추는 DLS IK. 반복마다 아래 세 단계를 한다.
  // 1 오차 여섯 값: 위치 오차(목표 − 말단)와 방향 오차(말단을 목표 방향으로 돌리는 회전 벡터 × ROTATION_WEIGHT)
  // 2 Jacobian 6 × 6: 관절 j의 열은 장면 기준 관절 축 a와 관절 위치 o로 [a × (말단 − o), a × ROTATION_WEIGHT]
  //   관절을 조금씩 돌려 재지 않고 축과 위치로 바로 구한다. 6주에 직접 짤 방법(조금씩 돌려 재기)과 다르다
  // 3 관절 변화 = Jᵀ (J Jᵀ + λ² I)⁻¹ × 오차. 가장 큰 변화가 MAX_STEP을 넘으면 같은 비율로 줄이고 관절 범위 안으로 자른다
  solve(targetPosition, targetRotation) {
    for (let iteration = 0; iteration < this.data.iterations; iteration++) {
      // 1단계: 오차
      this.tcp.getWorldPosition(this.tcpPosition);
      this.tcp.getWorldQuaternion(this.tcpRotation);
      this.positionError.subVectors(targetPosition, this.tcpPosition);
      this.rotationVector(targetRotation, this.tcpRotation, this.rotationError);
      if (this.positionError.length() < POSITION_TOLERANCE && this.rotationError.length() < ROTATION_TOLERANCE) break;
      const error = [
        this.positionError.x, this.positionError.y, this.positionError.z,
        this.rotationError.x * ROTATION_WEIGHT, this.rotationError.y * ROTATION_WEIGHT, this.rotationError.z * ROTATION_WEIGHT,
      ];

      // 2단계: Jacobian 열
      const columns = this.joints.map((joint, jointIndex) => {
        // 관절 축을 장면 좌표로 바꾼다. 한 축으로만 도는 노드라 부모 회전을 곱하면 된다
        joint.parent.getWorldQuaternion(this.parentRotation);
        this.jointAxis.copy(AXIS_VECTORS[JOINT_AXES[jointIndex + 1]]).applyQuaternion(this.parentRotation).normalize();
        joint.getWorldPosition(this.jointPosition);
        this.jointToTcp.subVectors(this.tcpPosition, this.jointPosition);
        this.linearPart.crossVectors(this.jointAxis, this.jointToTcp);
        return [
          this.linearPart.x, this.linearPart.y, this.linearPart.z,
          this.jointAxis.x * ROTATION_WEIGHT, this.jointAxis.y * ROTATION_WEIGHT, this.jointAxis.z * ROTATION_WEIGHT,
        ];
      });

      // 3단계: (J Jᵀ + λ² I) y = 오차를 풀고 관절 변화 = Jᵀ y
      const dampedMatrix = [0, 1, 2, 3, 4, 5].map((row) => [0, 1, 2, 3, 4, 5].map((col) =>
        columns.reduce((sum, column) => sum + column[row] * column[col], 0) + (row === col ? DAMPING * DAMPING : 0)));
      const solution = solveLinearSystem(dampedMatrix, error);
      let changes = columns.map((column) => column.reduce((sum, value, row) => sum + value * solution[row], 0));
      const largestChange = Math.max(...changes.map(Math.abs));
      if (largestChange > MAX_STEP) changes = changes.map((change) => change * (MAX_STEP / largestChange));

      changes.forEach((change, jointIndex) => {
        const axisName = JOINT_AXES[jointIndex + 1];
        const jointLimit = JOINT_LIMITS[jointIndex + 1];
        const joint = this.joints[jointIndex];
        joint.rotation[axisName] = THREE.MathUtils.clamp(joint.rotation[axisName] + change, -jointLimit, jointLimit);
      });
      this.joints[0].updateMatrixWorld(true);
    }
  },

  // current 방향을 target 방향으로 돌리는 회전을 회전 벡터(축 방향 × 각도 rad, 장면 기준)로 out에 넣는다.
  rotationVector(target, current, out) {
    this.errorRotation.copy(current).invert().premultiply(target); // target × current⁻¹
    if (this.errorRotation.w < 0) {
      // 같은 회전을 짧은 쪽(180° 이하)으로 쓴다
      this.errorRotation.set(-this.errorRotation.x, -this.errorRotation.y, -this.errorRotation.z, -this.errorRotation.w);
    }
    const halfSine = Math.sqrt(Math.max(0, 1 - this.errorRotation.w * this.errorRotation.w));
    if (halfSine < 1e-8) {
      out.set(this.errorRotation.x * 2, this.errorRotation.y * 2, this.errorRotation.z * 2);
      return out;
    }
    const angle = 2 * Math.acos(Math.min(1, this.errorRotation.w));
    out.set(this.errorRotation.x, this.errorRotation.y, this.errorRotation.z).multiplyScalar(angle / halfSine);
    return out;
  },
});
