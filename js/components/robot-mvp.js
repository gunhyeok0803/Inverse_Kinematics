import AFRAME from 'aframe';
import * as THREE from 'three';
import { ConvexHull } from 'three/addons/math/ConvexHull.js';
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
// IK를 푼 뒤에는 위팔부터 그리퍼 손가락까지의 메시 정점과 잡은 물체 꼭짓점 중 가장 낮은 점을 찾는다(책상 충돌, 12/03).
// 그 점이 책상 윗면보다 낮으면 그만큼 목표점을 올려 다시 푼다. 그래서 그리퍼를 기울이거나 상자를 잡아도 책상을 뚫지 않는다.
// 물리 엔진 충돌이 아니라 목표점을 옮기는 방식이라 손이 책상 아래로 내려가도 팔은 책상 위에 멈춰 있다.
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
const DESK_CLEARANCE = 0.001; // 팔, 그리퍼, 잡은 물체의 가장 낮은 점이 책상 윗면에서 이만큼 위로만 가게 한다 (m). IK 오차 0.1 mm보다 넉넉하게 잡았다
const BODY_CLEARANCE = 0.02; // 말단이 로봇 몸 캡슐 표면에서 이만큼 떨어지게 한다 (m)
const MAX_PASSES = 4;        // 목표점 옮기기와 IK 풀기를 되풀이하는 최대 횟수. 보통 두 번이면 책상 위에 멈춘다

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
    desk: { type: 'selector' },    // 책상 엔티티. 팔과 그리퍼가 책상을 뚫지 않게 높이를 읽는다
    grasp: { type: 'selector' },   // 집기 엔티티. 잡은 물체도 책상을 뚫지 않게 본다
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
    this.carriedCorners = null;                            // 잡은 물체 꼭짓점 여덟 개의 말단 기준 좌표. 잡고 있지 않으면 null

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
    this.cornerPoint = new THREE.Vector3();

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
      // 풀고 나서 가장 낮은 점이 책상 윗면 아래면 모자란 높이만큼 목표점을 올려 다음 바퀴에 다시 푼다.
      // IK를 풀면 팔이 움직여 몸 캡슐 자리도 바뀌므로 책상을 안 뚫어도 바뀐 자리로 한 번은 더 한다
      for (let pass = 0; pass < MAX_PASSES; pass++) {
        this.keepTargetOutsideBody(this.target);
        this.target.y = Math.max(this.target.y, this.deskTop() + DESK_CLEARANCE);
        this.solve(this.target, this.targetRotation);
        const lift = this.deskTop() + DESK_CLEARANCE - this.lowestPoint();
        if (lift > 0) this.target.y += lift;
        else if (pass > 0) break;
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

    // 집기가 물체를 잡은 순간 물체 꼭짓점을 말단 기준 좌표로 바꿔 둔다. 잡은 물체는 말단과 함께 움직이므로
    // IK를 푼 뒤 지금 말단 행렬을 곱하면 물체가 놓일 자리를 알 수 있다(grasp의 follow와 같은 계산)
    this.onGraspStart = () => this.rememberCarriedCorners();
    this.onGraspEnd = () => { this.carriedCorners = null; };
    if (this.data.grasp) {
      this.data.grasp.addEventListener('grasp-start', this.onGraspStart);
      this.data.grasp.addEventListener('grasp-end', this.onGraspEnd);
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
    if (this.data.grasp) {
      this.data.grasp.removeEventListener('grasp-start', this.onGraspStart);
      this.data.grasp.removeEventListener('grasp-end', this.onGraspEnd);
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
    this.tcpMarker.userData.deskCollision = false; // 표시용이라 책상 충돌에서 뺀다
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

  // 책상 윗면의 장면 높이. 책상 엔티티가 바닥(y 0)에 서 있어서 desk의 height가 곧 윗면 높이다.
  deskTop() {
    const desk = this.data.desk;
    return desk && desk.components.desk ? desk.components.desk.data.height : 0;
  },

  // 손이 쉬는 동안 책상 충돌에 쓸 메시의 볼록 껍질 정점을 한 프레임에 메시 하나씩 미리 구해 둔다.
  // 처음 쥘 때 한꺼번에 구하면 PC에서도 0.2초쯤 멈칫해서 나눠서 한다
  tick() {
    if (this.draggingHand || !this.joints) return;
    let pending = null;
    this.joints[1].traverse((node) => {
      if (!pending && this.isDeskCollider(node) && !node.userData.deskPoints) pending = node;
    });
    if (pending) this.deskPoints(pending);
  },

  // 책상 충돌에 쓰는 메시인지. joint2 아래 메시(위팔, 아래팔, 손목, 그리퍼와 손가락)를 쓴다. 받침 기둥은 원래 책상 위에 붙어 있어서 뺀다.
  // userData.deskCollision이 false인 메시(말단 표시 공, 집기 범위 상자)는 표시용이라 뺀다
  isDeskCollider(node) {
    return node.isMesh && node.userData.deskCollision !== false;
  },

  // 메시 정점 중 볼록 껍질 꼭짓점만 메시 기준 좌표로 돌려준다. 메시가 어떻게 돌아도 가장 낮은 점은 볼록 껍질 꼭짓점이라서
  // 이것만 봐도 결과가 같다. 정점 약 53000개가 8600개로 준다. 한 번 구하면 userData.deskPoints에 둔다
  deskPoints(node) {
    if (!node.userData.deskPoints) {
      const positions = node.geometry.attributes.position;
      const points = [];
      for (let i = 0; i < positions.count; i++) points.push(new THREE.Vector3().fromBufferAttribute(positions, i));
      const hullPoints = new Set();
      try {
        const hull = new ConvexHull().setFromPoints(points);
        for (const face of hull.faces) {
          let edge = face.edge;
          do {
            hullPoints.add(edge.head().point);
            edge = edge.next;
          } while (edge !== face.edge);
        }
      } catch (error) {
        hullPoints.clear(); // 정점이 한 평면에 있으면 껍질을 못 만든다. 그때는 아래에서 정점을 모두 쓴다
      }
      node.userData.deskPoints = hullPoints.size > 0 ? [...hullPoints] : points;
    }
    return node.userData.deskPoints;
  },

  // 팔과 그리퍼, 잡은 물체에서 가장 낮은 점의 장면 높이.
  // 높이만 필요해서 점에 장면 행렬의 둘째 행만 곱한다. three.js 행렬은 세로줄 순서로 저장해서 둘째 행이 1, 5, 9, 13번 칸이다
  lowestPoint() {
    this.joints[0].updateMatrixWorld(true); // 그리퍼 손가락이 이번 프레임에 움직였어도 최신 자리로 본다
    let lowest = Infinity;
    this.joints[1].traverse((node) => {
      if (!this.isDeskCollider(node)) return;
      const m = node.matrixWorld.elements;
      for (const point of this.deskPoints(node)) {
        const y = m[1] * point.x + m[5] * point.y + m[9] * point.z + m[13];
        if (y < lowest) lowest = y;
      }
    });
    if (this.carriedCorners) {
      this.tcp.updateWorldMatrix(true, false);
      for (const corner of this.carriedCorners) {
        const y = this.cornerPoint.copy(corner).applyMatrix4(this.tcp.matrixWorld).y;
        if (y < lowest) lowest = y;
      }
    }
    return lowest;
  },

  // 잡은 물체 꼭짓점 여덟 개를 말단 기준 좌표로 바꿔 carriedCorners에 넣는다.
  // 꼭짓점은 물체 메시의 경계 상자에서 얻는다. 상자 물체라 경계 상자 꼭짓점이 곧 물체 꼭짓점이다
  rememberCarriedCorners() {
    const object = this.data.grasp.components.grasp.data.object;
    const mesh = object && object.getObject3D('mesh');
    if (!mesh || !this.tcp) return;
    mesh.geometry.computeBoundingBox();
    const box = mesh.geometry.boundingBox;
    mesh.updateWorldMatrix(true, false);
    this.tcp.updateWorldMatrix(true, false);
    const sceneToTcp = this.tcp.matrixWorld.clone().invert();
    this.carriedCorners = [];
    for (const x of [box.min.x, box.max.x]) {
      for (const y of [box.min.y, box.max.y]) {
        for (const z of [box.min.z, box.max.z]) {
          this.carriedCorners.push(new THREE.Vector3(x, y, z).applyMatrix4(mesh.matrixWorld).applyMatrix4(sceneToTcp));
        }
      }
    }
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
