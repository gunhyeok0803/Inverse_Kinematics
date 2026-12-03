import AFRAME from 'aframe';
import * as THREE from 'three';
import { ConvexHull } from 'three/addons/math/ConvexHull.js';
import { pushOutOfCapsule } from '../lib/capsule.js';
import { solveLinearSystem } from '../lib/linear-solve.js';

// 로봇 MVP. 세 손가락(중지, 약지, 새끼)을 쥐는 동안 말단(모델의 tcp 노드)이 손목을 따라오게 관절을 돌린다.
// 쥐기는 클러치이자 활성화 스위치다. 쥐는 동안 손목이 움직이고 돈 만큼 말단 목표를 옮기고 돌리며 손가락을 펴면 그 자리에 멈춘다.
// 그래서 손과 말단이 떨어져 있어도 조작하는 점은 늘 말단 한 점이다. 쥐기 판정은 손마다 붙은 hand-grip이 한다.
// 엄지와 검지 핀치는 그리퍼를 여닫는 데 쓴다(gripper). 12/01에 핀치 클러치에서 쥐기 클러치로 바꿨다.
// DRAW 모드(펜 도구)에서는 2주 방식대로 오른손 엄지와 검지 핀치가 클러치다(12/03 사용자 결정, 핀치 정확도 측정).
// 핀치하는 동안 핀치 점(엄지 끝과 검지 끝 가운데)이 움직인 만큼 말단을 옮기고 손목이 돈 만큼 돌린다. 이때 쥐기는 듣지 않는다.
// 어느 클러치를 쓸지는 pen-tool이 보내는 tool-change로 정한다(펜이면 핀치, 그리퍼면 쥐기).
// AI가 만든 기준 코드다. 5~6주에 직접 짤 CCD와 Jacobian IK를 이 결과와 비교한다.
// IK는 말단 위치와 방향을 함께 맞추는 감쇠 최소제곱(DLS)이고 joint1~joint6을 모두 돌린다(12/01, 그 전에는 위치만 맞추는 CCD).
// 손목 위치와 방향은 reference space 기준이다. #rig가 원점에 있어서 장면 좌표와 같다고 본다.
// IK에 넘기기 전에 목표점을 책상 위, 로봇 몸 밖으로 옮긴다. 그래서 말단이 책상이나 로봇 몸을 뚫고 지나가지 않는다.
// IK를 푼 뒤에는 위팔부터 그리퍼 손가락까지의 메시 정점과 잡은 물체 꼭짓점 중 가장 낮은 점을 찾는다(책상 충돌, 12/03).
// 그 점이 책상 윗면보다 낮으면 그만큼 목표점을 올려 다시 푼다. 그래서 그리퍼를 기울이거나 상자를 잡아도 책상을 뚫지 않는다.
// 물리 엔진 충돌이 아니라 목표점을 옮기는 방식이라 손이 책상 아래로 내려가도 팔은 책상 위에 멈춰 있다.
// 잡지 않은 상자도 같은 방식으로 막는다(상자 충돌, 12/03). 같은 정점 중 상자 안에 든 점이 있으면 상자 면 하나를 골라
// 그 면 밖으로 나갈 만큼 목표점을 옮겨 다시 푼다. 그래서 그리퍼가 상자 면에서 멈추고 조작자가 닿은 자리를 눈으로 맞출 수 있다.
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
const BOX_CLEARANCE = 0.001; // 팔과 그리퍼가 잡지 않은 상자 면에서 이만큼 밖에 있게 한다 (m). 책상과 같은 값이다
// 상자 면 여섯 개. axis는 상자 기준 축 번호(0 x, 1 y, 2 z)이고 sign은 면이 보는 쪽이다
const BOX_FACES = [
  { axis: 0, sign: 1 }, { axis: 0, sign: -1 },
  { axis: 1, sign: 1 }, { axis: 1, sign: -1 },
  { axis: 2, sign: 1 }, { axis: 2, sign: -1 },
];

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
    this.clutch = 'grip';                                  // 클러치. 'grip' 세 손가락 쥐기(그리퍼), 'pinch' 엄지와 검지 핀치(펜)
    this.dragStartTcp = new THREE.Vector3();               // 끌기를 시작한 순간 말단 위치
    this.dragStartHand = new THREE.Vector3();              // 끌기를 시작한 순간 손 위치(쥐기면 손목, 핀치면 핀치 점)
    this.dragStartTcpRotation = new THREE.Quaternion();    // 끌기를 시작한 순간 말단 방향
    this.dragStartWristInverse = new THREE.Quaternion();   // 끌기를 시작한 순간 손목 방향의 역회전
    this.target = new THREE.Vector3();                     // IK에 넘기는 말단 목표 위치
    this.targetRotation = new THREE.Quaternion();          // IK에 넘기는 말단 목표 방향
    this.carriedCorners = null;                            // 잡은 물체 꼭짓점 여덟 개의 말단 기준 좌표. 잡고 있지 않으면 null
    this.boxFace = null;                                   // 지금 밀어내는 상자 면 번호(BOX_FACES). 닿지 않으면 null
    this.boxGuard = false;                                 // 놓은 직후라 상자와 떨어질 때까지 상자 충돌을 쉬는지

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
    this.boxInverse = new THREE.Matrix4();
    this.boxBasis = new THREE.Matrix3();
    this.boxPushVector = new THREE.Vector3();
    this.faceNormal = new THREE.Vector3();
    this.slabStart = [0, 0, 0];
    this.slabEnd = [0, 0, 0];
    this.sphereNow = new THREE.Vector3();
    this.sphereBefore = new THREE.Vector3();
    this.currentMeshInBox = new Map();   // 메시마다 이번 바퀴 자세의 상자 기준 행렬
    this.previousMeshInBox = new Map();  // 메시마다 지난 프레임 마지막 자세의 상자 기준 행렬
    this.previousPoseValid = false;      // previousMeshInBox를 쓸 수 있는지(끌기 첫 프레임, 잡는 동안에는 못 씀)

    this.onLoaded = () => this.setupModel();
    this.el.addEventListener('model-loaded', this.onLoaded);
    if (this.el.getObject3D('mesh')) this.setupModel();

    // 쥐기(hand-grip). detail.position은 손목 위치, detail.rotation은 손목 방향이다. 그리퍼를 달았을 때만 듣는다
    this.onGripStart = (evt) => {
      if (this.clutch === 'grip') this.startDrag(evt.currentTarget, evt.detail.position, evt.detail.rotation);
    };
    this.onGripMove = (evt) => {
      if (this.clutch === 'grip' && evt.currentTarget === this.draggingHand) this.moveDrag(evt.detail.position, evt.detail.rotation);
    };
    this.onGripEnd = (evt) => {
      if (this.clutch === 'grip' && evt.currentTarget === this.draggingHand) this.endDrag(false);
    };
    // 핀치(A-Frame hand-tracking-controls). detail.position은 핀치 점, detail.wristRotation은 손목 방향이다. 펜을 달았을 때만 듣는다.
    // 엄지와 검지 끝이 1.5 cm보다 가까워지면 시작하고 2 cm보다 멀어지면 끝난다. 그 사이에 손가락이 벌어지며 핀치 점이 움직인 것도
    // pinchmoved로 와서 말단이 따라간다. 이것이 놓는 순간 생기는 밀림이고 drag-log에 그대로 남는다
    this.onPinchStart = (evt) => {
      if (this.clutch === 'pinch') this.startDrag(evt.currentTarget, evt.detail.position, evt.detail.wristRotation);
    };
    this.onPinchMove = (evt) => {
      if (this.clutch === 'pinch' && evt.currentTarget === this.draggingHand) this.moveDrag(evt.detail.position, evt.detail.wristRotation);
    };
    this.onPinchEnd = (evt) => {
      if (this.clutch === 'pinch' && evt.currentTarget === this.draggingHand) this.endDrag(false);
    };
    // 도구를 바꾼 순간(pen-tool이 보냄). 말단이 새 도구 끝으로 옮겨져 끌기를 시작한 순간의 말단 위치가 맞지 않게 되므로
    // 끄는 중이면 끌기를 끝낸다. 다시 쥐거나 핀치하면 새 말단에서 시작한다. 펜이면 핀치, 그리퍼면 쥐기를 클러치로 쓴다.
    // 펜일 때는 펜 끝이 말단을 보여 주므로 말단 공을 숨긴다
    this.onToolChange = (evt) => {
      if (this.draggingHand) this.endDrag(true);
      this.clutch = evt.detail.tool === 'pen' ? 'pinch' : 'grip';
      if (this.tcpMarker) this.tcpMarker.visible = evt.detail.tool !== 'pen';
    };
    this.el.addEventListener('tool-change', this.onToolChange);
    for (const handEl of [this.data.left, this.data.right]) {
      if (!handEl) continue;
      handEl.addEventListener('gripstarted', this.onGripStart);
      handEl.addEventListener('gripmoved', this.onGripMove);
      handEl.addEventListener('gripended', this.onGripEnd);
    }
    // 핀치 클러치는 오른손만 쓴다. 왼손은 조작대 버튼을 누른다
    if (this.data.right) {
      this.data.right.addEventListener('pinchstarted', this.onPinchStart);
      this.data.right.addEventListener('pinchmoved', this.onPinchMove);
      this.data.right.addEventListener('pinchended', this.onPinchEnd);
    }

    // 집기가 물체를 잡은 순간 물체 꼭짓점을 말단 기준 좌표로 바꿔 둔다. 잡은 물체는 말단과 함께 움직이므로
    // IK를 푼 뒤 지금 말단 행렬을 곱하면 물체가 놓일 자리를 알 수 있다(grasp의 follow와 같은 계산)
    // 잡는 동안 상자 충돌은 끈다. 놓은 직후에는 패드가 상자 면에 붙어 있거나 조금 들어가 있어서
    // 바로 밀면 그리퍼가 튄다. 그래서 상자와 한 번 떨어질 때까지 상자 충돌을 쉰다(boxGuard)
    this.onGraspStart = () => {
      this.rememberCarriedCorners();
      this.boxFace = null;
    };
    this.onGraspEnd = () => {
      this.carriedCorners = null;
      this.boxGuard = true;
    };
    if (this.data.grasp) {
      this.data.grasp.addEventListener('grasp-start', this.onGraspStart);
      this.data.grasp.addEventListener('grasp-end', this.onGraspEnd);
    }
  },

  remove() {
    this.el.removeEventListener('model-loaded', this.onLoaded);
    this.el.removeEventListener('tool-change', this.onToolChange);
    for (const handEl of [this.data.left, this.data.right]) {
      if (!handEl) continue;
      handEl.removeEventListener('gripstarted', this.onGripStart);
      handEl.removeEventListener('gripmoved', this.onGripMove);
      handEl.removeEventListener('gripended', this.onGripEnd);
    }
    if (this.data.right) {
      this.data.right.removeEventListener('pinchstarted', this.onPinchStart);
      this.data.right.removeEventListener('pinchmoved', this.onPinchMove);
      this.data.right.removeEventListener('pinchended', this.onPinchEnd);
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

  // 끌기(쥐기나 핀치)를 시작한 순간. 손이 어디에 있든 상관없다. handPosition과 handRotation은 이벤트 detail의 것이라
  // A-Frame이 다음 프레임에 다시 쓸 수 있어서 복사해 둔다
  startDrag(handEl, handPosition, handRotation) {
    if (!this.tcp || this.draggingHand) return;
    this.draggingHand = handEl;
    this.tcp.getWorldPosition(this.dragStartTcp);
    this.tcp.getWorldQuaternion(this.dragStartTcpRotation);
    this.dragStartHand.copy(handPosition);
    this.dragStartWristInverse.copy(handRotation).invert();
    this.boxFace = null;
    this.previousPoseValid = false;
    this.setTcpMarkerLook(true);
    // 끌기를 시작한 순간의 말단 위치와 장면 행렬, 손 위치를 알린다. 받는 쪽이 저장해도 되도록 복사본을 보낸다
    this.el.emit('drag-start', { tcpPosition: this.dragStartTcp.clone(), tcpMatrix: this.tcpMatrix(), handPosition: this.dragStartHand.clone() });
  },

  // 끄는 동안 매 프레임.
  // 말단 목표 위치 = 끌기를 시작한 순간 말단 위치 + 그때부터 손(손목이나 핀치 점)이 움직인 양
  // 말단 목표 방향 = 끌기를 시작한 순간 말단 방향을 그때부터 손목이 장면 기준으로 돈 만큼 돌린 것
  moveDrag(handPosition, handRotation) {
    this.target.subVectors(handPosition, this.dragStartHand).add(this.dragStartTcp);
    this.wristTurn.multiplyQuaternions(handRotation, this.dragStartWristInverse);
    this.targetRotation.multiplyQuaternions(this.wristTurn, this.dragStartTcpRotation);
    // 목표점을 로봇 몸 밖, 책상 위로 옮긴 뒤 IK를 푼다.
    // 풀고 나서 가장 낮은 점이 책상 윗면 아래면 모자란 높이만큼 목표점을 올리고,
    // 잡지 않은 상자를 뚫었으면 상자 면 밖으로 나갈 만큼 목표점을 옮겨 다음 바퀴에 다시 푼다.
    // IK를 풀면 팔이 움직여 몸 캡슐 자리도 바뀌므로 아무것도 안 뚫어도 바뀐 자리로 한 번은 더 한다
    for (let pass = 0; pass < MAX_PASSES; pass++) {
      this.keepTargetOutsideBody(this.target);
      this.target.y = Math.max(this.target.y, this.deskTop() + DESK_CLEARANCE);
      this.solve(this.target, this.targetRotation);
      const lift = this.deskTop() + DESK_CLEARANCE - this.lowestPoint();
      const pushed = this.boxPush(pass === 0, this.boxPushVector);
      if (!pushed) this.boxPushVector.set(0, 0, 0);
      // 책상과 상자를 같은 자세에서 쟀으므로 위로 옮기는 양은 더하지 않고 큰 쪽만 쓴다.
      // 더하면 손가락이 상자 윗면에 얹혀 있고 다른 손가락이 책상 아래에 있을 때 두 배로 떠오른다
      if (lift > 0) this.boxPushVector.y = Math.max(this.boxPushVector.y, lift);
      if (lift > 0 || pushed) this.target.add(this.boxPushVector);
      else if (pass > 0) break;
    }
    // IK가 끝난 뒤 말단이 실제로 간 위치와 장면 행렬, 이번 프레임의 손 위치를 알린다.
    // 목표에 못 닿으면 말단은 목표와 다를 수 있다
    this.tcp.getWorldPosition(this.tcpPosition);
    // 마지막 바퀴의 boxPush가 적은 행렬이 곧 이번 프레임 마지막 자세다(그 뒤로는 IK를 풀지 않음). 다음 프레임의 지난 자리로 넘긴다
    if (this.boxPoseWritten) {
      [this.previousMeshInBox, this.currentMeshInBox] = [this.currentMeshInBox, this.previousMeshInBox];
      this.previousPoseValid = true;
    } else {
      this.previousPoseValid = false;
    }
    this.el.emit('drag-move', { tcpPosition: this.tcpPosition.clone(), tcpMatrix: this.tcpMatrix(), handPosition: handPosition.clone() });
  },

  // 끌기를 끝낸 순간. 손가락을 펴거나 손 추적이 끊기면 온다. 도구를 바꿔서 끝냈으면 cancelled가 true다.
  // target-points는 cancelled가 아닌 끝만 시도 한 번으로 본다
  endDrag(cancelled) {
    this.draggingHand = null;
    this.setTcpMarkerLook(false);
    this.el.emit('drag-end', { cancelled });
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
      if (!pending && this.isDeskCollider(node) && !node.userData.deskSphere) pending = node;
    });
    if (pending) this.deskSphere(pending); // 볼록 껍질 점과 경계 구를 함께 구한다
  },

  // 책상 충돌에 쓰는 메시인지. joint2 아래 메시(위팔, 아래팔, 손목, 그리퍼와 손가락)를 쓴다. 받침 기둥은 원래 책상 위에 붙어 있어서 뺀다.
  // userData.deskCollision이 false인 메시(말단 표시 공, 집기 범위 상자)는 표시용이라 뺀다.
  // 충돌을 잴 때는 traverseVisible로 보이는 메시만 돈다. DRAW 모드에서 숨긴 그리퍼는 빠지고 펜이 들어간다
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

  // deskPoints를 모두 감싸는 구(메시 기준 중심과 반지름). 책상이나 상자에서 먼 메시를 점마다 보지 않고 거르는 데 쓴다.
  // 중심은 점들의 경계 상자 가운데이고 반지름은 그 중심에서 가장 먼 점까지다. 한 번 구하면 userData.deskSphere에 둔다
  deskSphere(node) {
    if (!node.userData.deskSphere) {
      const points = this.deskPoints(node);
      const center = new THREE.Box3().setFromPoints(points).getCenter(new THREE.Vector3());
      let radius = 0;
      for (const point of points) radius = Math.max(radius, point.distanceTo(center));
      node.userData.deskSphere = { center, radius };
    }
    return node.userData.deskSphere;
  },

  // 팔과 그리퍼, 잡은 물체에서 가장 낮은 점의 장면 높이.
  // 높이만 필요해서 점에 장면 행렬의 둘째 행만 곱한다. three.js 행렬은 세로줄 순서로 저장해서 둘째 행이 1, 5, 9, 13번 칸이다
  lowestPoint() {
    this.joints[0].updateMatrixWorld(true); // 그리퍼 손가락이 이번 프레임에 움직였어도 최신 자리로 본다
    let lowest = Infinity;
    this.joints[1].traverseVisible((node) => {
      if (!this.isDeskCollider(node)) return;
      const m = node.matrixWorld.elements;
      // 경계 구 바닥이 지금까지 찾은 가장 낮은 점보다 높으면 이 메시에 더 낮은 점은 없다
      const sphere = this.deskSphere(node);
      const c = sphere.center;
      const centerY = m[1] * c.x + m[5] * c.y + m[9] * c.z + m[13];
      if (centerY - sphere.radius * node.matrixWorld.getMaxScaleOnAxis() >= lowest) return;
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

  // 팔과 그리퍼가 잡지 않은 상자를 뚫었으면 빠져나갈 장면 기준 이동을 out에 넣고 true를 돌려준다. 안 뚫었으면 false다.
  // 1 책상 충돌과 같은 정점을 상자 메시 기준 좌표로 바꿔 상자 안(경계 상자 + BOX_CLEARANCE)에 든 점을 찾는다.
  //   지금은 상자 밖이어도 지난 프레임 자리에서 지금 자리로 오며 상자를 지나간 점도 뚫은 점으로 본다.
  //   손이 상자 반대편까지 가면 그대로 푼 자세는 상자와 안 겹쳐서 이 검사가 없으면 그리퍼가 상자를 건너뛴다
  // 2 면마다 뚫은 점을 모두 그 면 밖으로 내보내는 거리(need)를 구한다
  // 3 밀어낼 면 하나를 골라 그 면 법선 방향으로 그 거리만큼 민다. 그리퍼 전체를 한 방향으로 밀어야 비틀리지 않는다
  // 면은 처음 닿은 프레임에 고르고 닿는 동안 기억한다. 손이 깊이 들어가도 반대편 면으로 바뀌어 상자를 건너뛰지 않게 한다.
  // 기억은 그 프레임의 첫 바퀴(손이 정한 목표 그대로 푼 자세)가 상자에 안 닿을 때 지운다. 밀어낸 뒤 바퀴에서 지우면 매 프레임 새로 고르게 된다
  boxPush(firstPass, out) {
    const grasp = this.data.grasp && this.data.grasp.components.grasp;
    const object = grasp && grasp.data.object;
    const boxMesh = object && object.getObject3D('mesh');
    this.boxPoseWritten = false;
    if (!boxMesh || this.carriedCorners) return false;

    if (!boxMesh.geometry.boundingBox) boxMesh.geometry.computeBoundingBox();
    const { min, max } = boxMesh.geometry.boundingBox;
    const low = [min.x - BOX_CLEARANCE, min.y - BOX_CLEARANCE, min.z - BOX_CLEARANCE];
    const high = [max.x + BOX_CLEARANCE, max.y + BOX_CLEARANCE, max.z + BOX_CLEARANCE];
    boxMesh.updateWorldMatrix(true, false);
    this.boxInverse.copy(boxMesh.matrixWorld).invert();
    this.joints[0].updateMatrixWorld(true);

    // 메시는 굳은 몸이라 점의 지난 자리는 메시마다 지난 프레임 상자 기준 행렬 하나로 구할 수 있다.
    // 이번 바퀴 행렬을 currentMeshInBox에 적고 프레임이 끝나면 previousMeshInBox로 넘긴다
    const previous = this.previousPoseValid ? this.previousMeshInBox : null;

    // need 순서는 BOX_FACES와 같다(+x, −x, +y, −y, +z, −z)
    const need = [0, 0, 0, 0, 0, 0];
    let inside = false;
    let firstEntryFace = -1;     // 지난 자리에서 오며 가장 먼저 상자에 들어간 점이 지난 면. 그리퍼가 처음 부딪힌 면이다
    let firstEntryTime = Infinity;
    this.joints[1].traverseVisible((node) => {
      if (!this.isDeskCollider(node)) return;
      // 메시 기준 점을 상자 기준으로 바로 바꾸는 행렬 = 상자 장면 행렬의 역행렬 × 메시 장면 행렬
      let meshInBox = this.currentMeshInBox.get(node);
      if (!meshInBox) {
        meshInBox = new THREE.Matrix4();
        this.currentMeshInBox.set(node, meshInBox);
      }
      meshInBox.multiplyMatrices(this.boxInverse, node.matrixWorld);
      const before = previous ? previous.get(node) : null;
      // 상자에서 먼 메시(위팔, 아래팔 등)는 경계 구로 먼저 걸러 점을 보지 않는다
      if (!this.sphereNearBox(node, meshInBox, before, low, high)) return;
      const m = meshInBox.elements;
      const b = before ? before.elements : null;
      for (const point of this.deskPoints(node)) {
        const x = m[0] * point.x + m[4] * point.y + m[8] * point.z + m[12];
        const y = m[1] * point.x + m[5] * point.y + m[9] * point.z + m[13];
        const z = m[2] * point.x + m[6] * point.y + m[10] * point.z + m[14];
        const isInside = x > low[0] && x < high[0] && y > low[1] && y < high[1] && z > low[2] && z < high[2];
        let entryFace = -1;
        if (b) {
          const px = b[0] * point.x + b[4] * point.y + b[8] * point.z + b[12];
          const py = b[1] * point.x + b[5] * point.y + b[9] * point.z + b[13];
          const pz = b[2] * point.x + b[6] * point.y + b[10] * point.z + b[14];
          entryFace = this.entryFace(px, py, pz, x, y, z, low, high);
        }
        if (!isInside && entryFace < 0) continue;
        inside = true;
        if (entryFace >= 0 && this.entryTime < firstEntryTime) {
          firstEntryTime = this.entryTime;
          firstEntryFace = entryFace;
        }
        if (high[0] - x > need[0]) need[0] = high[0] - x;
        if (x - low[0] > need[1]) need[1] = x - low[0];
        if (high[1] - y > need[2]) need[2] = high[1] - y;
        if (y - low[1] > need[3]) need[3] = y - low[1];
        if (high[2] - z > need[4]) need[4] = high[2] - z;
        if (z - low[2] > need[5]) need[5] = z - low[2];
      }
    });
    this.boxPoseWritten = true;

    if (!inside) {
      if (firstPass) this.boxFace = null;
      this.boxGuard = false;
      return false;
    }
    if (this.boxGuard) return false;
    if (this.boxFace === null) this.boxFace = this.chooseBoxFace(need, firstEntryFace, boxMesh.matrixWorld);
    if (this.boxFace === null) return false;

    // 상자 기준 이동(면 법선 × 거리)을 장면 기준으로 바꾼다. 위치는 빼고 상자 행렬의 회전과 크기 부분만 곱한다
    const face = BOX_FACES[this.boxFace];
    out.set(0, 0, 0).setComponent(face.axis, face.sign * need[this.boxFace]);
    out.applyMatrix3(this.boxBasis.setFromMatrix4(boxMesh.matrixWorld));
    return true;
  },

  // 메시의 경계 구가 상자(low~high) 가까이 있는지. 지금 자리 구와 지난 프레임 자리 구(before가 있으면)를 함께 감싸는
  // 축 정렬 상자가 상자와 겹치면 true다. 지난 자리까지 넣어야 한 프레임에 상자를 건너뛴 메시도 놓치지 않는다
  sphereNearBox(node, now, before, low, high) {
    const sphere = this.deskSphere(node);
    const radius = sphere.radius * now.getMaxScaleOnAxis();
    const center = this.sphereNow.copy(sphere.center).applyMatrix4(now);
    let minX = center.x - radius, maxX = center.x + radius;
    let minY = center.y - radius, maxY = center.y + radius;
    let minZ = center.z - radius, maxZ = center.z + radius;
    if (before) {
      const old = this.sphereBefore.copy(sphere.center).applyMatrix4(before);
      minX = Math.min(minX, old.x - radius); maxX = Math.max(maxX, old.x + radius);
      minY = Math.min(minY, old.y - radius); maxY = Math.max(maxY, old.y + radius);
      minZ = Math.min(minZ, old.z - radius); maxZ = Math.max(maxZ, old.z + radius);
    }
    return maxX > low[0] && minX < high[0] && maxY > low[1] && minY < high[1] && maxZ > low[2] && minZ < high[2];
  },

  // 점이 지난 프레임 자리 (px, py, pz)에서 지금 자리 (qx, qy, qz)로 곧게 오며 상자(low~high)에 들어갔으면
  // 들어간 면 번호(BOX_FACES)를 돌려주고 들어간 때(0~1)를 entryTime에 둔다. 안 들어갔으면 -1이다.
  // 지금 자리가 상자 밖이어도 지나가며 들어갔으면 면을 돌려준다(한 프레임에 상자를 건너뛴 점).
  // 지난 자리가 상자 안이면 -1이다(놓은 직후처럼 원래 들어가 있던 점).
  // 축마다 선분이 상자 두 면 사이에 있는 t 구간을 구해 세 구간이 겹치면 들어간 것이다(slab 방법).
  // 들어가는 t가 가장 늦은 축이 마지막으로 넘은 면이라 그 면으로 들어간 것이다
  entryFace(px, py, pz, qx, qy, qz, low, high) {
    // 두 끝이 같은 면 바깥쪽에 있으면 들어갈 수 없다. 거의 모든 점이 여기서 끝난다
    if ((px <= low[0] && qx <= low[0]) || (px >= high[0] && qx >= high[0])) return -1;
    if ((py <= low[1] && qy <= low[1]) || (py >= high[1] && qy >= high[1])) return -1;
    if ((pz <= low[2] && qz <= low[2]) || (pz >= high[2] && qz >= high[2])) return -1;
    if (px > low[0] && px < high[0] && py > low[1] && py < high[1] && pz > low[2] && pz < high[2]) return -1;
    const start = this.slabStart;
    const end = this.slabEnd;
    start[0] = px; start[1] = py; start[2] = pz;
    end[0] = qx; end[1] = qy; end[2] = qz;
    let enter = 0;
    let exit = 1;
    let face = -1;
    for (let axis = 0; axis < 3; axis++) {
      const delta = end[axis] - start[axis];
      // 이 축으로 거의 안 움직였으면 위 검사에서 두 끝이 상자 두 면 사이에 있으므로 구간을 줄이지 않는다
      if (Math.abs(delta) < 1e-12) continue;
      const tLow = (low[axis] - start[axis]) / delta;
      const tHigh = (high[axis] - start[axis]) / delta;
      // + 쪽으로 움직이면 − 면(low)으로 들어가고 − 쪽으로 움직이면 + 면(high)으로 들어간다
      const tIn = delta > 0 ? tLow : tHigh;
      const tOut = delta > 0 ? tHigh : tLow;
      if (tIn > enter) {
        enter = tIn;
        face = axis * 2 + (delta > 0 ? 1 : 0);
      }
      if (tOut < exit) exit = tOut;
      if (enter > exit) return -1;
    }
    this.entryTime = enter;
    return face;
  },

  // 처음 닿은 프레임에 밀어낼 상자 면 번호를 고른다. 고를 면이 없으면 null.
  // 지난 프레임에서 오며 가장 먼저 상자에 들어간 점의 면(firstEntryFace)이 있으면 그 면을 쓴다. 그리퍼가 처음 부딪힌 면이라
  // 한 프레임에 상자 반대편까지 가도 들어온 쪽으로 되민다.
  // 없으면(끌기 첫 프레임 등) 안에 든 점을 모두 내보내는 거리가 가장 짧은 면을 고른다.
  // 아래를 보는 면은 책상 쪽이라 어느 경우에도 고르지 않는다(그 면으로 밀면 책상 충돌과 싸워 떨린다)
  chooseBoxFace(need, firstEntryFace, boxMatrix) {
    const facesDown = (index) => {
      const face = BOX_FACES[index];
      return this.faceNormal.setFromMatrixColumn(boxMatrix, face.axis).normalize().multiplyScalar(face.sign).y < -0.5;
    };
    if (firstEntryFace >= 0 && !facesDown(firstEntryFace)) return firstEntryFace;
    let best = null;
    BOX_FACES.forEach((face, index) => {
      if (facesDown(index)) return;
      if (best === null || need[index] < need[best]) best = index;
    });
    return best;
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
