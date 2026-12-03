import AFRAME from 'aframe';
import * as THREE from 'three';

// 그리퍼(AI, 계획서 v2.3 3주). 연구실 그리퍼 사양을 받기 전까지 쓰는 Robotiq 2F-85 그리퍼다.
// 모델은 tools/build_gripper_2f85.py가 PickNik ros2_robotiq_gripper의 메시와 관절 위치로 만든 assets/models/gripper-2f85.glb이고
// 기준점이 로봇 플랜지 면이다. UR 플랜지용 연결판(16.9 mm)이 모델에 들어 있다.
// 로봇 모델과 그리퍼 모델을 모두 불러오면 그리퍼를 joint6 플랜지 면에 붙이고
// 로봇 모델의 tcp 노드(말단)를 다 닫혔을 때 두 손가락 끝 패드 사이 가운데(그리퍼 모델의 gripper_tcp)로 옮긴다.
// 말단을 쓰는 IK, 드로잉, 기록, 복사본은 tcp 노드를 그대로 쓰므로 고치지 않는다.
// 손가락은 평행사변형 링크다. 너클과 안쪽 너클을 같은 각도로 돌리고 손가락 끝을 반대로 돌리면 패드가 평행하게 닫힌다.
// left 손가락은 +각도, right 손가락은 -각도로 닫힌다(ROS 모델의 mimic 부호).
// 엄지와 검지 핀치로 그리퍼를 여닫는다. mode가 toggle이면 핀치할 때마다 닫힘과 열림이 바뀌고
// hold면 핀치하는 동안만 닫힌다. toggle은 손 추적이 끊겨도 그리퍼가 열리지 않는다.
// 팔은 세 손가락을 쥐는 동안 손목을 따라가므로(hand-grip, robot-mvp) 팔을 움직이면서 그리퍼를 여닫을 수 있다.
// gripper-open, gripper-close 이벤트를 받아도 손가락을 움직이고 다 움직이면 gripper-opened, gripper-closed를 보낸다.
// 집기(grasp)가 물체를 집으면 gripper-close-to로 물체 폭을 알려 준다. 그러면 두 패드 사이가 그 폭이 될 때까지만 닫혀서
// 손가락이 물체를 뚫지 않는다.
// active가 false면(DRAW 모드, 펜 도구로 바꿈) 그리퍼를 열어 잡은 물체를 놓고 숨기며 핀치를 듣지 않는다.
// 다시 true가 되면 보이고 말단(tcp 노드)을 닫힌 두 패드 사이로 되돌린다.
const FLANGE_FACE = 0.1135;      // joint6 노드에서 플랜지 면까지 (m, 심포니 5 도면)
const CLOSED_ANGLE = 0.8;        // 다 닫혔을 때 너클 각도 (rad, ROS 모델 관절 범위 0~0.8)
const FULL_STROKE = 0.085;       // 다 열렸을 때 두 패드 사이 거리 (m, 2F-85 사양)
const GAP_STEPS = 80;            // 패드 사이 거리 표를 만들 때 0~0.8 rad를 나누는 칸 수(0.01 rad 간격)

AFRAME.registerComponent('gripper', {
  schema: {
    robot: { type: 'selector' },  // 로봇 엔티티. 이 모델의 joint6에 그리퍼를 붙인다
    left: { type: 'selector' },   // 왼손 엔티티. 이 손의 핀치로 그리퍼를 여닫는다
    right: { type: 'selector' },  // 오른손 엔티티
    mode: { default: 'toggle', oneOf: ['toggle', 'hold'] }, // toggle은 핀치마다 바뀜, hold는 핀치하는 동안만 닫힘
    speed: { default: 0.15 },     // 손가락 끝이 닫히는 속도 (m/s). 2F-85 사양 20~150 mm/s 중 가장 빠른 값
    active: { default: true },    // false면 숨기고 핀치를 듣지 않는다(DRAW 모드의 펜 도구)
  },

  init() {
    this.attached = false;
    this.angle = 0;         // 지금 너클 각도. 0이 다 열림
    this.targetAngle = 0;   // 움직이는 중이면 가려는 너클 각도
    this.fingerParts = [];  // 양쪽 손가락의 { sign, knuckle, innerKnuckle, fingerTip }
    this.gapTable = [];     // 너클 각도마다 두 패드 사이 거리 { angle, gap }. 붙일 때 모델에서 잰다

    this.onModelLoaded = () => this.attach();
    this.el.addEventListener('model-loaded', this.onModelLoaded);
    if (this.data.robot) this.data.robot.addEventListener('model-loaded', this.onModelLoaded);
    this.attach();

    this.onOpen = () => this.moveTo(0);
    this.onClose = () => this.moveTo(CLOSED_ANGLE);
    this.el.addEventListener('gripper-open', this.onOpen);
    this.el.addEventListener('gripper-close', this.onClose);
    this.onCloseTo = (evt) => this.closeTo(evt.detail.width);
    this.el.addEventListener('gripper-close-to', this.onCloseTo);

    // 엄지와 검지 핀치. toggle은 핀치를 시작할 때만 보고 hold는 시작에 닫고 끝에 연다
    this.onPinchStart = () => {
      if (!this.data.active) return;
      if (this.data.mode === 'hold') this.moveTo(CLOSED_ANGLE);
      else this.moveTo(this.targetAngle === 0 ? CLOSED_ANGLE : 0);
    };
    this.onPinchEnd = () => {
      if (!this.data.active) return;
      if (this.data.mode === 'hold') this.moveTo(0);
    };
    for (const handEl of [this.data.left, this.data.right]) {
      if (!handEl) continue;
      handEl.addEventListener('pinchstarted', this.onPinchStart);
      handEl.addEventListener('pinchended', this.onPinchEnd);
    }
  },

  remove() {
    this.el.removeEventListener('model-loaded', this.onModelLoaded);
    if (this.data.robot) this.data.robot.removeEventListener('model-loaded', this.onModelLoaded);
    this.el.removeEventListener('gripper-open', this.onOpen);
    this.el.removeEventListener('gripper-close', this.onClose);
    this.el.removeEventListener('gripper-close-to', this.onCloseTo);
    for (const handEl of [this.data.left, this.data.right]) {
      if (!handEl) continue;
      handEl.removeEventListener('pinchstarted', this.onPinchStart);
      handEl.removeEventListener('pinchended', this.onPinchEnd);
    }
  },

  // 두 모델이 다 있을 때 한 번만 붙인다. 모델이 도착하는 순서는 정해져 있지 않다.
  attach() {
    if (this.attached) return;
    const gripperModel = this.el.getObject3D('mesh');
    const robotModel = this.data.robot && this.data.robot.getObject3D('mesh');
    if (!gripperModel || !robotModel) return;

    const joint6 = robotModel.getObjectByName('joint6');
    const tcp = robotModel.getObjectByName('tcp');
    const gripperTcp = gripperModel.getObjectByName('gripper_tcp');

    // 그리퍼 모델을 이 엔티티에서 떼어 joint6 아래로 옮긴다. 그리퍼 모델도 x가 공구 방향이라 돌리지 않는다
    joint6.add(gripperModel);
    gripperModel.position.set(FLANGE_FACE, 0, 0);
    gripperModel.rotation.set(0, 0, 0);

    // 말단을 닫힌 두 패드 사이 가운데로 옮긴다. 펜에서 그리퍼로 돌아올 때도 쓰려고 값을 둔다
    this.gripperModel = gripperModel;
    this.tcp = tcp;
    this.tcpOffset = FLANGE_FACE + gripperTcp.position.x;
    tcp.position.set(this.tcpOffset, 0, 0);

    this.fingerParts = [['left', 1], ['right', -1]].map(([side, sign]) => ({
      sign,
      knuckle: gripperModel.getObjectByName(`${side}_knuckle`),
      innerKnuckle: gripperModel.getObjectByName(`${side}_inner_knuckle`),
      fingerTip: gripperModel.getObjectByName(`${side}_finger_tip`),
    }));
    // 거리 표를 재면서 손가락을 0~0.8 rad로 돌리므로 재기 전 각도를 두었다가 되돌린다.
    // 되돌리지 않으면 닫힌 채 시작하고, 화면 뒤 탭에서는 tick이 돌지 않아 그대로 닫혀 있었다(12/03 고침)
    const startAngle = this.angle;
    this.gapTable = this.measureGaps(gripperModel);
    this.attached = true;
    this.setAngle(startAngle);
    this.el.emit('gripper-attached', { tcpOffset: tcp.position.x });
    if (!this.data.active) this.applyActive();
  },

  update(oldData) {
    if (!this.attached) return;
    if (oldData.active !== undefined && oldData.active !== this.data.active) this.applyActive();
  },

  // active대로 그리퍼를 보이거나 숨긴다. 숨길 때는 열어서 잡은 물체를 놓는다(gripper-opening을 받은 집기가 놓음).
  // 숨긴 동안 움직이지 않게 손가락은 바로 다 연 자리에 둔다. 보일 때는 말단을 두 패드 사이로 되돌린다
  applyActive() {
    if (this.data.active) {
      this.gripperModel.visible = true;
      this.tcp.position.set(this.tcpOffset, 0, 0);
      return;
    }
    this.moveTo(0);
    this.setAngle(0);
    this.gripperModel.visible = false;
  },

  // 너클 각도마다 두 패드 사이 거리를 모델에서 재어 표로 만든다. 각도와 거리가 비례하지 않아서 표에서 찾는다.
  // 손가락 끝은 돌지 않고 옮겨지기만 하므로 두 손가락 끝 기준점이 가까워진 만큼 패드 사이도 줄어든다
  measureGaps(gripperModel) {
    const sceneToModel = new THREE.Matrix4();
    const tipPosition = new THREE.Vector3();
    // 그리퍼 모델 기준 손가락 끝 기준점의 z. 모델의 z가 손가락이 벌어지는 방향이다
    const tipZ = (fingerTip) => tipPosition.setFromMatrixPosition(fingerTip.matrixWorld).applyMatrix4(sceneToModel).z;
    const table = [];
    let openDistance = 0;
    for (let i = 0; i <= GAP_STEPS; i++) {
      const angle = (CLOSED_ANGLE * i) / GAP_STEPS;
      this.setAngle(angle);
      gripperModel.updateWorldMatrix(true, true);
      sceneToModel.copy(gripperModel.matrixWorld).invert();
      const distance = tipZ(this.fingerParts[0].fingerTip) - tipZ(this.fingerParts[1].fingerTip);
      if (i === 0) openDistance = distance;
      table.push({ angle, gap: FULL_STROKE - (openDistance - distance) });
    }
    return table;
  },

  // 두 패드 사이가 width(m)가 되는 너클 각도. 표에서 width를 사이에 둔 두 칸을 찾아 그 사이를 직선으로 잇는다
  angleForWidth(width) {
    const table = this.gapTable;
    if (width >= table[0].gap) return 0;
    for (let i = 1; i < table.length; i++) {
      if (table[i].gap <= width) {
        const ratio = (table[i - 1].gap - width) / (table[i - 1].gap - table[i].gap);
        return table[i - 1].angle + ratio * (table[i].angle - table[i - 1].angle);
      }
    }
    return CLOSED_ANGLE;
  },

  // 두 패드 사이가 width가 될 때까지만 닫는다. 이미 닫히는 중에 오므로 gripper-closing은 다시 보내지 않는다
  closeTo(width) {
    if (!this.attached) return;
    this.targetAngle = this.angleForWidth(width);
  },

  // 닫히기 시작하면 gripper-closing, 열리기 시작하면 gripper-opening을 보낸다(집기 판정이 받는다)
  moveTo(angle) {
    if (angle === this.targetAngle) return;
    this.targetAngle = angle;
    this.el.emit(angle === 0 ? 'gripper-opening' : 'gripper-closing');
  },

  // 매 프레임 너클 각도를 목표 쪽으로 옮긴다. 손가락 끝 속도가 speed가 되도록 각속도를 정한다(평균값).
  tick(time, timeDelta) {
    if (!this.attached || this.angle === this.targetAngle) return;
    const angleSpeed = (CLOSED_ANGLE * this.data.speed) / FULL_STROKE; // rad/s
    const step = angleSpeed * (timeDelta / 1000);
    const remaining = this.targetAngle - this.angle;
    if (Math.abs(remaining) <= step) {
      this.setAngle(this.targetAngle);
      this.el.emit(this.targetAngle === 0 ? 'gripper-opened' : 'gripper-closed');
    } else {
      this.setAngle(this.angle + Math.sign(remaining) * step);
    }
  },

  setAngle(angle) {
    this.angle = angle;
    for (const finger of this.fingerParts) {
      finger.knuckle.rotation.y = finger.sign * angle;
      finger.innerKnuckle.rotation.y = finger.sign * angle;
      finger.fingerTip.rotation.y = -finger.sign * angle;
    }
  },
});
