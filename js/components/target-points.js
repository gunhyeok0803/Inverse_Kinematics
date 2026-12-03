import AFRAME from 'aframe';
import * as THREE from 'three';
import { distance } from '../lib/vec.js';

// 목표 점과 조작 오차(12/03 사용자 결정). DRAW 모드에서 책상 위에 목표 점을 표시하고 말단(펜 끝)과 지금 목표 사이 거리를 보인다.
// 계획서의 조작 오차 정의(표시한 목표 지점과 말단 사이 거리)를 그대로 쓴다. 손이 정한 IK 목표가 아니라 책상에 표시한 점이다.
// IK 목표와 말단 사이 거리에는 책상이나 상자에 막혀 생긴 차이가 들어가서 조작 오차에 섞지 않는다.
// 목표 점은 펜 끝이 닿는 높이(책상 윗면 + 1 mm, robot-mvp의 DESK_CLEARANCE)에 둔다. 펜 끝을 점에 대면 거리가 0이 된다.
// 지금 목표는 주황, 아직 안 한 점은 회색, 한 점은 초록이다. 말단에서 지금 목표까지 가는 선을 긋고 거리를 점 위에 mm로 띄운다.
// DRAW 모드에서는 오른손 핀치로 펜 끝을 끈다(robot-mvp). 핀치를 뗀 순간 펜 끝이 목표 가까이(ATTEMPT_RADIUS)면 다음 점으로 넘어간다.
// 이 컴포넌트는 따로 기록하지 않는다. drag-log가 끄는 동안 매 프레임 지금 목표 점(currentTarget)을 같은 행에 적어 CSV 하나로 남긴다(12/03 사용자 결정).
// SAVE 버튼을 누르면 처음 점으로 되돌린다. 거리 계산은 사용자가 짠 distance(js/lib/vec.js)를 쓰고 표시 틀은 AI가 짰다.
// 기본 글꼴에 한글이 없어서 화면 글자는 영어로 쓴다.
const TARGETS = [          // 목표 점의 장면 x, z (m). 로봇이 닿고 상자(0.116, -0.62)에서 떨어진 곳에 십자로 둔다
  [-0.10, -0.60],
  [-0.20, -0.50],
  [0.00, -0.50],
  [0.00, -0.70],
  [-0.20, -0.70],
];
const TOUCH_HEIGHT = 0.001; // 책상 윗면에서 목표 점까지 (m). robot-mvp의 DESK_CLEARANCE와 같아서 펜 끝이 닿는 높이다
const GOAL_DISTANCE = 0.001; // 이보다 가까우면 선과 글자를 초록으로 바꾼다 (m). 계획서 정밀 모드 목표 1 mm
const ATTEMPT_RADIUS = 0.01; // 핀치를 뗀 순간 펜 끝이 목표에서 이보다 가까우면 그 점을 한 번 한 것으로 본다 (m). 고리 바깥 반지름 9 mm보다 조금 넓다
const TEXT_INTERVAL = 100;   // 거리 글자를 바꾸는 간격 (ms). 글자 판은 다시 그리는 데 시간이 들어서 매 프레임 바꾸지 않는다
const COLORS = { current: '#FF8A3D', waiting: '#8D99AE', done: '#2BB673', near: '#2BB673' };

AFRAME.registerComponent('target-points', {
  schema: {
    robot: { type: 'selector' },  // 로봇 엔티티. 모델의 tcp 노드가 말단이다
    desk: { type: 'selector' },   // 책상 엔티티. 윗면 높이를 읽는다
    button: { type: 'selector' }, // 누르면 처음 점으로 되돌리는 버튼(SAVE)
    active: { default: false },   // DRAW 모드일 때 true. false면 모두 숨기고 끌기 끝을 보지 않는다
  },

  init() {
    this.current = 0;      // 지금 목표 점 번호(0부터)
    this.done = new Set(); // 이번 바퀴에 한 점 번호
    this.lastText = 0;     // 거리 글자를 마지막으로 바꾼 시각
    this.tcpPosition = new THREE.Vector3();

    // 장면에 바로 붙이는 묶음. 장면 좌표 그대로 쓴다
    this.group = new THREE.Group();
    this.el.sceneEl.object3D.add(this.group);
    this.targetPositions = [];
    this.markers = TARGETS.map(() => {
      // 점마다 고리 하나와 가운데 작은 점. 책상 위에 눕힌다
      const marker = new THREE.Group();
      const material = new THREE.MeshBasicMaterial({ color: COLORS.waiting, side: THREE.DoubleSide });
      const ring = new THREE.Mesh(new THREE.RingGeometry(0.006, 0.009, 32), material);
      const dot = new THREE.Mesh(new THREE.CircleGeometry(0.0015, 16), material);
      ring.rotation.x = -Math.PI / 2;
      dot.rotation.x = -Math.PI / 2;
      marker.add(ring, dot);
      marker.userData.material = material;
      this.group.add(marker);
      return marker;
    });

    // 말단에서 지금 목표까지 선. 로봇이나 책상에 가려도 보이게 깊이 검사를 끈다
    this.lineGeometry = new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3()]);
    this.line = new THREE.Line(this.lineGeometry, new THREE.LineBasicMaterial({ color: COLORS.current, depthTest: false }));
    this.line.renderOrder = 2;
    this.line.frustumCulled = false;
    this.group.add(this.line);

    // 지금 목표 위에 띄우는 거리 글자
    this.textEl = document.createElement('a-entity');
    this.textEl.setAttribute('text', { value: '', align: 'center', color: '#222222', width: 0.5 });
    this.el.sceneEl.appendChild(this.textEl);

    this.onDragEnd = (evt) => this.dragEnd(evt);
    this.onSave = () => this.reset();
    if (this.data.robot) this.data.robot.addEventListener('drag-end', this.onDragEnd);
    if (this.data.button) this.data.button.addEventListener('button-press', this.onSave);
  },

  remove() {
    if (this.data.robot) this.data.robot.removeEventListener('drag-end', this.onDragEnd);
    if (this.data.button) this.data.button.removeEventListener('button-press', this.onSave);
    this.group.parent.remove(this.group);
    this.textEl.remove();
  },

  update() {
    this.group.visible = this.data.active;
    this.textEl.setAttribute('visible', this.data.active);
    if (this.data.active) this.placeMarkers();
  },

  // 책상 윗면 높이를 읽어 목표 점 자리를 정하고 색을 칠한다. 책상 높이를 바꿔도 점이 윗면에 붙는다
  placeMarkers() {
    const desk = this.data.desk;
    const deskTop = desk && desk.components.desk ? desk.components.desk.data.height : 0;
    this.targetPositions = TARGETS.map(([x, z]) => new THREE.Vector3(x, deskTop + TOUCH_HEIGHT, z));
    this.markers.forEach((marker, index) => {
      marker.position.copy(this.targetPositions[index]);
      marker.position.y -= TOUCH_HEIGHT / 2; // 고리는 책상 윗면 바로 위에 눕혀 보이게 한다
    });
    this.paintMarkers();
    this.placeText();
  },

  // 지금 목표는 주황, 이번 바퀴에 한 점은 초록, 나머지는 회색
  paintMarkers() {
    this.markers.forEach((marker, index) => {
      const color = index === this.current ? COLORS.current : this.done.has(index) ? COLORS.done : COLORS.waiting;
      marker.userData.material.color.set(color);
    });
  },

  // 거리 글자를 지금 목표 6 cm 위에 두고 사용자(장면 원점) 쪽을 보게 돌린다.
  // 글자 판은 +z 쪽을 보고, y축으로 θ 돌리면 +z가 (sin θ, 0, cos θ)가 되므로 θ = atan2(사용자 쪽 x, 사용자 쪽 z)
  placeText() {
    const target = this.targetPositions[this.current];
    if (!target) return;
    // 글자 엔티티가 아직 준비 전일 수 있어서 object3D가 아니라 속성으로 정한다(rotation은 도 단위)
    this.textEl.setAttribute('position', { x: target.x, y: target.y + 0.06, z: target.z });
    this.textEl.setAttribute('rotation', { x: 0, y: THREE.MathUtils.radToDeg(Math.atan2(-target.x, -target.z)), z: 0 });
  },

  tcpNode() {
    const model = this.data.robot && this.data.robot.getObject3D('mesh');
    return model ? model.getObjectByName('tcp') : null;
  },

  tick(time) {
    if (!this.data.active) return;
    const tcp = this.tcpNode();
    const target = this.targetPositions[this.current];
    if (!tcp || !target) return;
    tcp.getWorldPosition(this.tcpPosition);
    const error = distance(this.tcpPosition, target);

    const positions = this.lineGeometry.attributes.position;
    positions.setXYZ(0, this.tcpPosition.x, this.tcpPosition.y, this.tcpPosition.z);
    positions.setXYZ(1, target.x, target.y, target.z);
    positions.needsUpdate = true;
    this.line.material.color.set(error < GOAL_DISTANCE ? COLORS.near : COLORS.current);

    if (time - this.lastText < TEXT_INTERVAL) return;
    this.lastText = time;
    this.textEl.setAttribute('text', {
      value: `T${this.current + 1}/${TARGETS.length}  ${(error * 1000).toFixed(1)} mm`,
      color: error < GOAL_DISTANCE ? COLORS.near : '#222222',
    });
  },

  // 끌기를 끝낸 순간(robot-mvp의 drag-end). DRAW 모드에서는 핀치를 뗀 순간이다.
  // 펜 끝이 지금 목표에서 ATTEMPT_RADIUS 안이면 이 점을 한 번 한 것으로 보고 다음 점으로 넘어간다.
  // 멀면 손 자리만 옮기려고 뗀 것으로 보고 그대로 둔다. 도구를 바꿔서 끝난 끌기(cancelled)는 보지 않는다
  dragEnd(evt) {
    if (!this.data.active || (evt.detail && evt.detail.cancelled)) return;
    const tcp = this.tcpNode();
    const target = this.targetPositions[this.current];
    if (!tcp || !target) return;
    tcp.getWorldPosition(this.tcpPosition);
    if (distance(this.tcpPosition, target) > ATTEMPT_RADIUS) return;
    this.done.add(this.current);
    this.current = (this.current + 1) % TARGETS.length;
    if (this.current === 0) this.done.clear(); // 한 바퀴를 다 돌면 모두 회색으로 되돌리고 처음 점부터 다시 한다
    this.paintMarkers();
    this.placeText();
  },

  // SAVE를 누른 순간. drag-log가 기록을 내려받고 비우므로 목표도 처음 점으로 되돌린다
  reset() {
    this.current = 0;
    this.done.clear();
    if (this.data.active) {
      this.paintMarkers();
      this.placeText();
    }
  },

  // 지금 목표 점 번호(1부터)와 장면 좌표. DRAW 모드가 아니면 null이다. drag-log가 기록 행마다 읽는다
  currentTarget() {
    const position = this.targetPositions[this.current];
    if (!this.data.active || !position) return null;
    return { number: this.current + 1, position: position.clone() };
  },
});
