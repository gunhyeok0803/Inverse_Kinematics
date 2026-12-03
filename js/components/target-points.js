import AFRAME from 'aframe';
import * as THREE from 'three';
import { distance } from '../lib/vec.js';

// 목표 점과 조작 오차(12/03 사용자 결정). DRAW 모드에서 책상 위에 목표 점을 표시하고 말단(펜 끝)과 지금 목표 사이 거리를 보인다.
// 계획서의 조작 오차 정의(표시한 목표 지점과 말단 사이 거리)를 그대로 쓴다. 손이 정한 IK 목표가 아니라 책상에 표시한 점이다.
// IK 목표와 말단 사이 거리에는 책상이나 상자에 막혀 생긴 차이가 들어가서 조작 오차에 섞지 않는다.
// 목표 점은 펜 끝이 닿는 높이(책상 윗면 + 1 mm, robot-mvp의 DESK_CLEARANCE)에 둔다. 펜 끝을 점에 대면 거리가 0이 된다.
// 지금 목표는 주황, 아직 안 한 점은 회색, 기록한 점은 초록이다. 말단에서 지금 목표까지 가는 선을 긋고 거리를 점 위에 mm로 띄운다.
// 오른손 엄지와 검지를 붙이면(핀치) 그 순간 거리를 기록하고 다음 점으로 넘어간다. 마지막 점 다음은 첫 점이고 시도 번호가 늘어난다.
// SAVE 버튼을 누르면 기록을 CSV로 내려받고 비운다. 거리 계산은 사용자가 짠 distance(js/lib/vec.js)를 쓰고 표시와 기록 틀은 AI가 짰다.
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
const TEXT_INTERVAL = 100;   // 거리 글자를 바꾸는 간격 (ms). 글자 판은 다시 그리는 데 시간이 들어서 매 프레임 바꾸지 않는다
const COLORS = { current: '#FF8A3D', waiting: '#8D99AE', done: '#2BB673', near: '#2BB673' };

AFRAME.registerComponent('target-points', {
  schema: {
    robot: { type: 'selector' },  // 로봇 엔티티. 모델의 tcp 노드가 말단이다
    desk: { type: 'selector' },   // 책상 엔티티. 윗면 높이를 읽는다
    hand: { type: 'selector' },   // 이 손의 핀치로 기록한다(오른손)
    button: { type: 'selector' }, // 누르면 기록을 내려받는 버튼(SAVE)
    active: { default: false },   // DRAW 모드일 때 true. false면 모두 숨기고 핀치를 듣지 않는다
  },

  init() {
    this.current = 0;      // 지금 목표 점 번호
    this.trial = 1;        // 시도 번호. 점을 한 바퀴 다 돌면 1 늘린다
    this.records = [];     // 기록 { trial, target, targetPosition, tcpPosition, time }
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

    this.onPinch = () => this.record();
    this.onSave = () => this.save();
    if (this.data.hand) this.data.hand.addEventListener('pinchstarted', this.onPinch);
    if (this.data.button) this.data.button.addEventListener('button-press', this.onSave);
  },

  remove() {
    if (this.data.hand) this.data.hand.removeEventListener('pinchstarted', this.onPinch);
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

  // 지금 목표는 주황, 이번 시도에서 기록한 점은 초록, 나머지는 회색
  paintMarkers() {
    const done = new Set(this.records.filter((row) => row.trial === this.trial).map((row) => row.target));
    this.markers.forEach((marker, index) => {
      const color = index === this.current ? COLORS.current : done.has(index) ? COLORS.done : COLORS.waiting;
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

  // 핀치한 순간. 지금 말단과 목표 점을 기록하고 다음 점으로 넘어간다
  record() {
    if (!this.data.active) return;
    const tcp = this.tcpNode();
    const target = this.targetPositions[this.current];
    if (!tcp || !target) return;
    tcp.getWorldPosition(this.tcpPosition);
    this.records.push({
      trial: this.trial,
      target: this.current,
      targetPosition: target.clone(),
      tcpPosition: this.tcpPosition.clone(),
      time: performance.now(),
    });
    this.current = (this.current + 1) % TARGETS.length;
    if (this.current === 0) this.trial++;
    this.paintMarkers();
    this.placeText();
  },

  // SAVE를 누른 순간. 기록이 있으면 CSV로 내려받고 처음 점, 첫 시도로 되돌린다
  save() {
    if (this.records.length === 0) return;
    this.download(this.fileName(), this.toCSV());
    this.records = [];
    this.current = 0;
    this.trial = 1;
    if (this.data.active) {
      this.paintMarkers();
      this.placeText();
    }
  },

  // 아래 세 함수는 파일을 만드는 틀이다(drag-log와 같은 방식).

  // 기록을 CSV 글자로 바꾼다. 단위는 mm이고 소수 둘째 자리까지 쓴다. 장면 좌표는 m라서 1000을 곱한다.
  // trial 시도 번호, target 목표 점 번호(1부터), target_x ~ target_z 목표 점, tcp_x ~ tcp_z 말단,
  // dx ~ dz 말단 − 목표, error 둘 사이 거리(조작 오차)
  toCSV() {
    // 0.005 mm보다 작은 값은 0으로 써서 -0.00이 나오지 않게 한다
    const mm = (meters) => (Math.abs(meters * 1000) < 0.005 ? 0 : meters * 1000).toFixed(2);
    const lines = ['trial,target,target_x,target_y,target_z,tcp_x,tcp_y,tcp_z,dx,dy,dz,error'];
    for (const row of this.records) {
      const t = row.targetPosition;
      const p = row.tcpPosition;
      lines.push([row.trial, row.target + 1, mm(t.x), mm(t.y), mm(t.z), mm(p.x), mm(p.y), mm(p.z),
        mm(p.x - t.x), mm(p.y - t.y), mm(p.z - t.z), mm(distance(p, t))].join(','));
    }
    return lines.join('\n');
  },

  // 지금 날짜와 시각으로 파일 이름을 만든다. 예: target-errors-20261203-153012.csv
  fileName() {
    const now = new Date();
    const twoDigits = (number) => String(number).padStart(2, '0');
    const day = `${now.getFullYear()}${twoDigits(now.getMonth() + 1)}${twoDigits(now.getDate())}`;
    const time = `${twoDigits(now.getHours())}${twoDigits(now.getMinutes())}${twoDigits(now.getSeconds())}`;
    return `target-errors-${day}-${time}.csv`;
  },

  // 글자 text를 filename이라는 파일로 내려받는다
  download(filename, text) {
    const blob = new Blob([text], { type: 'text/csv' });
    const url = URL.createObjectURL(blob);
    const link = document.createElement('a');
    link.href = url;
    link.download = filename;
    link.click();
    setTimeout(() => URL.revokeObjectURL(url), 1000);
  },
});
