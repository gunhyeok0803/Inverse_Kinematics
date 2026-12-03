import AFRAME from 'aframe';
import * as THREE from 'three';

// 놓은 물체가 떨어져 책상이나 바닥에 놓이게 하는 중력(12/03 사용자 요청). 물리 엔진 없이 이 물체 하나만 움직인다.
// 집기(grasp)가 잡은 동안은 말단이 물체를 옮기므로 쉬고 놓으면(grasp-end) 아래로 떨어지기 시작한다.
// 떨어지는 속도는 매 프레임 g × 시간만큼 커진다. 가장 낮은 꼭짓점이 받침면에 닿으면 멈춘다.
// 받침면은 물체 중심 아래가 책상이면 책상 윗면, 아니면 바닥(y 0)이다.
// 기울어진 채 닿으면 가장 낮은 꼭짓점을 축으로 가장 아래를 보는 면이 받침면에 붙을 때까지 넘어진다.
// 실제로 구르는 과정 대신 그 꼭짓점이 제자리에 있는 가장 짧은 회전으로 끝 자세를 맞춘다.
// 로봇 팔이나 그리퍼와는 부딪히지 않는다. 받침면에 놓이면 gravity-rest 이벤트로 놓인 위치를 알린다.
// 물체가 장면 바로 아래에 있어서 위치와 방향이 곧 장면 기준이다. 원리와 상관없는 환경이라 AI가 짰다.
const MAX_STEP_TIME = 0.05; // 한 프레임에 쓰는 시간의 최대값 (s). 탭을 돌아왔을 때 한 번에 멀리 떨어지지 않게 한다
const TIP_TIME = 0.15;      // 넘어지는 데 걸리는 시간 (s)
const DOWN = new THREE.Vector3(0, -1, 0);

AFRAME.registerComponent('gravity', {
  schema: {
    desk: { type: 'selector' },  // 책상 엔티티. 윗면 높이와 크기를 읽는다
    grasp: { type: 'selector' }, // 집기 엔티티. 이 물체를 잡고 놓는 순간을 받는다
    g: { default: 9.81 },        // 중력 가속도 (m/s²)
  },

  init() {
    this.state = 'falling'; // rest 놓여 있음, held 잡힘, falling 떨어지는 중, tipping 넘어지는 중. 처음 자리가 떠 있어도 내려앉게 falling으로 시작한다
    this.speed = 0;         // 떨어지는 속도 (m/s)
    this.tip = null;        // 넘어지기 { pivot, support, startPosition, startQuaternion, turn, elapsed }

    // 계산용 그릇
    this.corner = new THREE.Vector3();
    this.lowestCorner = new THREE.Vector3();
    this.deskPoint = new THREE.Vector3();
    this.faceNormal = new THREE.Vector3();
    this.partTurn = new THREE.Quaternion();

    this.onGraspStart = () => {
      if (!this.isMine()) return;
      this.state = 'held';
      this.tip = null;
    };
    this.onGraspEnd = () => {
      if (!this.isMine()) return;
      this.state = 'falling';
      this.speed = 0;
    };
    if (this.data.grasp) {
      this.data.grasp.addEventListener('grasp-start', this.onGraspStart);
      this.data.grasp.addEventListener('grasp-end', this.onGraspEnd);
    }
  },

  remove() {
    if (this.data.grasp) {
      this.data.grasp.removeEventListener('grasp-start', this.onGraspStart);
      this.data.grasp.removeEventListener('grasp-end', this.onGraspEnd);
    }
  },

  // 집기가 잡고 놓는 물체가 이 엔티티인지
  isMine() {
    const grasp = this.data.grasp && this.data.grasp.components.grasp;
    return Boolean(grasp && grasp.data.object === this.el);
  },

  tick(time, timeDelta) {
    if (this.state !== 'falling' && this.state !== 'tipping') return;
    if (!this.el.getObject3D('mesh')) return;
    const dt = Math.min(timeDelta / 1000, MAX_STEP_TIME);
    if (this.state === 'falling') this.fall(dt);
    else this.tipOver(dt);
  },

  // 한 프레임 떨어진다. 이번 프레임에 받침면을 지나치면 받침면에 딱 붙이고 넘어지기를 시작한다
  fall(dt) {
    const object3D = this.el.object3D;
    this.speed += this.data.g * dt;
    const drop = this.speed * dt;
    const lowest = this.findLowestCorner(this.lowestCorner);
    const support = this.supportHeight();
    if (lowest - drop > support) {
      object3D.position.y -= drop;
      return;
    }
    const landing = lowest - support;
    object3D.position.y -= landing;
    this.lowestCorner.y -= landing;
    this.speed = 0;
    this.startTip(this.lowestCorner, support);
  },

  // 닿은 꼭짓점 pivot을 축으로 가장 아래를 보는 면이 아래를 보게 돌리는 가장 짧은 회전을 정한다. 거의 반듯하면 바로 멈춘다
  startTip(pivot, support) {
    const object3D = this.el.object3D;
    const mesh = this.el.getObject3D('mesh');
    mesh.updateWorldMatrix(true, false);
    // 면 법선은 물체 축 세 개(장면 기준)와 그 반대 방향이다. y가 가장 작은 쪽이 가장 아래를 보는 면이다
    let downNormal = null;
    for (let axis = 0; axis < 3; axis++) {
      for (const sign of [1, -1]) {
        const normal = new THREE.Vector3().setFromMatrixColumn(mesh.matrixWorld, axis).normalize().multiplyScalar(sign);
        if (!downNormal || normal.y < downNormal.y) downNormal = normal;
      }
    }
    const turn = new THREE.Quaternion().setFromUnitVectors(downNormal, DOWN);
    if (2 * Math.acos(Math.min(1, Math.abs(turn.w))) < THREE.MathUtils.degToRad(0.05)) {
      this.rest();
      return;
    }
    this.tip = {
      pivot: pivot.clone(),
      support,
      startPosition: object3D.position.clone(),
      startQuaternion: object3D.quaternion.clone(),
      turn,
      elapsed: 0,
    };
    this.state = 'tipping';
  },

  // 한 프레임 넘어진다. 회전의 몇 %를 했는지를 시간의 제곱으로 정해 넘어질수록 빨라지게 한다.
  // 새 자리 = pivot + 회전 × (처음 자리 − pivot), 새 방향 = 회전 × 처음 방향
  tipOver(dt) {
    const tip = this.tip;
    const object3D = this.el.object3D;
    tip.elapsed += dt;
    const fraction = Math.min(1, tip.elapsed / TIP_TIME);
    this.partTurn.identity().slerp(tip.turn, fraction * fraction);
    object3D.quaternion.copy(this.partTurn).multiply(tip.startQuaternion);
    object3D.position.copy(tip.startPosition).sub(tip.pivot).applyQuaternion(this.partTurn).add(tip.pivot);
    if (fraction < 1) return;
    // 계산 오차로 생긴 틈이나 겹침을 없애 밑면을 받침면에 딱 붙인다
    object3D.position.y -= this.findLowestCorner(this.lowestCorner) - tip.support;
    this.tip = null;
    this.rest();
  },

  rest() {
    this.state = 'rest';
    this.el.emit('gravity-rest', { position: this.el.object3D.position.clone() });
  },

  // 물체 메시 경계 상자 꼭짓점 여덟 개 중 가장 낮은 것을 out에 넣고 그 높이를 돌려준다
  findLowestCorner(out) {
    const mesh = this.el.getObject3D('mesh');
    if (!mesh.geometry.boundingBox) mesh.geometry.computeBoundingBox();
    const { min, max } = mesh.geometry.boundingBox;
    mesh.updateWorldMatrix(true, false);
    let lowest = Infinity;
    for (const x of [min.x, max.x]) {
      for (const y of [min.y, max.y]) {
        for (const z of [min.z, max.z]) {
          this.corner.set(x, y, z).applyMatrix4(mesh.matrixWorld);
          if (this.corner.y < lowest) {
            lowest = this.corner.y;
            out.copy(this.corner);
          }
        }
      }
    }
    return lowest;
  },

  // 물체 중심 바로 아래 받침면 높이. 중심이 책상 윗판 안이면 책상 윗면, 밖이면 바닥이다
  supportHeight() {
    const desk = this.data.desk;
    if (!desk || !desk.components.desk) return 0;
    const { width, depth, height } = desk.components.desk.data;
    desk.object3D.updateWorldMatrix(true, false);
    const local = desk.object3D.worldToLocal(this.deskPoint.copy(this.el.object3D.position));
    return Math.abs(local.x) <= width / 2 && Math.abs(local.z) <= depth / 2 ? height : 0;
  },
});
