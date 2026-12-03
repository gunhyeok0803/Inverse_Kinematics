import AFRAME from 'aframe';
import * as THREE from 'three';

// 펜 도구(12/03 사용자 결정). DRAW 모드에서 그리퍼 대신 joint6 플랜지 면에 붙이는 가는 펜이다.
// 그리퍼를 단 채로 그리면 손가락 끝이 말단(닫힌 두 패드 사이)보다 먼저 책상에 닿아 말단이 책상 면까지 못 내려간다.
// 실제 로봇도 도구를 바꾸면 말단 위치를 도구 끝으로 다시 정하므로 펜을 켜면 로봇 모델의 tcp 노드(말단)를 펜 끝으로 옮긴다.
// 펜을 끄면 펜만 숨긴다. 말단은 그리퍼가 켜지면서 되돌린다(gripper의 active).
// 펜은 joint6의 x 방향(그리퍼와 같은 공구 방향)으로 뻗는다. 몸통은 원기둥, 끝은 원뿔이고 원뿔 꼭짓점이 말단이다.
// 펜 메시도 robot-mvp의 책상 충돌과 상자 충돌에 들어가서 펜 끝은 책상 윗면 1 mm 위까지 내려간다.
// 켜고 끌 때 로봇 엔티티에 tool-change 이벤트({ tool: 'pen' 또는 'gripper' })를 보낸다. robot-mvp가 끌기를 끝내고 말단 공을 숨기거나 보인다.
// 원리와 상관없는 도구 모양과 붙이기라 AI가 짰다.
const FLANGE_FACE = 0.1135; // joint6 노드에서 플랜지 면까지 (m, 심포니 5 도면). gripper.js와 같은 값이다

AFRAME.registerComponent('pen-tool', {
  schema: {
    robot: { type: 'selector' },      // 로봇 엔티티. 이 모델의 joint6에 펜을 붙인다
    active: { default: false },       // true면 펜을 보이고 말단을 펜 끝으로 옮긴다
    length: { default: 0.1 },         // 플랜지 면에서 펜 끝까지 (m)
    radius: { default: 0.008 },       // 펜 몸통 반지름 (m). 보드 마커 굵기
    tipLength: { default: 0.02 },     // 끝 원뿔 길이 (m)
    color: { default: '#2B2D42' },    // 몸통 색
    tipColor: { default: '#E0218A' }, // 끝 색. 그리는 선과 같은 자홍색
  },

  init() {
    this.pen = null; // joint6에 붙인 펜 묶음
    this.tcp = null;
    this.onModelLoaded = () => this.attach();
    if (this.data.robot) this.data.robot.addEventListener('model-loaded', this.onModelLoaded);
    this.attach();
  },

  remove() {
    if (this.data.robot) this.data.robot.removeEventListener('model-loaded', this.onModelLoaded);
    if (this.pen && this.pen.parent) this.pen.parent.remove(this.pen);
  },

  // 로봇 모델이 있으면 펜을 한 번만 만들어 joint6 플랜지 면에 붙인다
  attach() {
    if (this.pen) return;
    const robotModel = this.data.robot && this.data.robot.getObject3D('mesh');
    if (!robotModel) return;
    const joint6 = robotModel.getObjectByName('joint6');
    this.tcp = robotModel.getObjectByName('tcp');
    const { length, radius, tipLength, color, tipColor } = this.data;

    // three.js 원기둥과 원뿔은 y축으로 서 있어서 z축으로 -90도 돌려 x축(공구 방향)으로 눕힌다. 원뿔 꼭짓점은 +x를 본다
    const bodyLength = length - tipLength;
    const body = new THREE.Mesh(
      new THREE.CylinderGeometry(radius, radius, bodyLength, 24),
      new THREE.MeshStandardMaterial({ color, roughness: 0.5 })
    );
    body.rotation.z = -Math.PI / 2;
    body.position.x = bodyLength / 2;
    const tip = new THREE.Mesh(
      new THREE.ConeGeometry(radius, tipLength, 24),
      new THREE.MeshStandardMaterial({ color: tipColor, roughness: 0.5 })
    );
    tip.rotation.z = -Math.PI / 2;
    tip.position.x = bodyLength + tipLength / 2;

    this.pen = new THREE.Group();
    this.pen.name = 'pen_tool';
    this.pen.add(body, tip);
    this.pen.position.set(FLANGE_FACE, 0, 0);
    joint6.add(this.pen);
    this.apply(false);
  },

  update(oldData) {
    if (!this.pen) return;
    if (oldData.active !== undefined && oldData.active !== this.data.active) this.apply(true);
  },

  // active대로 펜을 보이거나 숨기고, 켜지면 말단을 펜 끝으로 옮긴다. announce면 로봇에 tool-change를 보낸다
  apply(announce) {
    const active = this.data.active;
    this.pen.visible = active;
    if (active) this.tcp.position.set(FLANGE_FACE + this.data.length, 0, 0);
    if (announce) this.data.robot.emit('tool-change', { tool: active ? 'pen' : 'gripper' });
  },
});
