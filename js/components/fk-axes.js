import AFRAME from 'aframe';
import * as THREE from 'three';
import { forwardKinematics, JOINTS } from '../lib/fk.js';
import { multiplyMatrices } from '../lib/transform.js';
import { rowsFromMatrix4 } from '../lib/matrix-rows.js';

// FK로 구한 말단 자리에 좌표축을 띄운다. 빨강 x, 초록 y, 파랑 z.
// 모델 말단의 좌표축(joint-axes, 0.08 m)과 원점과 방향이 겹치면 FK가 맞다. 둘을 구분하려고 더 길게 그린다.
// 관절 각도 읽기와 좌표축 놓기는 표시 도구라 AI가 짰고, 장면 기준 말단 행렬 계산(tcpInSceneFromFk)은 사용자가 짠다(3주 12/03).
AFRAME.registerComponent('fk-axes', {
  schema: {
    size: { default: 0.15 }, // 좌표축 길이 (m)
  },

  init() {
    this.base = null;   // 모델의 로봇 받침 노드
    this.joints = [];   // 모델의 joint1~joint6 노드

    // 좌표축은 장면에 바로 붙인다. 장면은 돌거나 옮겨지지 않아서 좌표축 행렬이 곧 장면 기준 행렬이다
    this.helper = new THREE.AxesHelper(this.data.size);
    this.helper.material.depthTest = false; // 로봇 몸체에 가려도 보이게 한다
    this.helper.renderOrder = 2;
    this.helper.visible = false; // 계산 결과가 나오기 전에는 숨긴다
    this.el.sceneEl.object3D.add(this.helper);

    this.onLoaded = () => this.findNodes();
    this.el.addEventListener('model-loaded', this.onLoaded);
    if (this.el.getObject3D('mesh')) this.findNodes();
  },

  remove() {
    this.el.removeEventListener('model-loaded', this.onLoaded);
    this.helper.parent.remove(this.helper);
    this.helper.dispose();
  },

  // 모델에서 받침과 관절 노드를 찾는다.
  findNodes() {
    const model = this.el.getObject3D('mesh');
    if (!model) return;
    this.base = model.getObjectByName('base');
    this.joints = JOINTS.map((joint) => model.getObjectByName(joint.name));
  },

  tick() {
    if (!this.base || this.joints.length === 0 || this.joints.includes(undefined)) return;

    // 모델의 지금 관절 각도를 도 단위로 읽는다. 축이 x인 관절은 rotation.x, y인 관절은 rotation.y가 그 관절 각도다
    const jointAngles = this.joints.map((node, i) => THREE.MathUtils.radToDeg(node.rotation[JOINTS[i].axis]));

    // FK로 받침 기준 말단 행렬을 구하고 모델에서 장면 기준 받침 행렬을 읽는다
    const tcpInBase = forwardKinematics(jointAngles);
    this.base.updateWorldMatrix(true, false);
    const baseInScene = rowsFromMatrix4(this.base.matrixWorld);

    // 장면 기준 말단 행렬을 구해 좌표축을 그 자리에 놓는다
    const tcpInScene = this.tcpInSceneFromFk(baseInScene, tcpInBase);
    if (!tcpInScene) return;
    const matrix4 = new THREE.Matrix4().set(...tcpInScene.flat()); // set은 행 순서로 16개 값을 받는다
    matrix4.decompose(this.helper.position, this.helper.quaternion, this.helper.scale);
    this.helper.visible = true;
  },

  // 장면 기준 받침 행렬 baseInScene과 받침 기준 말단 행렬 tcpInBase로 장면 기준 말단 행렬을 구해 돌려준다. (사용자가 작성)
  tcpInSceneFromFk(baseInScene, tcpInBase) {
    let tcpInScene = null;
    // 1단계: 두 행렬을 곱해 장면 기준 말단 행렬을 구해 tcpInScene에 넣음
    tcpInScene = multiplyMatrices(baseInScene, tcpInBase);
    // 2단계: 돌려줌
    return tcpInScene;
  },
});
