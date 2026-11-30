import AFRAME from 'aframe';
import * as THREE from 'three';
import { invertMatrix, multiplyMatrices } from '../lib/transform.js';

// 끌기를 시작한 순간 말단 기준으로 물체가 어디 있었는지 기억하고, 끄는 동안 말단을 따라 그 자리에 반투명 복사본을 띄운다.
// 물체를 집었을 때 물체가 가야 할 자리를 미리 보여 주는 표시다. 12/01 집기 컴포넌트가 같은 계산을 쓴다.
// 이 컴포넌트는 반투명 복사본 엔티티에 붙이고 엔티티는 장면 원점 바로 아래에 둔다. 원본 물체는 움직이지 않는다.
// 행렬은 transform.js처럼 행마다 배열 하나인 4x4 배열로 다룬다. three.js 행렬과 주고받는 부분은 AI가 짰다.
// 행렬 이름은 무엇In기준으로 짓는다. objectInTcp는 말단 기준으로 쓴 물체 행렬이고 tcpInScene은 장면 기준으로 쓴 말단 행렬이다.
// 곱할 때는 가운데 기준이 같아야 한다. tcpInScene × objectInTcp = objectInScene
AFRAME.registerComponent('ghost-copy', {
  schema: {
    robot: { type: 'selector' },  // 말단 이벤트를 보내는 로봇 엔티티(robot-mvp가 붙은 것)
    object: { type: 'selector' }, // 원본 물체 엔티티
  },

  init() {
    this.objectInTcp = null; // 끌기를 시작한 순간 말단 기준 물체 행렬
    this.el.object3D.visible = false; // 첫 끌기 전에는 숨긴다

    // 로봇이 보내는 이벤트를 아래 두 함수로 넘긴다
    this.onDragStart = (evt) => this.dragStart(evt);
    this.onDragMove = (evt) => this.dragMove(evt);
    const robot = this.data.robot;
    if (robot) {
      robot.addEventListener('drag-start', this.onDragStart);
      robot.addEventListener('drag-move', this.onDragMove);
    }
  },

  remove() {
    const robot = this.data.robot;
    if (!robot) return;
    robot.removeEventListener('drag-start', this.onDragStart);
    robot.removeEventListener('drag-move', this.onDragMove);
  },

  // 끌기를 시작한 순간. evt.detail.tcpMatrix는 그 순간 말단의 장면 행렬이다.
  dragStart(evt) {
    const tcpInScene = rowsFromMatrix4(evt.detail.tcpMatrix);    // 장면 기준 말단 행렬
    const objectInScene = rowsFromMatrix4(this.objectMatrix()); // 장면 기준 물체 행렬
    // 1단계: 장면 기준 물체 행렬을 말단 기준으로 바꿔 this.objectInTcp에 저장
    this.objectInTcp = multiplyMatrices(invertMatrix(tcpInScene), objectInScene);

    // 2단계: 복사본을 물체 자리에 보이게 함
    this.showAt(objectInScene);
  },

  // 끄는 동안 IK가 끝날 때마다. evt.detail.tcpMatrix는 말단이 실제로 간 장면 행렬이다.
  dragMove(evt) {
    if (!this.objectInTcp) return;
    const tcpInScene = rowsFromMatrix4(evt.detail.tcpMatrix); // 지금 장면 기준 말단 행렬
    let ghostInScene = null;                                  // 장면 기준 복사본 행렬
    // 1단계: 지금 장면 기준 말단 행렬과 저장한 말단 기준 물체 행렬로 장면 기준 복사본 행렬을 구해 ghostInScene에 넣음
    ghostInScene = multiplyMatrices(tcpInScene, this.objectInTcp);

    // 2단계: 복사본을 그 자리에 놓음
    if (ghostInScene) this.showAt(ghostInScene);
  },

  // 아래 두 함수는 three.js와 행렬을 주고받는 틀이라 AI가 짬.

  // 원본 물체의 장면 행렬(three.js Matrix4). 화면을 그리기 전이라도 최신 값을 쓰도록 먼저 갱신한다.
  objectMatrix() {
    const object3D = this.data.object.object3D;
    object3D.updateWorldMatrix(true, false);
    return object3D.matrixWorld;
  },

  // 행마다 배열 하나인 4x4 장면 행렬 rows대로 복사본의 위치, 방향, 크기를 정하고 보이게 한다.
  showAt(rows) {
    const matrix4 = new THREE.Matrix4().set(...rows.flat()); // set은 행 순서로 16개 값을 받는다
    const object3D = this.el.object3D;
    matrix4.decompose(object3D.position, object3D.quaternion, object3D.scale);
    object3D.visible = true;
  },
});

// three.js Matrix4를 행마다 배열 하나인 4x4 배열로 바꾼다. Matrix4.elements는 열 순서로 들어 있어서 i행 j열은 elements[j * 4 + i]다.
function rowsFromMatrix4(matrix4) {
  const elements = matrix4.elements;
  return [0, 1, 2, 3].map((i) => [0, 1, 2, 3].map((j) => elements[j * 4 + i]));
}
