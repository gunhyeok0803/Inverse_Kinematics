// 관절 각도로 말단 위치와 방향을 계산하는 FK (3주 12/03, 계산은 사용자가 작성).
import { makeTransformX, makeTransformY, multiplyMatrices } from './transform.js';
// 행렬은 transform.js처럼 행마다 배열 하나인 4x4 배열이다. 길이 단위는 m, 각도 단위는 도다.

// 관절마다 도는 축과 부모 기준 위치. 12/03에 심포니 5 도면 모델에서 읽은 값이다.
// joint1의 부모는 로봇 받침(base)이고 나머지는 바로 앞 관절이다.
export const JOINTS = [
  { name: 'joint1', axis: 'y', position: { x: 0, y: 0.095, z: 0 } },
  { name: 'joint2', axis: 'x', position: { x: 0, y: 0.072, z: 0 } },
  { name: 'joint3', axis: 'x', position: { x: 0, y: 0.425, z: 0 } },
  { name: 'joint4', axis: 'x', position: { x: 0, y: 0.3923, z: 0 } },
  { name: 'joint5', axis: 'y', position: { x: 0.1202, y: 0, z: 0 } },
  { name: 'joint6', axis: 'x', position: { x: 0, y: 0.0996, z: 0 } },
];

// joint6 기준 말단 위치. 말단은 그리퍼 두 패드 사이 점이고 joint6에 대해 돌지 않고 위치만 있다.
export const TCP_IN_JOINT6 = { x: 0.27423, y: 0, z: 0 };

// 관절 각도 여섯 개 jointAngles(도, joint1부터 차례로 담은 배열)로
// 로봇 받침(base) 기준 말단 행렬 tcpInBase를 구해 돌려준다.
// 왼쪽 위 3x3이 말단 방향이고 마지막 열이 말단 위치다.
export function forwardKinematics(jointAngles) {
  // 1단계: 지금까지 곱한 행렬 tcpInBase를 단위 행렬로 시작함
  let tcpInBase = [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]];   
  // 2단계: joint1부터 joint6까지 관절 행렬을 만들어 차례로 곱함
  //        관절 행렬은 축이 x면 makeTransformX, y면 makeTransformY에 그 관절 각도와 부모 기준 위치를 넣어 만듦
  for (let i = 0; i < JOINTS.length; i++) {
    const joint = JOINTS[i];
    const angle = jointAngles[i];
    let jointInParent = null;
    if (joint.axis === 'x') {
      jointInParent = makeTransformX(angle, joint.position);
    } else if (joint.axis === 'y') {
      jointInParent = makeTransformY(angle, joint.position);
    }
    tcpInBase = multiplyMatrices(tcpInBase, jointInParent);
  }
  // 3단계: joint6 기준 말단 행렬을 마지막으로 곱해 돌려줌
  return multiplyMatrices(tcpInBase, makeTransformX(0, TCP_IN_JOINT6));   
}
