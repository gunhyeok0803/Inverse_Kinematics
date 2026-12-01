// 집기 계산 (3주 12/01, 사용자가 작성).
import { invertMatrix, transformPoint } from './transform.js';
// 행렬은 transform.js처럼 행마다 배열 하나인 4x4 배열이고 점은 { x, y, z }다. 이름은 무엇In기준으로 짓는다.

// 장면 기준 점 pointInScene을 말단 기준 점으로 바꿔 { x, y, z }로 돌려준다.
// tcpInScene은 장면 기준 말단 행렬(말단 기준 좌표를 장면 좌표로 바꾸는 행렬)이다.
export function pointInTcp(tcpInScene, pointInScene) {
  // 1단계: 장면 좌표를 말단 기준 좌표로 바꾸는 행렬을 구함
  const sceneInTcp = invertMatrix(tcpInScene);

  // 2단계: 그 행렬로 점을 바꿔 돌려줌
  return transformPoint(sceneInTcp, pointInScene);
}

// 말단 기준 점 point가 범위 region 안에 있으면 true, 아니면 false를 돌려준다.
// region은 { x: { min, max }, y: { min, max }, z: { min, max } }이고 단위는 m다.
export function isInsideRegion(point, region) {
  // 1단계: x, y, z마다 min 이상이고 max 이하인지 확인해서 셋 다 맞으면 true
  return (
    point.x >= region.x.min &&
    point.x <= region.x.max &&
    point.y >= region.y.min &&
    point.y <= region.y.max &&
    point.z >= region.z.min &&
    point.z <= region.z.max
  );
}
