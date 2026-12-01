// three.js Matrix4와 transform.js의 행렬(행마다 배열 하나인 4x4 배열)을 주고받는 함수. 원리와 상관없는 틀이라 AI가 짰다.

// three.js Matrix4를 행마다 배열 하나인 4x4 배열로 바꾼다. Matrix4.elements는 열 순서로 들어 있어서 i행 j열은 elements[j * 4 + i]다.
export function rowsFromMatrix4(matrix4) {
  const elements = matrix4.elements;
  return [0, 1, 2, 3].map((i) => [0, 1, 2, 3].map((j) => elements[j * 4 + i]));
}
