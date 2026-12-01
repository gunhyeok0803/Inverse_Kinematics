// 손 관절 계산. 관절 위치는 hand-tracking-controls의 jointPoses에서 읽은 three.js Vector3다.

// 손가락이 얼마나 굽었는지 구한다. points는 손가락 뿌리(metacarpal)부터 끝(tip)까지 관절 위치 다섯 개다.
// 뿌리에서 끝까지 곧은 거리 ÷ 마디 길이의 합. 쭉 펴면 1에 가깝고 주먹을 쥘수록 작아진다.
// 길이끼리 나눈 값이라 손 크기와 상관없이 같은 기준으로 비교할 수 있다.
export function curlRatio(points) {
  let pathLength = 0;
  for (let i = 1; i < points.length; i++) {
    pathLength += points[i].distanceTo(points[i - 1]);
  }
  if (pathLength === 0) return 1;
  return points[0].distanceTo(points[points.length - 1]) / pathLength;
}
