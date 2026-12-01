// 연립방정식 A x = b를 가우스 소거(부분 피벗)로 푼다.
// matrix는 행 배열의 배열(n × n), values는 길이 n 배열이고 둘 다 바꾸지 않는다. 답 x를 배열로 돌려준다.
// 11/30에 짠 invertMatrix(가우스-조던)와 같은 소거 방식이다. 역행렬을 만들지 않고 아래 삼각을 0으로 만든 뒤 뒤에서부터 x를 구한다.
export function solveLinearSystem(matrix, values) {
  const n = values.length;
  const rows = matrix.map((row, i) => [...row, values[i]]); // [A | b]

  for (let col = 0; col < n; col++) {
    // 피벗 고르기: 이 열에서 절댓값이 가장 큰 행을 위로 올린다
    let pivotRow = col;
    for (let r = col + 1; r < n; r++) {
      if (Math.abs(rows[r][col]) > Math.abs(rows[pivotRow][col])) pivotRow = r;
    }
    [rows[col], rows[pivotRow]] = [rows[pivotRow], rows[col]];
    const pivot = rows[col][col];
    if (Math.abs(pivot) < 1e-12) throw new Error('solveLinearSystem: 풀 수 없는 행렬');

    // 피벗 아래 칸을 0으로 만든다
    for (let r = col + 1; r < n; r++) {
      const factor = rows[r][col] / pivot;
      for (let c = col; c <= n; c++) rows[r][c] -= factor * rows[col][c];
    }
  }

  // 마지막 행부터 x를 구한다
  const answer = new Array(n).fill(0);
  for (let r = n - 1; r >= 0; r--) {
    let sum = rows[r][n];
    for (let c = r + 1; c < n; c++) sum -= rows[r][c] * answer[c];
    answer[r] = sum / rows[r][r];
  }
  return answer;
}
