import AFRAME from 'aframe';
import { distance } from '../lib/vec.js';

// 로봇 말단을 끄는 동안 손과 말단 위치를 시간과 함께 기록한다.
// 4주에 손이 얼마나 떨리고 빠르게 움직이는지 재서 정밀 모드의 기준을 정할 때 이 기록을 쓴다.
// 위치는 robot-mvp가 보내는 drag-start, drag-move 이벤트로 받는다.
// detail.tcpPosition은 말단, detail.handPosition은 손 위치이고 둘 다 장면 좌표의 복사본이다.
// 손 위치는 그리퍼일 때 손목(쥐기), DRAW 모드(펜)일 때 핀치 점(엄지 끝과 검지 끝 가운데)이다.
// tcp-draw와 달리 가까운 점을 거르지 않고 오는 대로 모두 남긴다. 쥐거나 핀치하는 동안 매 프레임 한 행이다.
// DRAW 모드에서는 행마다 그 순간 목표 점(target-points)도 적는다. 그래서 손 떨림, 말단 경로, 목표까지 거리(조작 오차),
// 핀치를 놓는 순간 밀림을 CSV 하나로 본다(12/03 사용자 결정. 그 전에는 target-points가 따로 파일을 냈다).
// 그리퍼 모드에서는 행마다 그리퍼가 닫혀 있는지도 적는다. 1에서 0으로 바뀐 행이 핀치를 떼서 그리퍼를 연 순간이라
// 그 전후로 말단이 밀린 양(핀치가 정확도에 주는 영향)을 본다(12/03 사용자 결정).
// 가상 버튼을 누르면 지금까지의 기록 전부를 CSV 파일로 내려받고 기록을 비운다. 그래서 파일 하나에 시도 한 번의 기록만 들어간다.

AFRAME.registerComponent('drag-log', {
  schema: {
    robot: { type: 'selector' },  // 말단 이벤트를 보내는 로봇 엔티티(robot-mvp가 붙은 것)
    button: { type: 'selector' }, // 누르면 기록을 내려받는 가상 버튼 엔티티(press-button이 붙은 것)
    targets: { type: 'selector' }, // 목표 점 엔티티(target-points가 붙은 것). DRAW 모드에서 행마다 지금 목표 점을 읽는다
    gripper: { type: 'selector' }, // 그리퍼 엔티티(gripper가 붙은 것). 그리퍼 모드에서 행마다 닫혀 있는지 읽는다
  },

  init() {
    this.rows = [];      // 기록 행을 담는 배열. 행 하나가 { time, dragNumber, eventType, handPosition, tcpPosition, gripper, target } 모양의 객체 하나다
    this.dragNumber = 0; // 끌기 번호. 말단을 잡아서 놓을 때까지가 끌기 한 번이고 잡을 때마다 1씩 늘린다

    // 로봇과 버튼이 보내는 이벤트를 아래 함수로 넘긴다
    this.onDragStart = (evt) => this.dragStart(evt);
    this.onDragMove = (evt) => this.dragMove(evt);
    this.onPress = () => this.save();
    const { robot, button } = this.data;
    if (robot) {
      robot.addEventListener('drag-start', this.onDragStart);
      robot.addEventListener('drag-move', this.onDragMove);
    }
    if (button) button.addEventListener('button-press', this.onPress);
  },

  remove() {
    const { robot, button } = this.data;
    if (robot) {
      robot.removeEventListener('drag-start', this.onDragStart);
      robot.removeEventListener('drag-move', this.onDragMove);
    }
    if (button) button.removeEventListener('button-press', this.onPress);
  },

  // 말단을 잡은 순간.
  dragStart(evt) {
    // 1단계: 끌기 번호를 하나 늘림
    this.dragNumber++;

    // 2단계: 잡은 순간의 위치를 'start' 행으로 기록
    this.addRow('start', evt.detail);

  },

  // 말단을 끄는 동안 매 프레임.
  dragMove(evt) {
    // 1단계: 이번 프레임의 위치를 'move' 행으로 기록
    this.addRow('move', evt.detail);

  },

  // 기록 행 하나를 rows 끝에 더한다. eventType은 'start'이나 'move', detail은 이벤트의 detail이다.
  addRow(eventType, detail) {
    // 1단계: 지금 시각을 ms로 구함
    const time = performance.now();
    // 2단계: 시각, 끌기 번호, 종류, 손 위치, 말단 위치, 그리퍼 상태, 지금 목표 점을 객체 하나로 묶어 rows 끝에 넣음
    // (그리퍼 상태와 목표 점은 12/03 AI가 더함. gripperState는 DRAW 모드면 null, currentTarget은 DRAW 모드가 아니면 null을 준다)
    this.rows.push({ time, dragNumber: this.dragNumber, eventType, handPosition: detail.handPosition, tcpPosition: detail.tcpPosition,
      gripper: this.gripperState(), target: this.currentTarget() });

  },

  // 버튼을 눌렀을 때. 지금까지의 기록을 CSV 파일로 내려받는다.
  save() {
    // 1단계: 기록이 없으면 아무것도 하지 않음
    if (this.rows.length === 0) return;
    // 2단계: toCSV로 기록을 글자로 바꾸고 fileName으로 만든 이름과 함께 download에 넘김
    this.download(this.fileName(), this.toCSV());
    // 3단계: 버튼 글자를 저장한 행 수로 바꿔 VR 안에서도 저장된 것을 보이게 함
    const button = this.data.button;
    if (button) button.setAttribute('press-button', 'label', `SAVED ${this.rows.length} rows`);
    // 4단계: 다음 파일에 이번 기록이 다시 들어가지 않게 기록을 처음 상태로 되돌림
    this.rows = [];
    this.dragNumber = 0;  

  },

  // 아래 다섯 함수는 파일을 만드는 틀이라 AI가 짬.

  // 그리퍼가 닫혀 있으면 1, 열려 있으면 0. 그리퍼가 없거나 DRAW 모드라 숨겨져 있으면 null.
  // 손가락이 다 움직이기 전이라도 닫으라는 명령(targetAngle > 0)을 받았으면 1이다. hold 모드에서는 핀치하는 동안 1이다
  gripperState() {
    const gripper = this.data.gripper && this.data.gripper.components.gripper;
    if (!gripper || !gripper.data.active) return null;
    return gripper.targetAngle > 0 ? 1 : 0;
  },

  // target-points의 지금 목표 점 { number, position }. 목표 점이 없거나 DRAW 모드가 아니면 null
  currentTarget() {
    const targets = this.data.targets && this.data.targets.components['target-points'];
    return targets ? targets.currentTarget() : null;
  },

  // rows를 CSV 글자로 바꾼다. 첫 행은 열 이름이고 그다음부터 기록 행 하나가 파일의 한 줄이다.
  // 파일만 열어도 읽기 쉽게 열 이름은 짧게 하고, 시간은 끌기를 시작한 순간부터 센다.
  // 단위는 ms와 mm다. 0.0 없이 읽히고 1 mm 목표와 바로 비교된다. 장면 좌표는 m라서 1000을 곱해 쓴다.
  // drag             몇 번째 끌기인지
  // time             그 끌기를 잡은 순간부터 지난 시간. ms, 소수 첫째 자리(0.1 ms). 0인 행이 잡은 순간이다
  // hand_x ~ hand_z  손 위치. 장면 좌표 mm, 소수 둘째 자리(0.01 mm)
  // tcp_x ~ tcp_z    말단 위치. 단위는 손과 같다
  // gripper          그리퍼가 닫혀 있으면 1, 열려 있으면 0. DRAW 모드면 비운다. 1에서 0으로 바뀐 행이 그리퍼를 연 순간이다
  // target           그 순간 목표 점 번호(1부터). DRAW 모드가 아니면 비운다
  // target_x ~ z     목표 점 위치. 단위는 손과 같다
  // error            말단과 목표 점 사이 거리(조작 오차). 끌기 마지막 행이 핀치를 뗀 순간 값이다
  // 속도는 쓰지 않는다. 바로 앞 행과의 거리(mm) ÷ 시간 차이(ms)로 구하면 바로 m/s가 된다.
  toCSV() {
    // 0.005 mm보다 작은 값은 0으로 써서 -0.00이 나오지 않게 한다
    const toMillimeters = (meters) => (Math.abs(meters * 1000) < 0.005 ? 0 : meters * 1000).toFixed(2);
    const lines = ['drag,time,hand_x,hand_y,hand_z,tcp_x,tcp_y,tcp_z,gripper,target,target_x,target_y,target_z,error'];
    let dragStartTime = 0;  // 지금 끌기를 잡은 순간의 시각 (ms)
    let previousRow = null; // 바로 앞 행
    for (const row of this.rows) {
      // 잡은 순간이거나 끌기 번호가 바뀌면 새 끌기로 본다
      if (row.eventType === 'start' || !previousRow || previousRow.dragNumber !== row.dragNumber) {
        dragStartTime = row.time;
      }
      const hand = row.handPosition;
      const tcp = row.tcpPosition;
      const target = row.target;
      const targetColumns = target
        ? [target.number, toMillimeters(target.position.x), toMillimeters(target.position.y), toMillimeters(target.position.z),
          toMillimeters(distance(tcp, target.position))]
        : ['', '', '', '', ''];
      lines.push([row.dragNumber, (row.time - dragStartTime).toFixed(1),
        toMillimeters(hand.x), toMillimeters(hand.y), toMillimeters(hand.z),
        toMillimeters(tcp.x), toMillimeters(tcp.y), toMillimeters(tcp.z), row.gripper === null ? '' : row.gripper,
        ...targetColumns].join(','));
      previousRow = row;
    }
    return lines.join('\n');
  },

  // 지금 날짜와 시각으로 파일 이름을 만든다. 예: drag-log-20261124-153012.csv
  fileName() {
    const now = new Date();
    const twoDigits = (number) => String(number).padStart(2, '0');
    const day = `${now.getFullYear()}${twoDigits(now.getMonth() + 1)}${twoDigits(now.getDate())}`;
    const time = `${twoDigits(now.getHours())}${twoDigits(now.getMinutes())}${twoDigits(now.getSeconds())}`;
    return `drag-log-${day}-${time}.csv`;
  },

  // 글자 text를 filename이라는 파일로 내려받는다.
  // 글자를 파일 덩어리(Blob)로 만들고 그 주소를 가진 링크를 코드로 눌러 브라우저가 내려받게 한다.
  download(filename, text) {
    const blob = new Blob([text], { type: 'text/csv' });
    const url = URL.createObjectURL(blob);
    const link = document.createElement('a');
    link.href = url;
    link.download = filename;
    link.click();
    setTimeout(() => URL.revokeObjectURL(url), 1000); // 내려받기가 시작된 뒤 주소를 정리한다
  },
});
