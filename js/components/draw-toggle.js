import AFRAME from 'aframe';

// 같은 엔티티의 press-button이 보내는 button-press를 받을 때마다 DRAW 모드를 켜고 끈다.
// 집기를 할 때 말단이 움직일 때마다 선이 같이 그려져 헷갈려서 드로잉은 이 버튼으로 켰을 때만 한다(12/03 사용자 결정).
// DRAW 모드에서는 그리퍼 대신 펜 도구를 달고 책상의 목표 점과 말단 사이 거리(조작 오차)를 보인다(12/03 사용자 결정).
// 켤 때: 그리퍼를 열고 숨김(잡은 물체는 놓음), 집기 끔, 펜을 달아 말단을 펜 끝으로 옮김, 선 그리기와 목표 점 켬.
// 끌 때: 반대 순서로 펜을 떼고 그리퍼를 다시 달아 말단을 두 패드 사이로 되돌린다.
// 켜고 꺼진 상태는 버튼 글자와 색으로 보인다. 원리와 상관없는 틀이라 AI가 짰다.
const ON_COLOR = '#E0218A';  // 켜졌을 때 버튼 색. 선 색과 같은 자홍색
const OFF_COLOR = '#6C757D'; // 꺼졌을 때 버튼 색. DEBUG 버튼과 같은 회색

AFRAME.registerComponent('draw-toggle', {
  schema: {
    target: { type: 'selector' },  // tcp-draw가 붙은 엔티티
    gripper: { type: 'selector' }, // gripper가 붙은 엔티티. DRAW 모드에서 숨긴다
    pen: { type: 'selector' },     // pen-tool이 붙은 엔티티. DRAW 모드에서 단다
    grasp: { type: 'selector' },   // grasp가 붙은 엔티티. DRAW 모드에서 끈다
    targets: { type: 'selector' }, // target-points가 붙은 엔티티. DRAW 모드에서 켠다
  },

  init() {
    this.onPress = () => {
      const target = this.data.target;
      if (!target) return;
      this.setMode(!target.getAttribute('tcp-draw').enabled);
    };
    this.el.addEventListener('button-press', this.onPress);
    // 처음 상태를 버튼에 보인다
    const target = this.data.target;
    this.showState(Boolean(target && target.getAttribute('tcp-draw').enabled));
  },

  remove() {
    this.el.removeEventListener('button-press', this.onPress);
  },

  // DRAW 모드를 enabled대로 바꾼다. 말단 자리를 마지막에 정하는 쪽이 이기므로
  // 켤 때는 그리퍼를 먼저 숨기고 펜을 달고, 끌 때는 펜을 먼저 떼고 그리퍼를 단다
  setMode(enabled) {
    const { target, gripper, pen, grasp, targets } = this.data;
    if (enabled) {
      if (gripper) gripper.setAttribute('gripper', 'active', false);
      if (grasp) grasp.setAttribute('grasp', 'enabled', false);
      if (pen) pen.setAttribute('pen-tool', 'active', true);
    } else {
      if (pen) pen.setAttribute('pen-tool', 'active', false);
      if (grasp) grasp.setAttribute('grasp', 'enabled', true);
      if (gripper) gripper.setAttribute('gripper', 'active', true);
    }
    target.setAttribute('tcp-draw', 'enabled', enabled);
    if (targets) targets.setAttribute('target-points', 'active', enabled);
    this.showState(enabled);
  },

  // 드로잉이 켜졌는지 enabled를 버튼 글자와 색으로 보인다.
  showState(enabled) {
    this.el.setAttribute('press-button', { label: enabled ? 'DRAW ON' : 'DRAW OFF', color: enabled ? ON_COLOR : OFF_COLOR });
  },
});
