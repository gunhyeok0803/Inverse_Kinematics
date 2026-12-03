import AFRAME from 'aframe';

// 같은 엔티티의 press-button이 보내는 button-press를 받을 때마다 target의 tcp-draw를 켜고 끈다.
// 집기를 할 때 말단이 움직일 때마다 선이 같이 그려져 헷갈려서 드로잉은 이 버튼으로 켰을 때만 한다(12/03 사용자 결정).
// 켜고 꺼진 상태는 버튼 글자와 색으로 보인다. 원리와 상관없는 틀이라 AI가 짰다.
const ON_COLOR = '#E0218A';  // 켜졌을 때 버튼 색. 선 색과 같은 자홍색
const OFF_COLOR = '#6C757D'; // 꺼졌을 때 버튼 색. DEBUG 버튼과 같은 회색

AFRAME.registerComponent('draw-toggle', {
  schema: {
    target: { type: 'selector' }, // tcp-draw가 붙은 엔티티
  },

  init() {
    this.onPress = () => {
      const target = this.data.target;
      if (!target) return;
      const enabled = !target.getAttribute('tcp-draw').enabled;
      target.setAttribute('tcp-draw', 'enabled', enabled);
      this.showState(enabled);
    };
    this.el.addEventListener('button-press', this.onPress);
    // 처음 상태를 버튼에 보인다
    const target = this.data.target;
    this.showState(Boolean(target && target.getAttribute('tcp-draw').enabled));
  },

  remove() {
    this.el.removeEventListener('button-press', this.onPress);
  },

  // 드로잉이 켜졌는지 enabled를 버튼 글자와 색으로 보인다.
  showState(enabled) {
    this.el.setAttribute('press-button', { label: enabled ? 'DRAW ON' : 'DRAW OFF', color: enabled ? ON_COLOR : OFF_COLOR });
  },
});
