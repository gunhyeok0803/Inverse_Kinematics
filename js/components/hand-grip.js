import AFRAME from 'aframe';
import * as THREE from 'three';
import { curlRatio } from '../lib/hand.js';

// 세 손가락 쥐기(AI). 중지, 약지, 새끼를 모두 굽히면 쥐기 시작, 하나라도 펴면 쥐기 끝으로 본다.
// 쥐는 동안만 로봇 말단이 손목을 따라간다(robot-mvp). 실제 로봇 교시의 활성화 스위치처럼 놓으면 바로 멈춘다.
// 엄지와 검지는 비워 두어 그리퍼 핀치에 쓴다. Quest 컨트롤러의 옆 버튼(쥐는 동안 이동)과 앞 트리거(그리퍼)를 맨손으로 옮긴 것이다.
// 핀치가 1.5 cm에서 붙고 2 cm에서 떨어지는 것처럼 쥐는 기준과 펴는 기준을 다르게 둔다.
// 관절 위치는 hand-tracking-controls가 매 프레임 채우는 jointPoses에서 읽는다(A-Frame 1.8.0 내부 값).
// 손 추적이 끊기면 쥐기를 끝내서 로봇이 그 자리에 멈추게 한다.
// 이벤트는 이 손 엔티티에서 보낸다. gripstarted, gripmoved(쥐는 동안 매 프레임), gripended.
// gripstarted와 gripmoved의 detail은 손목 위치(position)와 방향(rotation)의 복사본이다.
const WRIST = 0; // XRHand 관절 번호: 손목
const FINGERS = [
  { name: 'middle', firstJoint: 10 }, // XRHand 관절 번호: 중지 뿌리(metacarpal) 10부터 끝(tip) 14까지
  { name: 'ring', firstJoint: 15 },   // 약지 15~19
  { name: 'pinky', firstJoint: 20 },  // 새끼 20~24
];
const JOINTS_PER_FINGER = 5;

AFRAME.registerComponent('hand-grip', {
  schema: {
    gripRatio: { default: 0.6 },    // 세 손가락 굽힘 비율이 모두 이보다 작으면 쥐기 시작 (1은 쭉 편 손가락)
    releaseRatio: { default: 0.7 }, // 쥐는 동안 하나라도 이보다 커지면 쥐기 끝
  },

  init() {
    this.gripping = false;
    this.curls = [1, 1, 1]; // 중지, 약지, 새끼 굽힘 비율. hand-info 판이 읽는다

    // 계산용 그릇
    this.jointMatrix = new THREE.Matrix4();
    this.fingerPoints = FINGERS.map(() => Array.from({ length: JOINTS_PER_FINGER }, () => new THREE.Vector3()));
    this.wristPosition = new THREE.Vector3();
    this.wristRotation = new THREE.Quaternion();
    this.wristScale = new THREE.Vector3();
  },

  remove() {
    if (this.gripping) this.endGrip();
  },

  tick() {
    if (!this.handIsTracked()) {
      if (this.gripping) this.endGrip();
      return;
    }
    const jointPoses = this.el.components['hand-tracking-controls'].jointPoses;
    this.jointMatrix.fromArray(jointPoses, WRIST * 16);
    this.jointMatrix.decompose(this.wristPosition, this.wristRotation, this.wristScale);
    FINGERS.forEach((finger, fingerIndex) => {
      const points = this.fingerPoints[fingerIndex];
      for (let j = 0; j < JOINTS_PER_FINGER; j++) {
        this.jointMatrix.fromArray(jointPoses, (finger.firstJoint + j) * 16);
        points[j].setFromMatrixPosition(this.jointMatrix);
      }
      this.curls[fingerIndex] = curlRatio(points);
    });

    if (!this.gripping) {
      if (this.curls.every((curl) => curl < this.data.gripRatio)) {
        this.gripping = true;
        this.el.emit('gripstarted', this.wristDetail());
      }
    } else if (this.curls.some((curl) => curl > this.data.releaseRatio)) {
      this.endGrip();
    } else {
      this.el.emit('gripmoved', this.wristDetail());
    }
  },

  // 손을 지금 추적하고 있는지. VR에서 손이 입력 목록에서 빠지면 A-Frame 1.8.0은 hasPoses를 예전 값 그대로 두므로
  // VR 안에서는 손 컨트롤러가 아직 있는지도 본다. PC에서는 가짜 관절 값으로 확인할 수 있게 hasPoses만 본다.
  handIsTracked() {
    const handTracking = this.el.components['hand-tracking-controls'];
    if (!handTracking || !handTracking.hasPoses) return false;
    if (this.el.sceneEl.is('vr-mode')) {
      const trackedControls = this.el.components['tracked-controls'];
      return Boolean(trackedControls && trackedControls.controller);
    }
    return true;
  },

  // 받는 쪽이 저장해도 되도록 복사본을 보낸다
  wristDetail() {
    return { position: this.wristPosition.clone(), rotation: this.wristRotation.clone() };
  },

  endGrip() {
    this.gripping = false;
    this.el.emit('gripended');
  },
});
