import AFRAME from 'aframe';
import * as THREE from 'three';

// PC에서 마우스를 오른손 대신 쓴다(12/06, AI). Quest 손과 같은 이벤트를 이 손 엔티티에서 보내서
// robot-mvp(끌기), gripper, grasp, drag-log, sim-link를 고치지 않고 그대로 쓴다.
// - 오른쪽 버튼을 누른 채 끌기: 세 손가락 쥐기(gripstarted, gripmoved, gripended). 가짜 손목이 화면에서 마우스를 따라 움직인다
// - 오른쪽 버튼을 누른 채 휠: 가짜 손목이 화면 안쪽(휠 위로), 바깥쪽(휠 아래로)으로 움직인다
// - G 키를 누르고 있기: 엄지와 검지 핀치(pinchstarted, pinchended). 그리퍼 hold 모드면 누르는 동안 닫힌다
// 왼쪽 버튼 끌기(시점 돌리기)와 WASD(카메라 이동)는 그대로 둔다. VR에 들어가거나 실제 손이 추적되면 아무것도 하지 않는다.
// 손목 방향은 바꾸지 않는다(말단 방향은 끌기 시작 때 그대로).
const RIGHT_BUTTON = 2;
const WHEEL_METERS = 0.0001; // 휠 deltaY 1당 손목 앞뒤 이동(m). 한 칸(약 100)에 1 cm

AFRAME.registerComponent('mouse-hand', {
  schema: {
    robot: { type: 'selector' }, // 말단까지 거리를 재서 말단이 화면에서 마우스와 같은 만큼 움직이게 한다
    pinchKey: { default: 'KeyG' },
  },

  init() {
    this.dragging = false;
    this.pinching = false;
    this.wristPosition = new THREE.Vector3(0, 1, -0.5); // 가짜 손목. 끌기는 움직인 양만 쓰므로 시작 자리는 상관없다
    this.wristRotation = new THREE.Quaternion();
    this.metersPerPixel = 0.001;
    // 계산용 그릇
    this.cameraRight = new THREE.Vector3();
    this.cameraUp = new THREE.Vector3();
    this.cameraForward = new THREE.Vector3();
    this.cameraRotation = new THREE.Quaternion();
    this.cameraPosition = new THREE.Vector3();
    this.tcpPosition = new THREE.Vector3();

    this.onMouseDown = (evt) => {
      if (evt.button !== RIGHT_BUTTON || !this.isActive()) return;
      evt.preventDefault();
      this.startDrag();
    };
    this.onMouseMove = (evt) => {
      if (!this.dragging) return;
      this.updateCameraAxes();
      this.wristPosition.addScaledVector(this.cameraRight, evt.movementX * this.metersPerPixel);
      this.wristPosition.addScaledVector(this.cameraUp, -evt.movementY * this.metersPerPixel);
    };
    this.onMouseUp = (evt) => {
      if (evt.button === RIGHT_BUTTON && this.dragging) this.endDrag();
    };
    this.onWheel = (evt) => {
      if (!this.dragging) return;
      evt.preventDefault();
      this.updateCameraAxes();
      this.wristPosition.addScaledVector(this.cameraForward, -evt.deltaY * WHEEL_METERS);
    };
    this.onContextMenu = (evt) => evt.preventDefault(); // 오른쪽 버튼 메뉴가 뜨지 않게
    this.onKeyDown = (evt) => {
      if (evt.code !== this.data.pinchKey || evt.repeat || this.pinching || !this.isActive()) return;
      this.pinching = true;
      this.el.emit('pinchstarted', { position: this.wristPosition.clone() });
    };
    this.onKeyUp = (evt) => {
      if (evt.code !== this.data.pinchKey || !this.pinching) return;
      this.pinching = false;
      this.el.emit('pinchended', { position: this.wristPosition.clone() });
    };

    const scene = this.el.sceneEl;
    this.addCanvasListeners = () => {
      scene.canvas.addEventListener('mousedown', this.onMouseDown);
      scene.canvas.addEventListener('wheel', this.onWheel, { passive: false });
      scene.canvas.addEventListener('contextmenu', this.onContextMenu);
    };
    if (scene.canvas) this.addCanvasListeners();
    else scene.addEventListener('render-target-loaded', this.addCanvasListeners);
    window.addEventListener('mousemove', this.onMouseMove);
    window.addEventListener('mouseup', this.onMouseUp);
    window.addEventListener('keydown', this.onKeyDown);
    window.addEventListener('keyup', this.onKeyUp);
  },

  // VR이 아니고 실제 손이 추적되지 않을 때만 마우스가 손이 된다
  isActive() {
    const handTracking = this.el.components['hand-tracking-controls'];
    return !this.el.sceneEl.is('vr-mode') && !(handTracking && handTracking.hasPoses);
  },

  startDrag() {
    // 말단까지 거리에서 화면 1픽셀이 몇 m인지 구한다. 그래서 말단이 화면에서 마우스를 따라온다
    const camera = this.el.sceneEl.camera;
    camera.getWorldPosition(this.cameraPosition);
    const tcp = this.data.robot && this.data.robot.getObject3D('mesh') && this.data.robot.getObject3D('mesh').getObjectByName('tcp');
    const distance = tcp ? tcp.getWorldPosition(this.tcpPosition).distanceTo(this.cameraPosition) : 0.8;
    const screenHeight = this.el.sceneEl.canvas.clientHeight;
    this.metersPerPixel = 2 * distance * Math.tan(THREE.MathUtils.degToRad(camera.fov / 2)) / screenHeight;

    this.dragging = true;
    this.el.emit('gripstarted', this.wristDetail());
  },

  endDrag() {
    this.dragging = false;
    this.el.emit('gripended');
  },

  // hand-grip처럼 쥐는 동안 매 프레임 보낸다
  tick() {
    if (!this.dragging) return;
    if (!this.isActive()) {
      this.endDrag();
      return;
    }
    this.el.emit('gripmoved', this.wristDetail());
  },

  updateCameraAxes() {
    this.el.sceneEl.camera.getWorldQuaternion(this.cameraRotation);
    this.cameraRight.set(1, 0, 0).applyQuaternion(this.cameraRotation);
    this.cameraUp.set(0, 1, 0).applyQuaternion(this.cameraRotation);
    this.cameraForward.set(0, 0, -1).applyQuaternion(this.cameraRotation);
  },

  // 받는 쪽이 저장해도 되도록 복사본을 보낸다(hand-grip과 같은 모양)
  wristDetail() {
    return { position: this.wristPosition.clone(), rotation: this.wristRotation.clone() };
  },

  remove() {
    if (this.dragging) this.endDrag();
    const scene = this.el.sceneEl;
    scene.removeEventListener('render-target-loaded', this.addCanvasListeners);
    if (scene.canvas) {
      scene.canvas.removeEventListener('mousedown', this.onMouseDown);
      scene.canvas.removeEventListener('wheel', this.onWheel);
      scene.canvas.removeEventListener('contextmenu', this.onContextMenu);
    }
    window.removeEventListener('mousemove', this.onMouseMove);
    window.removeEventListener('mouseup', this.onMouseUp);
    window.removeEventListener('keydown', this.onKeyDown);
    window.removeEventListener('keyup', this.onKeyUp);
  },
});
