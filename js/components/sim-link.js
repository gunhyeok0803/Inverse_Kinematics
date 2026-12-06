import AFRAME from 'aframe';
import * as THREE from 'three';

// 페이지와 MuJoCo 시뮬레이터를 잇는다(12/06, AI).
// 1 #robot(IK 로봇)의 관절 각도와 #gripper가 닫히는 중인지를 rosbridge로 joint_targets 토픽에 보낸다.
//   그리퍼는 이름 'gripper', 값은 닫히는 중이면 0.8 rad, 열리는 중이면 0이다(12/06). 페이지 집기가 손가락을 상자 폭에서 멈춰도
//   시뮬레이터에는 끝까지 닫으라고 보낸다. 시뮬레이터 손가락은 상자에 닿으면 멈추고 모터 힘으로 쥔다(실제 Robotiq와 같음).
// 2 joint_states 토픽(MuJoCo가 실제로 움직인 관절 각도와 그리퍼 각도)을 받아 이 엔티티의 로봇 모델과 simGripper 그리퍼 복사본에 적용한다.
// 3 cube_pose 토픽(MuJoCo 상자 위치와 방향)을 받아 반투명 상자로 그린다(12/06, 계획서 12/14 분량을 당김).
// 그래서 불투명한 로봇, 그리퍼, 상자는 페이지 계산(IK 결과와 페이지 집기)이고 반투명 주황은 모터, 질량, 마찰이 있는 시뮬레이터 결과다.
// 시뮬레이터 실행: Ubuntu에서 ros2 launch symphony5_sim sim.launch.py (rosbridge가 ws://localhost:9090을 연다)
// 서버가 없으면(GitHub Pages, Quest) 연결만 몇 초마다 다시 시도하고 반투명 로봇은 숨긴다. 다른 기능은 그대로 돈다.
// rosbridge 메시지는 JSON이다. advertise는 보낼 토픽 알리기, publish는 보내기, subscribe는 받을 토픽 신청이다.
const JOINT_NAMES = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6'];
const JOINT_AXES = { joint1: 'y', joint2: 'x', joint3: 'x', joint4: 'x', joint5: 'y', joint6: 'x' };
const RECONNECT_DELAY = 3000;  // ms
const MIN_ANGLE_CHANGE = 1e-5; // rad, 이보다 덜 바뀌면 보내지 않음
const GRIPPER_CLOSED_ANGLE = 0.8; // rad, gripper.js와 시뮬레이터의 다 닫힌 너클 각도
const SIM_COLOR = '#FF8C1A';
// 시뮬레이터는 로봇 받침 기준 z 위, 로봇 모델(이 엔티티 안)은 y 위다. 모델 (x, y, z) = 시뮬레이터 (x, z, −y)이고 x축 −90도 회전과 같다
const SIM_TO_MODEL = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1, 0, 0), -Math.PI / 2);
const MODEL_TO_SIM = SIM_TO_MODEL.clone().invert();

AFRAME.registerComponent('sim-link', {
  schema: {
    url: { default: 'ws://localhost:9090' },
    robot: { type: 'selector' }, // 관절 목표를 읽을 IK 로봇
    gripper: { type: 'selector' }, // 여닫기 목표를 읽을 그리퍼 엔티티. 없으면 그리퍼 목표는 보내지 않는다
    simGripper: { type: 'selector' }, // 시뮬레이터 그리퍼 각도를 보여 줄 그리퍼 복사본(gripper 컴포넌트, robot이 이 엔티티)
    cubeSize: { default: 0.06 }, // 시뮬레이터 상자 한 변(m), scene.py CUBE_SIZE와 같게
    opacity: { default: 0.35 },
  },

  init() {
    this.socket = null;
    this.connected = false;
    this.lastSent = null;   // 마지막으로 보낸 관절 각도
    this.simState = null;   // 마지막으로 받은 joint_states 메시지
    this.simCubePose = null; // 마지막으로 받은 상자 자세
    this.targetJoints = null;
    this.simJoints = null;
    this.el.object3D.visible = false; // 연결되기 전에는 숨김

    // 시뮬레이터 상자. 이 엔티티(로봇 모델과 같은 기준) 안에 두어 연결이 끊기면 로봇과 같이 숨는다
    const size = this.data.cubeSize;
    this.simCube = new THREE.Mesh(new THREE.BoxGeometry(size, size, size), new THREE.MeshStandardMaterial({
      color: SIM_COLOR, transparent: true, opacity: this.data.opacity, depthWrite: false,
    }));
    this.simCube.visible = false;
    this.el.setObject3D('sim-cube', this.simCube);

    this.onTargetModelLoaded = () => {
      const model = this.data.robot.getObject3D('mesh');
      this.targetJoints = JOINT_NAMES.map((name) => model.getObjectByName(name));
    };
    this.onSimModelLoaded = () => {
      const model = this.el.getObject3D('mesh');
      this.simJoints = JOINT_NAMES.map((name) => model.getObjectByName(name));
      this.makeTransparent(model);
    };
    // 그리퍼 복사본은 붙을 때 이 로봇 모델 아래로 옮겨진다. 이 로봇보다 늦게 붙을 수 있어서 따로 반투명하게 만든다
    this.onSimGripperAttached = () => this.makeTransparent(this.data.simGripper.getObject3D('mesh'));
    this.data.robot.addEventListener('model-loaded', this.onTargetModelLoaded);
    this.el.addEventListener('model-loaded', this.onSimModelLoaded);
    if (this.data.simGripper) this.data.simGripper.addEventListener('gripper-attached', this.onSimGripperAttached);
    if (this.data.robot.getObject3D('mesh')) this.onTargetModelLoaded();

    this.connect();
  },

  connect() {
    try {
      this.socket = new WebSocket(this.data.url);
    } catch (error) {
      // https 페이지에서 ws:// 주소를 막는 경우 등. 다시 시도해도 같으므로 멈춘다
      console.info('sim-link: 시뮬레이터에 연결할 수 없음', error.message);
      return;
    }
    this.socket.onopen = () => {
      this.connected = true;
      this.lastSent = null;
      this.send({ op: 'advertise', topic: '/joint_targets', type: 'sensor_msgs/msg/JointState' });
      this.send({ op: 'subscribe', topic: '/joint_states', type: 'sensor_msgs/msg/JointState' });
      this.send({ op: 'subscribe', topic: '/cube_pose', type: 'geometry_msgs/msg/PoseStamped' });
      console.info('sim-link: 시뮬레이터 연결됨', this.data.url);
    };
    this.socket.onmessage = (evt) => {
      const message = JSON.parse(evt.data);
      if (message.op !== 'publish') return;
      if (message.topic === '/joint_states') this.simState = message.msg;
      else if (message.topic === '/cube_pose') this.simCubePose = message.msg.pose;
    };
    this.socket.onclose = () => {
      if (this.connected) console.info('sim-link: 시뮬레이터 연결 끊김');
      this.connected = false;
      this.el.object3D.visible = false;
      this.reconnectTimer = setTimeout(() => this.connect(), RECONNECT_DELAY);
    };
  },

  send(message) {
    this.socket.send(JSON.stringify(message));
  },

  tick() {
    if (!this.connected || !this.targetJoints) return;

    // 1 IK 로봇 관절 각도나 그리퍼 목표가 바뀌었으면 보냄
    const names = [...JOINT_NAMES];
    const angles = JOINT_NAMES.map((name, i) => this.targetJoints[i].rotation[JOINT_AXES[name]]);
    const gripper = this.data.gripper && this.data.gripper.components.gripper;
    if (gripper) {
      names.push('gripper');
      angles.push(gripper.targetAngle > 0 ? GRIPPER_CLOSED_ANGLE : 0);
    }
    const changed = !this.lastSent || angles.some((angle, i) => Math.abs(angle - this.lastSent[i]) > MIN_ANGLE_CHANGE);
    if (changed) {
      this.send({ op: 'publish', topic: '/joint_targets', msg: { name: names, position: angles } });
      this.lastSent = angles;
    }

    // 2 받은 시뮬레이터 관절 각도와 그리퍼 각도를 반투명 로봇과 그리퍼에 적용
    if (this.simState && this.simJoints) {
      const { name, position } = this.simState;
      JOINT_NAMES.forEach((jointName, i) => {
        const k = name.indexOf(jointName);
        if (k >= 0) this.simJoints[i].rotation[JOINT_AXES[jointName]] = position[k];
      });
      const simGripper = this.data.simGripper && this.data.simGripper.components.gripper;
      const k = name.indexOf('gripper');
      if (simGripper && k >= 0) simGripper.setAngleNow(position[k]);
      this.el.object3D.visible = true;
    }

    // 3 받은 상자 자세를 로봇 모델 기준으로 바꿔 반투명 상자에 적용
    if (this.simCubePose) {
      const { position: p, orientation: q } = this.simCubePose;
      this.simCube.position.set(p.x, p.z, -p.y);
      this.simCube.quaternion.set(q.x, q.y, q.z, q.w).premultiply(SIM_TO_MODEL).multiply(MODEL_TO_SIM);
      this.simCube.visible = true;
    }
  },

  // 반투명 주황색으로 바꿔 IK 로봇과 구별한다
  makeTransparent(model) {
    model.traverse((node) => {
      if (!node.isMesh) return;
      node.material = node.material.clone();
      node.material.transparent = true;
      node.material.opacity = this.data.opacity;
      node.material.depthWrite = false;
      node.material.color.set(SIM_COLOR);
    });
  },

  remove() {
    clearTimeout(this.reconnectTimer);
    this.data.robot.removeEventListener('model-loaded', this.onTargetModelLoaded);
    this.el.removeEventListener('model-loaded', this.onSimModelLoaded);
    if (this.data.simGripper) this.data.simGripper.removeEventListener('gripper-attached', this.onSimGripperAttached);
    this.el.removeObject3D('sim-cube');
    if (this.socket) {
      this.socket.onclose = null;
      this.socket.close();
    }
  },
});
