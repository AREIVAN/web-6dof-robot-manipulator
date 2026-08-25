import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { RoundedBoxGeometry } from 'three/addons/geometries/RoundedBoxGeometry.js';
import { TransformControls } from 'three/addons/controls/TransformControls.js';

export type Matrix4Array = readonly [number, number, number, number, number, number, number, number, number, number, number, number, number, number, number, number];
export type Vector3Array = readonly [number, number, number];
export type QuaternionArray = readonly [number, number, number, number];
export type JointAnglesArray = readonly [number, number, number, number, number, number];
export type CameraPreset = 'isometric' | 'front' | 'top' | 'side';

export interface TeachTransform {
  position: Vector3Array;
  quaternion: QuaternionArray;
}

export interface ViewportOptions {
  onTeachTransform?: (transform: TeachTransform) => void;
}

// Robotics uses a right-handed Z-up frame. Three.js uses a right-handed Y-up
// frame. This change of basis keeps X fixed, maps robotics Z to Three Y, and
// maps robotics Y to negative Three Z.
const CORE_TO_THREE = new THREE.Matrix4().set(
  1, 0, 0, 0,
  0, 0, 1, 0,
  0, -1, 0, 0,
  0, 0, 0, 1
);
const THREE_TO_CORE = CORE_TO_THREE.clone().invert();

function matrixFromRowMajor(values: readonly number[]): THREE.Matrix4 {
  const coreMatrix = new THREE.Matrix4().set(...values as Matrix4Array);
  return new THREE.Matrix4().multiplyMatrices(CORE_TO_THREE, coreMatrix).multiply(THREE_TO_CORE);
}

function vectorFromMatrix(matrix: THREE.Matrix4): THREE.Vector3 {
  return new THREE.Vector3().setFromMatrixPosition(matrix);
}

function coreVectorFromThree(vector: THREE.Vector3): Vector3Array {
  const core = vector.clone().applyMatrix4(THREE_TO_CORE);
  return [core.x, core.y, core.z];
}

function orientBetween(object: THREE.Object3D, start: THREE.Vector3, end: THREE.Vector3, reference: THREE.Vector3): void {
  const midpoint = start.clone().add(end).multiplyScalar(0.5);
  const delta = end.clone().sub(start);
  const length = delta.length();
  const localY = delta.normalize();
  const projectedReference = reference.clone().addScaledVector(localY, -reference.dot(localY));
  const fallbackReference = Math.abs(localY.x) < 0.9 ? new THREE.Vector3(1, 0, 0) : new THREE.Vector3(0, 0, 1);
  const localX = projectedReference.lengthSq() > 1e-8
    ? projectedReference.normalize()
    : fallbackReference.addScaledVector(localY, -fallbackReference.dot(localY)).normalize();
  const localZ = localX.clone().cross(localY).normalize();
  const basis = new THREE.Matrix4().makeBasis(localX, localY, localZ);
  object.position.copy(midpoint);
  object.scale.set(1, Math.max(length, 0.001), 1);
  object.quaternion.setFromRotationMatrix(basis);
}

function corePointToThree(point: readonly [number, number, number]): THREE.Vector3 {
  return new THREE.Vector3(point[0], point[2], -point[1]);
}

// After the core-to-Three basis change, the robotics Z axis is Three's Y
// axis. The procedural joint meshes are already built along local +Y, so the
// joint angle must spin around local +Y without an extra alignment rotation.
const LOCAL_JOINT_AXIS = new THREE.Vector3(0, 1, 0);

function orientJoint(object: THREE.Object3D, position: THREE.Vector3, frameBeforeJoint: THREE.Matrix4, jointAngle: number): void {
  object.position.copy(position);
  const parentFrameRotation = new THREE.Quaternion().setFromRotationMatrix(frameBeforeJoint);
  const jointRotation = new THREE.Quaternion().setFromAxisAngle(LOCAL_JOINT_AXIS, jointAngle);
  object.quaternion.copy(parentFrameRotation).multiply(jointRotation);
}

export class SimulationViewport {
  readonly scene = new THREE.Scene();
  readonly camera: THREE.PerspectiveCamera;
  readonly renderer: THREE.WebGLRenderer;
  readonly controls: OrbitControls;

  private readonly element: HTMLElement;
  private readonly options: ViewportOptions;
  private readonly robotRoot = new THREE.Group();
  private readonly linkMeshes: THREE.Group[] = [];
  private readonly jointMarkers: THREE.Group[] = [];
  private readonly frameGroup = new THREE.Group();
  private readonly actualTcp = new THREE.Group();
  private readonly teachTarget = new THREE.Group();
  private readonly trailGeometry = new THREE.BufferGeometry();
  private readonly trailLine: THREE.Line;
  private readonly transformControls: TransformControls;
  private readonly transformControlsHelper: THREE.Object3D;
  private resizeObserver?: ResizeObserver;
  private animationFrame = 0;
  private draggingTeachTarget = false;
  private showGrid = true;
  private showAxes = true;
  private showFrames = true;
  private showTrail = true;

  constructor(element: HTMLElement, options: ViewportOptions = {}) {
    this.element = element;
    this.options = options;
    this.scene.background = new THREE.Color('#0a1114');
    this.scene.fog = new THREE.Fog('#0a1114', 4.5, 9);

    this.camera = new THREE.PerspectiveCamera(40, 1, 0.01, 100);
    this.camera.position.set(2.35, 1.9, 2.8);
    this.controls = new OrbitControls(this.camera, element);
    this.controls.enableDamping = true;
    this.controls.dampingFactor = 0.075;
    this.controls.minDistance = 0.9;
    this.controls.maxDistance = 6;
    this.controls.target.set(0, 0.3, 0);
    this.controls.update();

    this.renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: 'high-performance' });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    this.renderer.outputColorSpace = THREE.SRGBColorSpace;
    this.renderer.shadowMap.enabled = true;
    this.renderer.shadowMap.type = THREE.PCFSoftShadowMap;
    this.renderer.domElement.setAttribute('aria-label', 'Interactive 3D robot simulator viewport');
    element.appendChild(this.renderer.domElement);

    this.scene.add(new THREE.HemisphereLight('#d8eee4', '#05090b', 2.1));
    const keyLight = new THREE.DirectionalLight('#ffd18b', 3.4);
    keyLight.position.set(2.5, 3.5, 1.8);
    keyLight.castShadow = true;
    keyLight.shadow.mapSize.set(1024, 1024);
    this.scene.add(keyLight);

    this.createReferenceGeometry();
    this.createRobot();
    this.trailLine = new THREE.Line(this.trailGeometry, new THREE.LineBasicMaterial({ color: '#f2b765', transparent: true, opacity: 0.85 }));
    this.scene.add(this.trailLine);

    this.transformControls = new TransformControls(this.camera, this.renderer.domElement);
    this.transformControls.setMode('translate');
    this.transformControls.setSpace('world');
    this.transformControls.setSize(0.7);
    this.transformControlsHelper = this.transformControls.getHelper();
    this.transformControlsHelper.visible = false;
    this.transformControls.addEventListener('dragging-changed', (event) => {
      this.draggingTeachTarget = event.value === true;
      this.controls.enabled = !this.draggingTeachTarget;
    });
    this.transformControls.addEventListener('objectChange', () => {
      const position = this.teachTarget.position;
      const quaternion = this.teachTarget.quaternion;
      this.options.onTeachTransform?.({
        position: coreVectorFromThree(position),
        quaternion: [quaternion.x, quaternion.y, quaternion.z, quaternion.w]
      });
    });
    this.scene.add(this.transformControlsHelper);

    this.resizeObserver = new ResizeObserver(() => this.resize());
    this.resizeObserver.observe(element);
    this.resize();
    this.animate();
  }

  setRobotKinematics(
    jointFramesBefore: readonly Matrix4Array[],
    jointOrigins: readonly (readonly [number, number, number])[],
    tcpTransform: Matrix4Array,
    jointAngles: JointAnglesArray
  ): void {
    const worldJointFramesBefore = jointFramesBefore.map(matrixFromRowMajor);
    const worldJointOrigins = jointOrigins.map(corePointToThree);
    const worldTcp = matrixFromRowMajor(tcpTransform);
    const tcpPosition = vectorFromMatrix(worldTcp);
    worldJointFramesBefore.forEach((frameBeforeJoint, index) => {
      const frameObject = this.frameGroup.children[index];
      if (frameObject) {
        frameObject.matrix.copy(frameBeforeJoint);
        frameObject.matrixAutoUpdate = false;
      }
      const marker = this.jointMarkers[index];
      const jointOrigin = worldJointOrigins[index];
      if (marker && jointOrigin && frameBeforeJoint) {
        orientJoint(marker, jointOrigin, frameBeforeJoint, jointAngles[index] ?? 0);
      }
      const start = jointOrigin ?? new THREE.Vector3();
      const nextJointOrigin = worldJointOrigins[index + 1];
      const end = nextJointOrigin ?? tcpPosition;
      const link = this.linkMeshes[index];
      if (link) {
        const referenceFrame = worldJointFramesBefore[index + 1] ?? frameBeforeJoint;
        const reference = new THREE.Vector3(1, 0, 0).transformDirection(referenceFrame);
        orientBetween(link, start, end, reference);
      }
    });

    this.actualTcp.matrix.copy(worldTcp);
    this.actualTcp.matrixAutoUpdate = false;
    if (!this.draggingTeachTarget) this.teachTarget.matrix.copy(worldTcp);
  }

  setTeachTarget(frame: Matrix4Array): void {
    if (this.draggingTeachTarget) return;
    this.teachTarget.matrix.copy(matrixFromRowMajor(frame));
    this.teachTarget.matrixAutoUpdate = false;
  }

  setTrail(path: readonly Vector3Array[]): void {
    this.trailGeometry.setFromPoints(path.map(([x, y, z]) => new THREE.Vector3(x, z, -y)));
    this.trailLine.visible = this.showTrail && path.length > 1;
  }

  setReferenceVisibility(type: 'grid' | 'axes' | 'frames' | 'trail', visible: boolean): void {
    if (type === 'grid') this.showGrid = visible;
    if (type === 'axes') this.showAxes = visible;
    if (type === 'frames') this.showFrames = visible;
    if (type === 'trail') this.showTrail = visible;
    const object = this.scene.getObjectByName(`reference-${type}`);
    if (object) object.visible = visible;
    if (type === 'trail') this.trailLine.visible = visible && (this.trailGeometry.getAttribute('position')?.count ?? 0) > 1;
    if (type === 'frames') this.frameGroup.visible = visible;
  }

  setTeachMode(enabled: boolean): void {
    this.transformControlsHelper.visible = enabled;
    this.teachTarget.visible = enabled;
    if (enabled) {
      this.teachTarget.matrix.copy(this.actualTcp.matrix);
      this.teachTarget.matrixAutoUpdate = false;
      this.transformControls.attach(this.teachTarget);
    } else {
      this.transformControls.detach();
    }
  }

  setCameraPreset(preset: CameraPreset): void {
    const positions: Record<CameraPreset, THREE.Vector3> = {
      isometric: new THREE.Vector3(2.35, 1.9, 2.8),
      front: new THREE.Vector3(0, 1.05, 3.6),
      top: new THREE.Vector3(0, 4.3, 0.02),
      side: new THREE.Vector3(3.8, 1.05, 0)
    };
    this.camera.position.copy(positions[preset]);
    this.controls.target.set(0, 0.3, 0);
    this.controls.update();
  }

  dispose(): void {
    cancelAnimationFrame(this.animationFrame);
    this.resizeObserver?.disconnect();
    this.controls.dispose();
    this.transformControls.dispose();
    this.renderer.dispose();
    this.renderer.domElement.remove();
  }

  private createReferenceGeometry(): void {
    const grid = new THREE.GridHelper(4.5, 18, '#2a5554', '#153033');
    grid.name = 'reference-grid';
    grid.position.y = -0.01;
    this.scene.add(grid);

    const axes = new THREE.AxesHelper(0.38);
    axes.name = 'reference-axes';
    axes.position.y = 0.01;
    this.scene.add(axes);

  }

  private createRobot(): void {
    this.robotRoot.name = 'robot-root';
    this.scene.add(this.robotRoot);

    const shellMaterial = new THREE.MeshStandardMaterial({ color: '#d9a329', metalness: 0.64, roughness: 0.3 });
    const shellDarkMaterial = new THREE.MeshStandardMaterial({ color: '#92631c', metalness: 0.64, roughness: 0.32 });
    const jointMaterial = new THREE.MeshStandardMaterial({ color: '#44545a', metalness: 0.86, roughness: 0.2 });
    const jointDarkMaterial = new THREE.MeshStandardMaterial({ color: '#202b2f', metalness: 0.78, roughness: 0.24 });
    for (let index = 0; index < 6; index += 1) {
      const link = new THREE.Group();
      const isMainArm = index === 1 || index === 2;
      const body = new THREE.Mesh(
        isMainArm ? new RoundedBoxGeometry(index === 1 ? 0.24 : 0.2, 1, index === 1 ? 0.28 : 0.23, 4, 0.055) : new THREE.CapsuleGeometry(index === 0 ? 0.075 : 0.06, 1, 6, 18),
        shellMaterial
      );
      body.castShadow = true;
      body.receiveShadow = true;
      link.add(body);
      if (isMainArm) {
        const sidePlate = new THREE.Mesh(new THREE.BoxGeometry(index === 1 ? 0.235 : 0.195, 0.82, 0.035), shellDarkMaterial);
        sidePlate.position.z = index === 1 ? 0.13 : 0.11;
        sidePlate.castShadow = true;
        link.add(sidePlate);
        const shoulderPanel = new THREE.Mesh(new THREE.BoxGeometry(index === 1 ? 0.245 : 0.205, 0.16, 0.27), jointMaterial);
        shoulderPanel.position.y = index === 1 ? -0.32 : 0.35;
        shoulderPanel.castShadow = true;
        link.add(shoulderPanel);
      }
      this.robotRoot.add(link);
      this.linkMeshes.push(link);

      const joint = index < 3
        ? this.createLargeJoint(index, jointMaterial, jointDarkMaterial)
        : this.createWristJoint(index, shellMaterial, jointMaterial, jointDarkMaterial);
      this.robotRoot.add(joint);
      this.jointMarkers.push(joint);

      const frame = new THREE.AxesHelper(0.12);
      frame.name = `joint-frame-${index + 1}`;
      this.frameGroup.add(frame);
    }
    this.frameGroup.name = 'reference-frames';
    this.scene.add(this.frameGroup);

    const tcpRing = new THREE.Mesh(new THREE.TorusGeometry(0.09, 0.012, 10, 32), new THREE.MeshBasicMaterial({ color: '#31e2c1' }));
    tcpRing.rotation.x = Math.PI / 2;
    this.actualTcp.add(tcpRing);
    this.actualTcp.add(new THREE.AxesHelper(0.19));
    this.actualTcp.name = 'tcp-frame';
    this.scene.add(this.actualTcp);

    const targetMaterial = new THREE.MeshBasicMaterial({ color: '#f2b765', wireframe: true, transparent: true, opacity: 0.95 });
    const target = new THREE.Mesh(new THREE.SphereGeometry(0.105, 16, 16), targetMaterial);
    this.teachTarget.add(target);
    this.teachTarget.add(new THREE.AxesHelper(0.24));
    this.teachTarget.name = 'tcp-teach-target';
    this.teachTarget.visible = false;
    this.scene.add(this.teachTarget);
  }

  private createLargeJoint(index: number, jointMaterial: THREE.Material, jointDarkMaterial: THREE.Material): THREE.Group {
    const joint = new THREE.Group();
    const radius = index === 0 ? 0.115 : 0.105;
    const collarHeight = index === 0 ? 0.12 : 0.16;
    const collar = new THREE.Mesh(new THREE.CylinderGeometry(radius, radius, collarHeight, 32), jointMaterial);
    if (index === 0) collar.position.y = collarHeight / 2;
    collar.castShadow = true;
    joint.add(collar);
    const jointCap = new THREE.Mesh(new THREE.CylinderGeometry(radius * 0.72, radius * 0.72, 0.018, 32), jointDarkMaterial);
    jointCap.position.y = index === 0 ? collarHeight + 0.009 : 0.095;
    joint.add(jointCap);
    if (index > 0) {
      // Visible side-mounted actuator, matching the industrial shoulder and
      // elbow housings without changing the mathematical joint frame.
      const actuator = new THREE.Mesh(new THREE.CylinderGeometry(index === 1 ? 0.085 : 0.07, index === 1 ? 0.085 : 0.07, index === 1 ? 0.2 : 0.16, 32), jointDarkMaterial);
      actuator.rotation.z = Math.PI / 2;
      actuator.position.x = index === 1 ? -0.14 : 0.13;
      actuator.castShadow = true;
      joint.add(actuator);
      const actuatorCap = new THREE.Mesh(new THREE.CylinderGeometry(index === 1 ? 0.062 : 0.052, index === 1 ? 0.062 : 0.052, 0.025, 32), jointMaterial);
      actuatorCap.rotation.z = Math.PI / 2;
      actuatorCap.position.x = index === 1 ? -0.245 : 0.22;
      actuatorCap.castShadow = true;
      joint.add(actuatorCap);
    }
    const motionIndicator = new THREE.Mesh(
      new RoundedBoxGeometry(0.022, 0.06, 0.018, 3, 0.005),
      new THREE.MeshStandardMaterial({ color: '#31e2c1', metalness: 0.35, roughness: 0.3 })
    );
    motionIndicator.position.set(radius * 0.82, 0.04, 0);
    motionIndicator.castShadow = true;
    joint.add(motionIndicator);
    return joint;
  }

  private createWristJoint(index: number, shellMaterial: THREE.Material, jointMaterial: THREE.Material, jointDarkMaterial: THREE.Material): THREE.Group {
    const joint = new THREE.Group();
    const accentMaterial = new THREE.MeshStandardMaterial({ color: '#d3a65e', metalness: 0.82, roughness: 0.22 });
    if (index === 3) {
      // J4: the large wrist-roll drum. The two contrasting rings make the
      // first wrist axis legible even when J5/J6 are close to it.
      const drum = new THREE.Mesh(new THREE.CylinderGeometry(0.095, 0.095, 0.15, 32), shellMaterial);
      drum.castShadow = true;
      joint.add(drum);
      [-0.075, 0.075].forEach((position) => {
        const ring = new THREE.Mesh(new THREE.TorusGeometry(0.1, 0.01, 8, 32), accentMaterial);
        ring.rotation.x = Math.PI / 2;
        ring.position.y = position;
        joint.add(ring);
      });
      const boltMaterial = new THREE.MeshStandardMaterial({ color: '#11191c', metalness: 0.88, roughness: 0.2 });
      for (let boltIndex = 0; boltIndex < 12; boltIndex += 1) {
        const angle = (boltIndex / 12) * Math.PI * 2;
        const bolt = new THREE.Mesh(new THREE.SphereGeometry(0.007, 10, 8), boltMaterial);
        bolt.position.set(Math.cos(angle) * 0.08, 0.082, Math.sin(angle) * 0.08);
        joint.add(bolt);
      }
      const darkCap = new THREE.Mesh(new THREE.CylinderGeometry(0.078, 0.078, 0.02, 32), jointDarkMaterial);
      darkCap.position.y = 0.086;
      joint.add(darkCap);
    } else if (index === 4) {
      // J5: a smaller orthogonal gimbal block with a visible side flange.
      const gimbal = new THREE.Mesh(new THREE.CylinderGeometry(0.07, 0.07, 0.12, 32), jointMaterial);
      gimbal.castShadow = true;
      joint.add(gimbal);
      const flange = new THREE.Mesh(new THREE.CylinderGeometry(0.085, 0.085, 0.022, 32), jointDarkMaterial);
      flange.position.y = 0.07;
      flange.castShadow = true;
      joint.add(flange);
      const flangeRing = new THREE.Mesh(new THREE.TorusGeometry(0.08, 0.008, 8, 32), accentMaterial);
      flangeRing.rotation.x = Math.PI / 2;
      flangeRing.position.y = 0.085;
      joint.add(flangeRing);
    } else {
      // J6: the compact tool-roll cartridge and its end-effector flange.
      const cartridge = new THREE.Mesh(new THREE.CylinderGeometry(0.052, 0.052, 0.1, 32), jointMaterial);
      cartridge.castShadow = true;
      joint.add(cartridge);
      const flange = new THREE.Mesh(new THREE.CylinderGeometry(0.07, 0.07, 0.022, 32), jointDarkMaterial);
      flange.position.y = 0.06;
      flange.castShadow = true;
      joint.add(flange);
      const flangeRing = new THREE.Mesh(new THREE.TorusGeometry(0.066, 0.007, 8, 32), accentMaterial);
      flangeRing.rotation.x = Math.PI / 2;
      flangeRing.position.y = 0.076;
      joint.add(flangeRing);
      const toolNose = new THREE.Mesh(new THREE.CylinderGeometry(0.042, 0.055, 0.045, 24), shellMaterial);
      toolNose.position.y = 0.095;
      toolNose.castShadow = true;
      joint.add(toolNose);
      const gripperPalm = new THREE.Mesh(new RoundedBoxGeometry(0.11, 0.035, 0.08, 3, 0.01), jointDarkMaterial);
      gripperPalm.position.y = 0.13;
      gripperPalm.castShadow = true;
      joint.add(gripperPalm);
      [-1, 1].forEach((side) => {
        const finger = new THREE.Mesh(new RoundedBoxGeometry(0.02, 0.085, 0.035, 3, 0.007), jointDarkMaterial);
        finger.position.set(side * 0.038, 0.19, 0);
        finger.rotation.z = side * 0.12;
        finger.castShadow = true;
        joint.add(finger);
      });
    }
    const motionIndicator = new THREE.Mesh(
      new RoundedBoxGeometry(0.018, 0.065, 0.018, 3, 0.004),
      new THREE.MeshStandardMaterial({ color: '#31e2c1', metalness: 0.35, roughness: 0.3 })
    );
    motionIndicator.position.set(index === 3 ? 0.08 : 0.06, 0.035, 0);
    motionIndicator.castShadow = true;
    joint.add(motionIndicator);
    return joint;
  }

  private resize(): void {
    const width = Math.max(1, this.element.clientWidth);
    const height = Math.max(1, this.element.clientHeight);
    this.camera.aspect = width / height;
    this.camera.updateProjectionMatrix();
    this.renderer.setSize(width, height, false);
  }

  private animate = (): void => {
    this.animationFrame = requestAnimationFrame(this.animate);
    this.controls.update();
    this.renderer.render(this.scene, this.camera);
  };
}
