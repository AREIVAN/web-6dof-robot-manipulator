import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { TransformControls } from 'three/addons/controls/TransformControls.js';

export type Matrix4Array = readonly [number, number, number, number, number, number, number, number, number, number, number, number, number, number, number, number];
export type Vector3Array = readonly [number, number, number];
export type QuaternionArray = readonly [number, number, number, number];
export type CameraPreset = 'isometric' | 'front' | 'top' | 'side';

export interface TeachTransform {
  position: Vector3Array;
  quaternion: QuaternionArray;
}

export interface ViewportOptions {
  onTeachTransform?: (transform: TeachTransform) => void;
}

function matrixFromRowMajor(values: readonly number[]): THREE.Matrix4 {
  const matrix = new THREE.Matrix4();
  matrix.set(...values as Matrix4Array);
  return matrix;
}

function vectorFromMatrix(matrix: THREE.Matrix4): THREE.Vector3 {
  return new THREE.Vector3().setFromMatrixPosition(matrix);
}

function orientBetween(object: THREE.Object3D, start: THREE.Vector3, end: THREE.Vector3): void {
  const midpoint = start.clone().add(end).multiplyScalar(0.5);
  const delta = end.clone().sub(start);
  const length = delta.length();
  object.position.copy(midpoint);
  object.scale.set(1, Math.max(length, 0.001), 1);
  object.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), delta.normalize());
}

export class SimulationViewport {
  readonly scene = new THREE.Scene();
  readonly camera: THREE.PerspectiveCamera;
  readonly renderer: THREE.WebGLRenderer;
  readonly controls: OrbitControls;

  private readonly element: HTMLElement;
  private readonly options: ViewportOptions;
  private readonly robotRoot = new THREE.Group();
  private readonly linkMeshes: THREE.Mesh[] = [];
  private readonly jointMarkers: THREE.Mesh[] = [];
  private readonly frameGroup = new THREE.Group();
  private readonly actualTcp = new THREE.Group();
  private readonly teachTarget = new THREE.Group();
  private readonly trailGeometry = new THREE.BufferGeometry();
  private readonly trailLine: THREE.Line;
  private readonly transformControls: TransformControls;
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
    this.transformControls.visible = false;
    this.transformControls.addEventListener('dragging-changed', (event: { value: boolean }) => {
      this.draggingTeachTarget = event.value;
      this.controls.enabled = !event.value;
    });
    this.transformControls.addEventListener('objectChange', () => {
      const position = this.teachTarget.position;
      const quaternion = this.teachTarget.quaternion;
      this.options.onTeachTransform?.({
        position: [position.x, position.y, position.z],
        quaternion: [quaternion.x, quaternion.y, quaternion.z, quaternion.w]
      });
    });
    this.scene.add(this.transformControls);

    this.resizeObserver = new ResizeObserver(() => this.resize());
    this.resizeObserver.observe(element);
    this.resize();
    this.animate();
  }

  setRobotFrames(frames: readonly Matrix4Array[]): void {
    const worldFrames = frames.map(matrixFromRowMajor);
    worldFrames.forEach((frame, index) => {
      const frameObject = this.frameGroup.children[index];
      if (frameObject) {
        frameObject.matrix.copy(frame);
        frameObject.matrixAutoUpdate = false;
      }
      const marker = this.jointMarkers[index];
      if (marker) {
        marker.position.copy(vectorFromMatrix(frame));
        marker.quaternion.setFromRotationMatrix(frame);
      }
      const start = index === 0 ? new THREE.Vector3(0, 0, 0) : vectorFromMatrix(worldFrames[index - 1]);
      const end = vectorFromMatrix(frame);
      const link = this.linkMeshes[index];
      if (link) orientBetween(link, start, end);
    });

    const last = worldFrames.at(-1);
    if (!last) return;
    this.actualTcp.matrix.copy(last);
    this.actualTcp.matrixAutoUpdate = false;
    if (!this.draggingTeachTarget) this.teachTarget.matrix.copy(last);
  }

  setTeachTarget(frame: Matrix4Array): void {
    if (this.draggingTeachTarget) return;
    this.teachTarget.matrix.copy(matrixFromRowMajor(frame));
    this.teachTarget.matrixAutoUpdate = false;
  }

  setTrail(path: readonly Vector3Array[]): void {
    this.trailGeometry.setFromPoints(path.map(([x, y, z]) => new THREE.Vector3(x, y, z)));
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
    this.transformControls.visible = enabled;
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

    const axes = new THREE.AxesHelper(0.65);
    axes.name = 'reference-axes';
    axes.position.y = 0.01;
    this.scene.add(axes);

    const base = new THREE.Mesh(new THREE.CylinderGeometry(0.26, 0.33, 0.12, 48), new THREE.MeshStandardMaterial({ color: '#26373a', metalness: 0.85, roughness: 0.26 }));
    base.position.y = 0.06;
    base.castShadow = true;
    this.scene.add(base);
  }

  private createRobot(): void {
    this.robotRoot.name = 'robot-root';
    this.scene.add(this.robotRoot);

    const linkMaterial = new THREE.MeshStandardMaterial({ color: '#c08a48', metalness: 0.7, roughness: 0.3 });
    const jointMaterial = new THREE.MeshStandardMaterial({ color: '#58686c', metalness: 0.84, roughness: 0.2 });
    for (let index = 0; index < 6; index += 1) {
      const link = new THREE.Mesh(new THREE.BoxGeometry(0.12, 1, 0.16), linkMaterial);
      link.castShadow = true;
      link.receiveShadow = true;
      this.robotRoot.add(link);
      this.linkMeshes.push(link);

      const joint = new THREE.Mesh(new THREE.CylinderGeometry(0.085, 0.085, 0.13, 24), jointMaterial);
      joint.castShadow = true;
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
    this.scene.add(this.teachTarget);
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
