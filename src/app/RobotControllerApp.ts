import {
  DEFAULT_ROBOT_CONFIGURATION,
  DEFAULT_IK_OPTIONS,
  clampToJointLimits,
  createQuinticTrajectory,
  forwardKinematics,
  geometricJacobian,
  poseFromTransform,
  solveDampedLeastSquaresIk,
  transformFromPose,
  type JointVector,
  type KinematicResult,
  type Pose,
  type RobotConfiguration
} from '../robotics';
import { DeterministicMotionExecutor } from '../control';
import { deserializeRoutine, serializeRoutine, type Routine, type SavedPose } from '../routines';
import { SimulationViewport, type CameraPreset, type Matrix4Array, type TeachTransform, type Vector3Array } from '../simulation/SimulationViewport';
import { fixed, signed, matrixRows } from '../ui/formatters';
import '../styles.css';

type PanelId = 'joints' | 'cartesian' | 'matrix' | 'teach' | 'diagnostics';
type MotionState = 'IDLE' | 'MOVING' | 'PAUSED' | 'STOPPED' | 'ERROR';

const RAD_TO_DEG = 180 / Math.PI;
const DEG_TO_RAD = Math.PI / 180;
const EMPTY_PATH: Vector3Array[] = [];

function asVector6(values: readonly number[]): JointVector {
  return [values[0] ?? 0, values[1] ?? 0, values[2] ?? 0, values[3] ?? 0, values[4] ?? 0, values[5] ?? 0];
}

function matrixArray(matrix: readonly number[]): Matrix4Array {
  return matrix as Matrix4Array;
}

function poseToUi(pose: Pose): number[] {
  return [...pose.position.map((value) => value * 1000), pose.rpy.roll * RAD_TO_DEG, pose.rpy.pitch * RAD_TO_DEG, pose.rpy.yaw * RAD_TO_DEG];
}

function poseFromUi(values: readonly number[]): Pose {
  return {
    position: [(values[0] ?? 0) / 1000, (values[1] ?? 0) / 1000, (values[2] ?? 0) / 1000],
    rpy: {
      roll: (values[3] ?? 0) * DEG_TO_RAD,
      pitch: (values[4] ?? 0) * DEG_TO_RAD,
      yaw: (values[5] ?? 0) * DEG_TO_RAD
    }
  };
}

function clonePose(pose: Pose): Pose {
  return { position: [...pose.position] as Pose['position'], rpy: { ...pose.rpy } };
}

function poseForJoints(configuration: RobotConfiguration, joints: JointVector): Pose {
  return clonePose(forwardKinematics(configuration, joints).tcpPose);
}

function idForPose(): string {
  return `pose-${Date.now()}-${Math.random().toString(36).slice(2, 7)}`;
}

export class RobotControllerApp {
  private readonly root: HTMLElement;
  private readonly configuration: RobotConfiguration;
  private readonly executor: DeterministicMotionExecutor;
  private readonly viewport: SimulationViewport;
  private readonly maxVelocities: JointVector;
  private joints: JointVector;
  private fk: KinematicResult;
  private targetPose: Pose;
  private path: Vector3Array[] = [];
  private savedPoses: SavedPose[] = [];
  private activePanel: PanelId = 'joints';
  private motionState: MotionState = 'IDLE';
  private motionFrame = 0;
  private motionEndTime = 0;
  private currentMotionTarget: JointVector | null = null;
  private motionSequence: SavedPose[] = [];
  private motionSequenceIndex = 0;
  private motionLoop = false;
  private teachMode = false;
  private lastIkText = 'No IK solve yet';
  private statusTimer?: number;

  constructor(root: HTMLElement, configuration = DEFAULT_ROBOT_CONFIGURATION) {
    this.root = root;
    this.configuration = configuration;
    this.maxVelocities = asVector6(configuration.jointLimits.map((limit) => limit.maxVelocity));
    this.executor = new DeterministicMotionExecutor(configuration);
    this.joints = configuration.homePosition;
    this.fk = forwardKinematics(configuration, this.joints);
    this.targetPose = clonePose(this.fk.tcpPose);
    this.path = [this.fk.tcpPose.position];
    this.savedPoses = this.createDemoPoses();

    this.root.innerHTML = this.template();
    const viewportHost = this.root.querySelector<HTMLElement>('[data-viewport]');
    if (!viewportHost) throw new Error('Viewport host not found');
    this.viewport = new SimulationViewport(viewportHost, {
      onTeachTransform: (transform) => this.handleTeachTransform(transform)
    });
    this.bindEvents();
    this.renderAll();
    this.setStatus('SIMULATION READY · FK STREAM NOMINAL', 'success');
  }

  dispose(): void {
    cancelAnimationFrame(this.motionFrame);
    this.viewport.dispose();
    if (this.statusTimer) window.clearTimeout(this.statusTimer);
  }

  private template(): string {
    return `
      <div class="workstation-shell">
        <header class="topbar">
          <div class="brand-lockup"><div class="brand-mark" aria-hidden="true"><span></span><span></span><span></span></div><div><p class="eyebrow">ROBOTICS CONTROL SYSTEM</p><h1>KERNEL <span>//</span> 6-DOF</h1></div></div>
          <div class="topbar-meta"><div class="session-chip"><span class="status-dot online"></span><span>SIMULATION</span><strong>LOCAL / M-06</strong></div><button class="icon-button" data-action="help" aria-label="Operator help">?</button></div>
        </header>
        <main class="workspace-grid">
          <aside class="control-rail panel-surface">
            <div class="rail-heading"><div><p class="eyebrow">CONTROL DECK</p><h2>Manipulator</h2></div><span class="device-id">6 AXIS</span></div>
            <div class="mode-row"><span class="mode-indicator"></span><span>TEACH MODE</span><button class="mode-toggle" data-action="teach" aria-pressed="false"><span></span></button></div>
            <div class="rail-actions"><button class="button button-amber" data-action="home">HOME <kbd>H</kbd></button><button class="button button-quiet" data-action="reset">RESET <kbd>R</kbd></button></div>
            <nav class="panel-tabs" aria-label="Control panels">
              ${this.tabButton('joints', 'Joints', '01')}${this.tabButton('cartesian', 'Cartesian', '02')}${this.tabButton('matrix', 'Matrix', '03')}${this.tabButton('teach', 'Teach / Program', '04')}${this.tabButton('diagnostics', 'Diagnostics', '05')}
            </nav>
            <div class="panel-content" data-panel-content></div>
            <div class="rail-footer"><span class="signal-bars"><i></i><i></i><i></i><i></i></span><span>CONTROL LOOP <strong>60 Hz</strong></span><span class="muted">V1.0</span></div>
          </aside>
          <section class="viewport-panel panel-surface" aria-label="3D simulation viewport">
            <div class="viewport-toolbar"><div><p class="eyebrow">LIVE KINEMATICS / WORLD FRAME</p><h2>Workspace viewport</h2></div><div class="viewport-tools"><button class="tool-button active" data-camera="isometric">ISO</button><button class="tool-button" data-camera="front">FRONT</button><button class="tool-button" data-camera="top">TOP</button><button class="tool-button" data-camera="side">SIDE</button></div></div>
            <div class="viewport-stage" data-viewport><div class="viewport-overlay overlay-top-left"><span>WORLD / BASE</span></div><div class="viewport-overlay overlay-bottom-left"><span class="axis-key"><i class="axis-x"></i>X</span><span class="axis-key"><i class="axis-y"></i>Y</span><span class="axis-key"><i class="axis-z"></i>Z</span></div><div class="viewport-overlay overlay-bottom-right"><span>ORBIT <strong>ON</strong></span><span>ZOOM <strong>SCROLL</strong></span></div><div class="viewport-status"><span class="status-dot online"></span><span data-viewport-status>FK STREAM NOMINAL</span></div></div>
            <div class="viewport-footer"><div class="visibility-toggles"><label><input type="checkbox" data-visibility="grid" checked> GRID</label><label><input type="checkbox" data-visibility="axes" checked> AXES</label><label><input type="checkbox" data-visibility="frames" checked> FRAMES</label><label><input type="checkbox" data-visibility="trail" checked> TCP TRAIL</label></div><div class="viewport-source">SOURCE <strong>SIMULATION BACKEND</strong></div></div>
          </section>
          <aside class="telemetry-rail panel-surface">
            <div class="rail-heading"><div><p class="eyebrow">INSTRUMENTATION</p><h2>Telemetry</h2></div><span class="recording-dot">●</span></div>
            <section class="telemetry-section"><div class="section-label"><span>TCP POSE</span><span class="live-tag">LIVE</span></div><div class="metric-grid" data-tcp-metrics></div></section>
            <section class="telemetry-section"><div class="section-label"><span>JOINT STATE</span><span>DEG</span></div><div class="joint-load-list" data-joint-load></div></section>
            <section class="telemetry-section routine-section"><div class="section-label"><span>ROUTINE BUFFER</span><span class="live-tag" data-routine-progress>READY</span></div><div class="routine-list" data-routine-list></div><div class="routine-controls"><button class="button button-quiet" data-action="stop">STOP</button><button class="button button-quiet" data-action="pause">PAUSE</button><button class="button button-quiet" data-action="resume">RESUME</button><button class="button button-teal" data-action="run-routine">PLAY <span>▶</span></button></div></section>
            <div class="telemetry-foot"><span class="status-dot online"></span><span data-system-status>READY · NO FAULTS</span></div>
          </aside>
        </main>
        <footer class="statusbar"><div><span class="status-dot online"></span><strong>SIMULATION</strong><span class="divider"></span><span data-motion-state>IDLE</span></div><div><span>TCP XYZ <strong data-footer-tcp>—</strong></span><span class="divider"></span><span>LAST UPDATE <strong data-update-time>—</strong></span></div></footer>
        <div class="toast" data-toast role="status" aria-live="polite"></div>
      </div>`;
  }

  private tabButton(id: PanelId, label: string, number: string): string {
    return `<button class="panel-tab ${id === this.activePanel ? 'active' : ''}" data-panel="${id}"><span class="tab-number">${number}</span><span>${label}</span><span class="tab-chevron">›</span></button>`;
  }

  private bindEvents(): void {
    this.root.addEventListener('click', (event) => {
      const target = event.target as HTMLElement;
      const panel = target.closest<HTMLElement>('[data-panel]')?.dataset.panel as PanelId | undefined;
      if (panel) {
        this.activePanel = panel;
        this.renderPanel();
        this.root.querySelectorAll('[data-panel]').forEach((element) => element.classList.toggle('active', element.getAttribute('data-panel') === panel));
        return;
      }
      const action = target.closest<HTMLElement>('[data-action]')?.dataset.action;
      if (action) this.handleAction(action, target.closest<HTMLElement>('[data-pose-id]')?.dataset.poseId);
      const camera = target.closest<HTMLElement>('[data-camera]')?.dataset.camera as CameraPreset | undefined;
      if (camera) {
        this.viewport.setCameraPreset(camera);
        this.root.querySelectorAll('[data-camera]').forEach((element) => element.classList.toggle('active', element.getAttribute('data-camera') === camera));
      }
    });

    this.root.addEventListener('input', (event) => {
      const target = event.target as HTMLInputElement;
      if (target.dataset.joint) {
        const index = Number(target.dataset.joint);
        const value = Number(target.value) * DEG_TO_RAD;
        if (Number.isInteger(index) && Number.isFinite(value)) this.setJoint(index, value);
      }
      if (target.dataset.target) {
        this.syncTargetFromInputs();
      }
    });

    this.root.addEventListener('change', (event) => {
      const target = event.target as HTMLInputElement;
      const visibility = target.dataset.visibility as 'grid' | 'axes' | 'frames' | 'trail' | undefined;
      if (visibility) this.viewport.setReferenceVisibility(visibility, target.checked);
      if (target.dataset.import === 'routine' && target.files?.[0]) this.importRoutine(target.files[0]);
    });

    window.addEventListener('keydown', (event) => {
      if (event.target instanceof HTMLInputElement || event.target instanceof HTMLTextAreaElement) return;
      if (event.key.toLowerCase() === 'h') this.handleAction('home');
      if (event.key.toLowerCase() === 'r') this.handleAction('reset');
    });
  }

  private handleAction(action: string, poseId?: string): void {
    if (action === 'home') this.runToJoints(this.configuration.homePosition, 1.8);
    if (action === 'reset') this.reset();
    if (action === 'teach') this.toggleTeachMode();
    if (action === 'set-current') { this.targetPose = clonePose(this.fk.tcpPose); this.renderPanel(); this.setStatus('CURRENT TCP COPIED TO TARGET', 'info'); }
    if (action === 'solve-ik') this.solveTarget(false);
    if (action === 'move-ik') this.solveTarget(true);
    if (action === 'copy-matrix') this.copyMatrix();
    if (action === 'apply-matrix') this.applyMatrix();
    if (action === 'save-pose') this.savePose();
    if (action === 'load-pose' && poseId) { const pose = this.savedPoses.find((item) => item.id === poseId); if (pose) this.runToJoints(pose.jointAngles, pose.duration); }
    if (action === 'delete-pose' && poseId) { this.savedPoses = this.savedPoses.filter((item) => item.id !== poseId); this.renderPanel(); this.renderRoutineList(); }
    if (action === 'run-routine') this.runRoutine();
    if (action === 'stop') this.stopMotion();
    if (action === 'pause') this.pauseMotion();
    if (action === 'resume') this.resumeMotion();
    if (action === 'move-up' && poseId) this.movePose(poseId, -1);
    if (action === 'move-down' && poseId) this.movePose(poseId, 1);
    if (action === 'export-routine') this.exportRoutine();
    if (action === 'import-routine') this.root.querySelector<HTMLInputElement>('[data-import="routine"]')?.click();
    if (action === 'clear-path') { this.path = [this.fk.tcpPose.position]; this.renderScene(); this.setStatus('TCP PATH CLEARED', 'info'); }
    if (action === 'help') this.setStatus('H = HOME · R = RESET · drag TCP target in TEACH mode · all values come from FK', 'info');
  }

  private renderAll(): void {
    this.renderPanel();
    this.renderTelemetry();
    this.renderRoutineList();
    this.renderScene();
  }

  private renderPanel(): void {
    const host = this.root.querySelector<HTMLElement>('[data-panel-content]');
    if (!host) return;
    const panels: Record<PanelId, () => string> = {
      joints: () => this.jointsPanel(),
      cartesian: () => this.cartesianPanel(),
      matrix: () => this.matrixPanel(),
      teach: () => this.teachPanel(),
      diagnostics: () => this.diagnosticsPanel()
    };
    host.innerHTML = panels[this.activePanel]();
  }

  private jointsPanel(): string {
    return `<div class="panel-intro"><span class="eyebrow">JOINT POSITION CONTROL</span><p>Radians internally · degrees at the operator boundary. Limits are enforced before FK.</p></div><div class="joint-editor">${this.joints.map((joint, index) => {
      const limit = this.configuration.jointLimits[index];
      const value = joint * RAD_TO_DEG;
      return `<div class="joint-row"><div class="joint-row-top"><label for="joint-${index}"><span class="joint-index">J${index + 1}</span>${['BASE', 'SHOULDER', 'ELBOW', 'WRIST ROLL', 'WRIST PITCH', 'WRIST 3 / TOOL ROLL'][index]}</label><div class="joint-value"><input id="joint-${index}" type="number" step="0.1" min="${limit.minPosition * RAD_TO_DEG}" max="${limit.maxPosition * RAD_TO_DEG}" data-joint="${index}" value="${value.toFixed(1)}" aria-label="J${index + 1} angle in degrees"><span>°</span></div></div><input class="joint-range" type="range" min="${limit.minPosition * RAD_TO_DEG}" max="${limit.maxPosition * RAD_TO_DEG}" step="0.1" data-joint="${index}" value="${value}" aria-label="J${index + 1} slider"><div class="limit-labels"><span>${signed(limit.minPosition * RAD_TO_DEG, 0)}°</span><span>${signed(limit.maxPosition * RAD_TO_DEG, 0)}°</span></div></div>`;
    }).join('')}</div><div class="panel-note"><span class="note-icon">i</span><span>Commands flow through joint limits → RobotState → forward kinematics → renderer.</span></div>`;
  }

  private cartesianPanel(): string {
    const values = poseToUi(this.targetPose);
    const labels = ['X', 'Y', 'Z', 'ROLL', 'PITCH', 'YAW'];
    return `<div class="panel-intro"><span class="eyebrow">TCP POSE TARGET</span><p>XYZ is millimetres. Orientation is intrinsic ZYX yaw-pitch-roll, shown as R/P/Y.</p></div><div class="cartesian-grid">${labels.map((label, index) => `<label class="telemetry-input"><span>${label}</span><div><input type="number" step="${index > 2 ? '0.1' : '1'}" value="${fixed(values[index] ?? 0, index > 2 ? 2 : 1)}" data-target="${index}" aria-label="TCP ${label}"><em>${index > 2 ? '°' : 'mm'}</em></div></label>`).join('')}</div><div class="panel-action-row"><button class="button button-quiet" data-action="set-current">SET CURRENT</button><button class="button button-teal" data-action="solve-ik">SOLVE IK</button><button class="button button-amber" data-action="move-ik">MOVE ROBOT</button></div><div class="ik-readout ${this.lastIkText.startsWith('IK SOLVED') ? 'good' : ''}">${this.lastIkText}</div>`;
  }

  private matrixPanel(): string {
    const rows = matrixRows(this.fk.tcpTransform.matrix);
    return `<div class="panel-intro"><span class="eyebrow">HOMOGENEOUS TRANSFORM</span><p>T<sub>0→TCP</sub> · row-major · current matrix is derived from FK.</p></div><div class="matrix-wrap"><table class="matrix-table" aria-label="Current TCP transformation matrix"><tbody>${rows.map((row, rowIndex) => `<tr>${row.map((value, columnIndex) => `<td class="${columnIndex === 3 && rowIndex < 3 ? 'translation-cell' : ''}">${fixed(value, 5)}</td>`).join('')}</tr>`).join('')}</tbody></table></div><label class="matrix-input-label">TARGET MATRIX<textarea data-matrix-target aria-label="Target homogeneous transformation matrix">${this.fk.tcpTransform.matrix.map((value) => fixed(value, 6)).join(' ')}</textarea></label><div class="panel-action-row"><button class="button button-quiet" data-action="copy-matrix">COPY CURRENT</button><button class="button button-teal" data-action="apply-matrix">APPLY + SOLVE</button></div>`;
  }

  private teachPanel(): string {
    return `<div class="panel-intro"><span class="eyebrow">TEACH & REPEAT</span><p>Attach the amber target gizmo to move the TCP. Converged IK updates the same joint vector rendered in the viewport.</p></div><div class="teach-card ${this.teachMode ? 'enabled' : ''}"><div class="teach-card-heading"><span class="gizmo-icon">✣</span><div><strong>TCP TARGET GIZMO</strong><small>${this.teachMode ? 'ATTACHED / WORLD TRANSLATE' : 'DETACHED'}</small></div></div><button class="button ${this.teachMode ? 'button-amber' : 'button-teal'} full-width" data-action="teach">${this.teachMode ? 'DETACH GIZMO' : 'ATTACH GIZMO'}</button></div><div class="save-pose-row"><input data-pose-name placeholder="Pose name" value=""><button class="button button-quiet" data-action="save-pose">SAVE POSE</button></div><div class="routine-toolbar"><input data-routine-name value="Pick and Place Demo" aria-label="Routine name"><label class="loop-toggle"><input type="checkbox" data-loop checked> LOOP</label><button class="mini-button" data-action="export-routine">EXPORT</button><button class="mini-button" data-action="import-routine">IMPORT</button><input type="file" hidden data-import="routine" accept="application/json"></div><div class="panel-note"><span class="note-icon">i</span><span>Each saved pose contains q, TCP pose, duration, and can be reordered for playback.</span></div>${this.poseListMarkup()}`;
  }

  private poseListMarkup(): string {
    if (this.savedPoses.length === 0) return '<div class="program-empty">NO SAVED POSES</div>';
    return `<div class="pose-list">${this.savedPoses.map((pose, index) => `<div class="pose-row" data-pose-id="${pose.id}"><span class="pose-number">${String(index + 1).padStart(2, '0')}</span><div><strong>${pose.name}</strong><small>${pose.duration.toFixed(1)} s · ${pose.jointAngles.map((value) => (value * RAD_TO_DEG).toFixed(0)).join(' / ')}°</small></div><div class="pose-actions"><button class="icon-button small" data-action="load-pose" data-pose-id="${pose.id}" aria-label="Move to ${pose.name}">▶</button><button class="icon-button small" data-action="move-up" data-pose-id="${pose.id}" aria-label="Move up">↑</button><button class="icon-button small" data-action="move-down" data-pose-id="${pose.id}" aria-label="Move down">↓</button><button class="icon-button small danger" data-action="delete-pose" data-pose-id="${pose.id}" aria-label="Delete ${pose.name}">×</button></div></div>`).join('')}</div>`;
  }

  private diagnosticsPanel(): string {
    const jacobian = geometricJacobian(this.configuration, this.joints);
    const maxUtilization = this.joints.reduce((maximum, joint, index) => Math.max(maximum, Math.abs(joint / this.configuration.jointLimits[index].maxPosition)), 0);
    return `<div class="panel-intro"><span class="eyebrow">KINEMATICS DIAGNOSTICS</span><p>All telemetry below is calculated from the authoritative RobotState and FK result.</p></div><div class="diagnostic-list"><div><span>MOTION STATE</span><strong>${this.motionState}</strong></div><div><span>JOINT LIMITS</span><strong class="good">ENFORCED</strong></div><div><span>MAX LIMIT UTILIZATION</span><strong>${(maxUtilization * 100).toFixed(1)}%</strong></div><div><span>IK STATUS</span><strong>${this.lastIkText.split(' · ')[0]}</strong></div><div><span>PATH SAMPLES</span><strong>${this.path.length}</strong></div></div><div class="q-vector"><span>q [rad]</span><code>[${this.joints.map((value) => value.toFixed(5)).join(', ')}]</code></div><div class="jacobian-label">GEOMETRIC JACOBIAN · 6×6</div><div class="jacobian-grid">${jacobian.flatMap((row) => row).map((value) => `<span>${fixed(value, 3)}</span>`).join('')}</div><button class="button button-quiet full-width" data-action="clear-path">CLEAR TCP PATH</button>`;
  }

  private renderTelemetry(): void {
    const tcpHost = this.root.querySelector<HTMLElement>('[data-tcp-metrics]');
    if (tcpHost) {
      const values = [...this.fk.tcpPose.position.map((value) => value * 1000), this.fk.tcpPose.rpy.roll * RAD_TO_DEG, this.fk.tcpPose.rpy.pitch * RAD_TO_DEG, this.fk.tcpPose.rpy.yaw * RAD_TO_DEG];
      tcpHost.innerHTML = [['X', values[0], 'mm'], ['Y', values[1], 'mm'], ['Z', values[2], 'mm'], ['R', values[3], '°'], ['P', values[4], '°'], ['Y', values[5], '°']].map(([label, value, unit]) => `<div class="metric-cell"><span>${label}</span><strong>${fixed(Number(value), unit === '°' ? 1 : 1)}</strong><small>${unit}</small></div>`).join('');
    }
    const loadHost = this.root.querySelector<HTMLElement>('[data-joint-load]');
    if (loadHost) loadHost.innerHTML = this.joints.map((joint, index) => {
      const limit = this.configuration.jointLimits[index];
      const ratio = Math.min(1, Math.abs(joint / limit.maxPosition));
      return `<div class="load-row"><span>J${index + 1}</span><div class="load-track"><i style="width:${ratio * 100}%"></i></div><strong>${signed(joint * RAD_TO_DEG, 0)}°</strong></div>`;
    }).join('');
    const footerTcp = this.root.querySelector<HTMLElement>('[data-footer-tcp]');
    if (footerTcp) footerTcp.textContent = this.fk.tcpPose.position.map((value) => `${fixed(value * 1000, 1)}`).join(' / ');
    const updateTime = this.root.querySelector<HTMLElement>('[data-update-time]');
    if (updateTime) updateTime.textContent = new Date().toLocaleTimeString([], { hour12: false });
    const motion = this.root.querySelector<HTMLElement>('[data-motion-state]');
    if (motion) motion.textContent = this.motionState;
    const system = this.root.querySelector<HTMLElement>('[data-system-status]');
    if (system) system.textContent = this.motionState === 'ERROR' ? 'FAULT · CHECK IK' : this.motionState === 'MOVING' ? 'MOTION ACTIVE' : 'READY · NO FAULTS';
    const progress = this.root.querySelector<HTMLElement>('[data-routine-progress]');
    if (progress) progress.textContent = this.motionSequence.length ? `${Math.min(this.motionSequenceIndex + 1, this.motionSequence.length)} / ${this.motionSequence.length}` : 'READY';
  }

  private renderRoutineList(): void {
    const host = this.root.querySelector<HTMLElement>('[data-routine-list]');
    if (host) host.innerHTML = this.savedPoses.length ? this.savedPoses.map((pose, index) => `<div class="routine-summary"><span>${String(index + 1).padStart(2, '0')}</span><strong>${pose.name}</strong><small>${pose.duration.toFixed(1)}s</small></div>`).join('') : '<div class="routine-empty">NO POSES · TEACH ONE</div>';
  }

  private renderScene(): void {
    this.viewport.setRobotKinematics(
      this.fk.jointFramesBefore.map((transform) => matrixArray(transform.matrix)),
      this.fk.jointOrigins,
      matrixArray(this.fk.tcpTransform.matrix),
      this.joints
    );
    this.viewport.setTrail(this.path);
    this.viewport.setTeachTarget(matrixArray(transformFromPose(this.targetPose).matrix));
  }

  private setJoint(index: number, value: number): void {
    if (index < 0 || index >= 6) return;
    this.stopMotion(false);
    const next = [...this.joints] as number[];
    next[index] = value;
    this.applyJoints(clampToJointLimits(this.configuration, next as unknown as JointVector), true);
  }

  private applyJoints(next: JointVector, addPath: boolean): void {
    if (next.some((value) => !Number.isFinite(value))) {
      this.motionState = 'ERROR';
      this.setStatus('INVALID JOINT STATE REJECTED', 'error');
      return;
    }
    const previous = this.fk.tcpPose.position;
    this.joints = next;
    this.motionState = 'IDLE';
    this.fk = forwardKinematics(this.configuration, next);
    const current = this.fk.tcpPose.position;
    if (addPath && Math.hypot(current[0] - previous[0], current[1] - previous[1], current[2] - previous[2]) > 0.001) this.path = [...this.path, current].slice(-320);
    this.executor.reset(next, performance.now() / 1000);
    this.targetPose = this.teachMode ? this.targetPose : clonePose(this.fk.tcpPose);
    this.renderScene();
    this.renderTelemetry();
    if (this.activePanel !== 'joints') this.renderPanel();
  }

  private runToJoints(target: JointVector, requestedDuration: number): void {
    const safeTarget = clampToJointLimits(this.configuration, target);
    this.currentMotionTarget = safeTarget;
    if (!this.teachMode) this.targetPose = poseForJoints(this.configuration, safeTarget);
    const trajectory = createQuinticTrajectory(this.joints, safeTarget, this.maxVelocities, requestedDuration);
    cancelAnimationFrame(this.motionFrame);
    const start = performance.now() / 1000;
    this.executor.reset(this.joints, start);
    this.executor.load(trajectory, start);
    this.motionState = 'MOVING';
    this.motionEndTime = start + trajectory.totalDuration;
    const tick = (timestamp: number) => {
      const seconds = timestamp / 1000;
      const state = this.executor.advanceTo(Math.max(seconds, start));
      this.applyJointsWithoutReset(state.jointPositions, true);
      if (seconds < this.motionEndTime - 1e-5) {
        this.motionFrame = requestAnimationFrame(tick);
      } else {
        this.applyJointsWithoutReset(safeTarget, true);
        this.motionState = 'IDLE';
        this.motionFrame = 0;
        this.finishRoutineStep();
        this.renderAll();
      }
    };
    this.motionFrame = requestAnimationFrame(tick);
    this.renderTelemetry();
  }

  private applyJointsWithoutReset(next: JointVector, addPath: boolean): void {
    const previous = this.fk.tcpPose.position;
    this.joints = next;
    this.fk = forwardKinematics(this.configuration, next);
    const current = this.fk.tcpPose.position;
    if (addPath && Math.hypot(current[0] - previous[0], current[1] - previous[1], current[2] - previous[2]) > 0.0004) this.path = [...this.path, current].slice(-320);
    this.renderScene();
    this.renderTelemetry();
  }

  private solveTarget(move: boolean): void {
    const result = solveDampedLeastSquaresIk(this.configuration, this.targetPose, this.joints, { ...DEFAULT_IK_OPTIONS, maxIterations: move ? 180 : 100 });
    if (!result.success) {
      this.lastIkText = `IK FAILED · ${result.code} · pos ${(result.positionError * 1000).toFixed(2)} mm · ori ${(result.orientationError * RAD_TO_DEG).toFixed(2)}°`;
      this.motionState = 'ERROR';
      this.setStatus(result.message, 'error');
      this.renderPanel();
      this.renderTelemetry();
      return;
    }
    this.lastIkText = `IK SOLVED · ${result.iterations} iterations · pos ${(result.positionError * 1000).toFixed(2)} mm · ori ${(result.orientationError * RAD_TO_DEG).toFixed(2)}°`;
    this.motionState = 'IDLE';
    if (move) this.runToJoints(result.jointPositions, 0.8);
    this.renderPanel();
    this.setStatus(move ? 'CARTESIAN TARGET ACCEPTED · TRAJECTORY STARTED' : this.lastIkText, 'success');
  }

  private handleTeachTransform(transform: TeachTransform): void {
    if (!this.teachMode) return;
    this.targetPose = { ...this.targetPose, position: [...transform.position] as Pose['position'] };
    const result = solveDampedLeastSquaresIk(this.configuration, this.targetPose, this.joints, { maxIterations: 24, maxStep: 0.1, positionTolerance: 2e-4, orientationTolerance: 2e-3 });
    if (result.success) {
      this.lastIkText = `IK SOLVED · ${result.iterations} iterations · drag target`;
      this.applyJointsWithoutReset(result.jointPositions, true);
    } else {
      this.lastIkText = `IK TARGET UNREACHABLE · ${result.code}`;
      this.setStatus('TARGET UNREACHABLE · LAST VALID JOINT STATE PRESERVED', 'warning');
      this.renderPanel();
    }
  }

  private toggleTeachMode(): void {
    this.teachMode = !this.teachMode;
    this.viewport.setTeachMode(this.teachMode);
    if (this.teachMode) this.targetPose = clonePose(this.fk.tcpPose);
    const toggle = this.root.querySelector<HTMLElement>('.mode-toggle');
    toggle?.classList.toggle('on', this.teachMode);
    toggle?.setAttribute('aria-pressed', String(this.teachMode));
    this.renderPanel();
    this.setStatus(this.teachMode ? 'TEACH MODE ENABLED · DRAG AMBER TCP TARGET' : 'TEACH MODE DISABLED', 'info');
  }

  private syncTargetFromInputs(): void {
    const values = Array.from(this.root.querySelectorAll<HTMLInputElement>('[data-target]')).sort((a, b) => Number(a.dataset.target) - Number(b.dataset.target)).map((input) => Number(input.value));
    if (values.length !== 6 || values.some((value) => !Number.isFinite(value))) return;
    this.targetPose = poseFromUi(values);
  }

  private applyMatrix(): void {
    const input = this.root.querySelector<HTMLTextAreaElement>('[data-matrix-target]');
    if (!input) return;
    const values = input.value.trim().split(/[\s,]+/).map(Number);
    if (values.length !== 16 || values.some((value) => !Number.isFinite(value)) || Math.abs(values[12]) > 1e-7 || Math.abs(values[13]) > 1e-7 || Math.abs(values[14]) > 1e-7 || Math.abs(values[15] - 1) > 1e-7) {
      this.setStatus('INVALID HOMOGENEOUS MATRIX', 'error');
      return;
    }
    const rotation = [values[0], values[1], values[2], values[4], values[5], values[6], values[8], values[9], values[10]];
    const row = (index: number) => [rotation[index * 3], rotation[index * 3 + 1], rotation[index * 3 + 2]];
    const dot = (a: number[], b: number[]) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    const determinant = rotation[0] * (rotation[4] * rotation[8] - rotation[5] * rotation[7]) - rotation[1] * (rotation[3] * rotation[8] - rotation[5] * rotation[6]) + rotation[2] * (rotation[3] * rotation[7] - rotation[4] * rotation[6]);
    if (Math.abs(Math.hypot(...row(0)) - 1) > 1e-3 || Math.abs(Math.hypot(...row(1)) - 1) > 1e-3 || Math.abs(Math.hypot(...row(2)) - 1) > 1e-3 || Math.abs(dot(row(0), row(1))) > 1e-3 || Math.abs(dot(row(0), row(2))) > 1e-3 || Math.abs(dot(row(1), row(2))) > 1e-3 || determinant < 0.99) {
      this.setStatus('INVALID ROTATION MATRIX · ROWS MUST BE ORTHONORMAL', 'error');
      return;
    }
    this.targetPose = poseFromTransform({ matrix: values as unknown as Matrix4Array });
    this.solveTarget(true);
  }

  private copyMatrix(): void {
    const text = this.fk.tcpTransform.matrix.map((value) => value.toFixed(8)).join(' ');
    void navigator.clipboard?.writeText(text);
    this.setStatus('CURRENT FK MATRIX COPIED', 'info');
  }

  private savePose(): void {
    const nameInput = this.root.querySelector<HTMLInputElement>('[data-pose-name]');
    const name = nameInput?.value.trim() || `POSE ${this.savedPoses.length + 1}`;
    const durationInput = this.root.querySelector<HTMLInputElement>('[data-pose-duration]');
    const duration = durationInput ? Math.max(0.1, Number(durationInput.value) || 1.5) : 1.5;
    const pose: SavedPose = { id: idForPose(), name, jointAngles: this.joints, tcpPose: clonePose(this.fk.tcpPose), duration };
    this.savedPoses = [...this.savedPoses, pose];
    if (nameInput) nameInput.value = '';
    this.renderPanel();
    this.renderRoutineList();
    this.setStatus(`POSE SAVED · ${name}`, 'success');
  }

  private movePose(poseId: string, delta: number): void {
    const index = this.savedPoses.findIndex((pose) => pose.id === poseId);
    const nextIndex = index + delta;
    if (index < 0 || nextIndex < 0 || nextIndex >= this.savedPoses.length) return;
    const next = [...this.savedPoses];
    [next[index], next[nextIndex]] = [next[nextIndex], next[index]];
    this.savedPoses = next;
    this.renderPanel();
    this.renderRoutineList();
  }

  private runRoutine(): void {
    if (this.savedPoses.length === 0) {
      this.setStatus('ROUTINE EMPTY · SAVE A POSE FIRST', 'warning');
      return;
    }
    this.motionSequence = [...this.savedPoses];
    this.motionSequenceIndex = 0;
    this.motionLoop = this.root.querySelector<HTMLInputElement>('[data-loop]')?.checked ?? true;
    this.runToJoints(this.motionSequence[0].jointAngles, this.motionSequence[0].duration);
    this.setStatus(`ROUTINE STARTED · ${this.motionSequence[0].name}`, 'success');
  }

  private finishRoutineStep(): void {
    if (this.motionSequence.length === 0) return;
    this.motionSequenceIndex += 1;
    if (this.motionSequenceIndex >= this.motionSequence.length) {
      if (this.motionLoop) {
        this.motionSequenceIndex = 0;
        this.runToJoints(this.motionSequence[0].jointAngles, this.motionSequence[0].duration);
      } else {
        this.motionSequence = [];
      }
    } else {
      const pose = this.motionSequence[this.motionSequenceIndex];
      this.runToJoints(pose.jointAngles, pose.duration);
    }
  }

  private stopMotion(showStatus = true): void {
    cancelAnimationFrame(this.motionFrame);
    this.motionFrame = 0;
    this.motionSequence = [];
    this.motionState = 'STOPPED';
    this.currentMotionTarget = null;
    this.executor.reset(this.joints, performance.now() / 1000);
    if (showStatus) this.setStatus('MOTION STOPPED · CURRENT VALID STATE HELD', 'info');
    this.renderTelemetry();
  }

  private pauseMotion(): void {
    if (this.motionState !== 'MOVING') return;
    cancelAnimationFrame(this.motionFrame);
    this.motionFrame = 0;
    this.motionState = 'PAUSED';
    this.setStatus('MOTION PAUSED', 'info');
    this.renderTelemetry();
  }

  private resumeMotion(): void {
    if (this.motionState !== 'PAUSED') return;
    this.motionState = 'MOVING';
    this.setStatus('MOTION RESUMED', 'success');
    this.runToJoints(this.currentMotionTarget ?? this.motionSequence[this.motionSequenceIndex]?.jointAngles ?? this.joints, 0.8);
  }

  private reset(): void {
    this.stopMotion(false);
    this.joints = this.configuration.homePosition;
    this.fk = forwardKinematics(this.configuration, this.joints);
    this.targetPose = clonePose(this.fk.tcpPose);
    this.path = [this.fk.tcpPose.position];
    this.motionState = 'IDLE';
    this.lastIkText = 'No IK solve yet';
    this.renderAll();
    this.setStatus('SIMULATION RESET · TRANSIENT STATE CLEARED', 'success');
  }

  private exportRoutine(): void {
    const name = this.root.querySelector<HTMLInputElement>('[data-routine-name]')?.value.trim() || 'Pick and Place Demo';
    const routine: Routine = { version: 1, name, poses: this.savedPoses, loop: this.motionLoop };
    const blob = new Blob([serializeRoutine(routine)], { type: 'application/json' });
    const url = URL.createObjectURL(blob);
    const link = document.createElement('a');
    link.href = url;
    link.download = `${name.toLowerCase().replace(/[^a-z0-9]+/g, '-')}.json`;
    link.click();
    URL.revokeObjectURL(url);
    this.setStatus('ROUTINE EXPORTED AS JSON', 'success');
  }

  private async importRoutine(file: File): Promise<void> {
    const result = deserializeRoutine(await file.text());
    if (!result.valid) {
      this.setStatus(`INVALID ROUTINE FILE · ${result.message}`, 'error');
      return;
    }
    this.savedPoses = [...result.routine.poses];
    const routineName = this.root.querySelector<HTMLInputElement>('[data-routine-name]');
    if (routineName) routineName.value = result.routine.name;
    this.renderAll();
    this.setStatus(`ROUTINE IMPORTED · ${result.routine.name}`, 'success');
  }

  private createDemoPoses(): SavedPose[] {
    const demoJoints: JointVector[] = [
      this.configuration.homePosition,
      [0.16, -1.15, 1.35, -1.2, -1.45, 0.1],
      [-0.42, -0.92, 1.12, -1.05, -1.35, 0.25],
      this.configuration.homePosition
    ];
    const names = ['HOME', 'APPROACH PICK', 'PLACE', 'HOME'];
    const durations = [1.8, 1.5, 1.4, 1.8];
    return demoJoints.map((jointAngles, index) => ({ id: `demo-${index}`, name: names[index] ?? `POSE ${index + 1}`, jointAngles, tcpPose: poseForJoints(this.configuration, jointAngles), duration: durations[index] ?? 1.5 }));
  }

  private setStatus(message: string, tone: 'info' | 'success' | 'warning' | 'error'): void {
    const toast = this.root.querySelector<HTMLElement>('[data-toast]');
    if (toast) {
      toast.textContent = message;
      toast.dataset.tone = tone;
      toast.classList.add('visible');
      if (this.statusTimer) window.clearTimeout(this.statusTimer);
      this.statusTimer = window.setTimeout(() => toast.classList.remove('visible'), 3600);
    }
  }
}
