import { forwardKinematics } from "../robotics/kinematics";
import { sampleJointTrajectory } from "../robotics/trajectories";
import type { JointTrajectory, JointVector, RobotConfiguration, RobotState } from "../robotics/types";

export interface MotionExecutor {
  load(trajectory: JointTrajectory, startTimestamp?: number): void;
  advanceTo(timestamp: number): RobotState;
  state(): RobotState;
  reset(joints?: JointVector, timestamp?: number): RobotState;
}

function createState(configuration: RobotConfiguration, joints: JointVector, velocities: JointVector, timestamp: number): RobotState {
  return {
    jointPositions: joints,
    jointVelocities: velocities,
    tcpPose: forwardKinematics(configuration, joints).tcpPose,
    timestamp
  };
}

export class DeterministicMotionExecutor implements MotionExecutor {
  private readonly configuration: RobotConfiguration;
  private currentState: RobotState;
  private activeTrajectory: JointTrajectory | null = null;
  private trajectoryStartTimestamp = 0;

  public constructor(configuration: RobotConfiguration, initialJoints = configuration.homePosition, initialTimestamp = 0) {
    if (!Number.isFinite(initialTimestamp)) throw new Error("Initial timestamp must be finite.");
    this.configuration = configuration;
    this.currentState = createState(configuration, initialJoints, [0, 0, 0, 0, 0, 0], initialTimestamp);
  }

  public load(trajectory: JointTrajectory, startTimestamp = this.currentState.timestamp): void {
    if (!Number.isFinite(startTimestamp)) throw new Error("Trajectory start timestamp must be finite.");
    if (startTimestamp < this.currentState.timestamp) throw new Error("Trajectory cannot start before the current state timestamp.");
    this.activeTrajectory = trajectory;
    this.trajectoryStartTimestamp = startTimestamp;
  }

  public advanceTo(timestamp: number): RobotState {
    if (!Number.isFinite(timestamp)) throw new Error("Timestamp must be finite.");
    if (timestamp < this.currentState.timestamp) throw new Error("Motion execution is deterministic and timestamps cannot move backwards.");
    if (this.activeTrajectory === null || timestamp < this.trajectoryStartTimestamp) return this.currentState;
    const elapsed = timestamp - this.trajectoryStartTimestamp;
    const sample = sampleJointTrajectory(this.activeTrajectory, elapsed);
    this.currentState = createState(this.configuration, sample.positions, sample.velocities, timestamp);
    return this.currentState;
  }

  public state(): RobotState {
    return this.currentState;
  }

  public reset(joints = this.configuration.homePosition, timestamp = 0): RobotState {
    if (!Number.isFinite(timestamp)) throw new Error("Reset timestamp must be finite.");
    this.activeTrajectory = null;
    this.trajectoryStartTimestamp = timestamp;
    this.currentState = createState(this.configuration, joints, [0, 0, 0, 0, 0, 0], timestamp);
    return this.currentState;
  }
}
