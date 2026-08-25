import { createQuinticTrajectory } from "../robotics/trajectories";
import type { JointVector, RobotConfiguration, RobotState } from "../robotics/types";
import { DeterministicMotionExecutor } from "./executor";

export interface RobotBackend {
  getJointState(): RobotState;
  sendJointTarget(target: JointVector, duration: number, timestamp: number): void;
  stop(timestamp: number): RobotState;
  home(timestamp: number): void;
}

export class SimulationBackend implements RobotBackend {
  private readonly executor: DeterministicMotionExecutor;
  private readonly configuration: RobotConfiguration;

  constructor(configuration: RobotConfiguration, initialTimestamp = 0) {
    this.configuration = configuration;
    this.executor = new DeterministicMotionExecutor(configuration, configuration.homePosition, initialTimestamp);
  }

  getJointState(): RobotState {
    return this.executor.state();
  }

  sendJointTarget(target: JointVector, duration: number, timestamp: number): void {
    const trajectory = createQuinticTrajectory(
      this.executor.state().jointPositions,
      target,
      this.configuration.jointLimits.map((limit) => limit.maxVelocity) as unknown as JointVector,
      duration
    );
    this.executor.load(trajectory, timestamp);
  }

  stop(timestamp: number): RobotState {
    const state = this.executor.advanceTo(timestamp);
    return this.executor.reset(state.jointPositions, timestamp);
  }

  home(timestamp: number): void {
    this.sendJointTarget(this.configuration.homePosition, 1.5, timestamp);
  }

  advanceTo(timestamp: number): RobotState {
    return this.executor.advanceTo(timestamp);
  }
}
