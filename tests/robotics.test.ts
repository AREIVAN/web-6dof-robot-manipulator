import { describe, expect, it } from "vitest";
import {
  DEFAULT_ROBOT_CONFIGURATION,
  createQuinticTrajectory,
  forwardKinematics,
  geometricJacobian,
  inverse4,
  multiply4,
  norm3,
  orientationErrorVector,
  requiredQuinticDuration,
  rotationFromMatrix4,
  rotationZyx,
  rpyFromRotation,
  sampleJointTrajectory,
  solveDampedLeastSquaresIk,
  transformFromPose,
  validateTrajectoryVelocityConstraints
} from "../src/robotics";
import type { JointVector, Matrix3, Pose } from "../src/robotics";

const configuration = DEFAULT_ROBOT_CONFIGURATION;
const sampleJoints: JointVector = [0.2, -0.5, 0.7, -0.8, 0.4, -0.2];
const EPS = 1e-6;

function closeToVector(actual: readonly number[], expected: readonly number[], tolerance: number): void {
  actual.forEach((value, index) => expect(value).toBeCloseTo(expected[index], Math.ceil(-Math.log10(tolerance))));
}

function rotationDifference(a: Matrix3, b: Matrix3): Matrix3 {
  return [
    b[0] - a[0], b[1] - a[1], b[2] - a[2],
    b[3] - a[3], b[4] - a[4], b[5] - a[5],
    b[6] - a[6], b[7] - a[7], b[8] - a[8]
  ];
}

describe("robotics kinematics", () => {
  it("inverts rigid transforms and round-trips nonsingular ZYX RPY", () => {
    const pose: Pose = { position: [0.4, -0.2, 0.7], rpy: { roll: 0.4, pitch: -0.5, yaw: 0.8 } };
    const transform = transformFromPose(pose);
    const product = multiply4(transform.matrix, inverse4(transform.matrix));
    product.forEach((value, index) => expect(value).toBeCloseTo(index % 5 === 0 ? 1 : 0, 8));
    const roundTrip = rpyFromRotation(rotationZyx(pose.rpy));
    expect(roundTrip.roll).toBeCloseTo(pose.rpy.roll, 8);
    expect(roundTrip.pitch).toBeCloseTo(pose.rpy.pitch, 8);
    expect(roundTrip.yaw).toBeCloseTo(pose.rpy.yaw, 8);
  });

  it("produces an explicit homogeneous transform with a rigid bottom row", () => {
    const result = forwardKinematics(configuration, sampleJoints);
    expect(result.tcpTransform.matrix.slice(12)).toEqual([0, 0, 0, 1]);
    expect(result.tcpTransform.matrix.every(Number.isFinite)).toBe(true);
    expect(result.jointAxes).toHaveLength(6);
    expect(result.jointOrigins).toHaveLength(6);
    expect(result.jointFramesBefore).toHaveLength(6);
    result.jointFramesBefore.forEach((frame, index) => {
      expect([frame.matrix[3], frame.matrix[7], frame.matrix[11]]).toEqual(result.jointOrigins[index]);
      expect([frame.matrix[2], frame.matrix[6], frame.matrix[10]]).toEqual(result.jointAxes[index]);
      expect(norm3(result.jointAxes[index])).toBeCloseTo(1, 10);
    });
  });

  it("keeps every revolute degree of freedom active in the FK chain", () => {
    const baseline = forwardKinematics(configuration, sampleJoints);
    for (let joint = 0; joint < 6; joint += 1) {
      const moved = [...sampleJoints] as number[];
      moved[joint] += 0.1;
      const movedResult = forwardKinematics(configuration, moved as unknown as JointVector);
      const orientationDelta = orientationErrorVector(
        rotationFromMatrix4(baseline.tcpTransform.matrix),
        rotationFromMatrix4(movedResult.tcpTransform.matrix)
      );
      expect(Math.sqrt(orientationDelta.reduce((sum, value) => sum + value ** 2, 0))).toBeGreaterThan(0.05);
    }
  });

  it("matches the geometric Jacobian linear rows by finite differences", () => {
    const jacobian = geometricJacobian(configuration, sampleJoints);
    const plus = [...sampleJoints] as number[];
    const minus = [...sampleJoints] as number[];
    const finiteDifference: number[][] = [[], [], []];
    for (let joint = 0; joint < 6; joint += 1) {
      plus[joint] += EPS;
      minus[joint] -= EPS;
      const plusPosition = forwardKinematics(configuration, plus as unknown as JointVector).tcpPose.position;
      const minusPosition = forwardKinematics(configuration, minus as unknown as JointVector).tcpPose.position;
      for (let row = 0; row < 3; row += 1) finiteDifference[row][joint] = (plusPosition[row] - minusPosition[row]) / (2 * EPS);
      plus[joint] -= EPS;
      minus[joint] += EPS;
    }
    for (let row = 0; row < 3; row += 1) closeToVector(finiteDifference[row], jacobian[row], 1e-5);
  });

  it("matches the geometric Jacobian angular rows by finite differences", () => {
    const jacobian = geometricJacobian(configuration, sampleJoints);
    const plus = [...sampleJoints] as number[];
    const minus = [...sampleJoints] as number[];
    for (let joint = 0; joint < 6; joint += 1) {
      plus[joint] += EPS;
      minus[joint] -= EPS;
      const plusRotation = rotationFromMatrix4(forwardKinematics(configuration, plus as unknown as JointVector).tcpTransform.matrix);
      const minusRotation = rotationFromMatrix4(forwardKinematics(configuration, minus as unknown as JointVector).tcpTransform.matrix);
      const angular = orientationErrorVector(minusRotation, plusRotation).map((component) => component / (2 * EPS));
      for (let row = 0; row < 3; row += 1) expect(angular[row]).toBeCloseTo(jacobian[row + 3][joint], 4);
      plus[joint] -= EPS;
      minus[joint] += EPS;
    }
  });

  it("solves a reachable FK-generated target within tolerances", () => {
    const targetJoints: JointVector = [0.1, -1.0, 1.1, -1.2, -1.0, 0.3];
    const target = forwardKinematics(configuration, targetJoints).tcpPose;
    const result = solveDampedLeastSquaresIk(configuration, target, configuration.homePosition, { maxIterations: 500 });
    expect(result.success).toBe(true);
    if (result.success) {
      const solvedPose = forwardKinematics(configuration, result.jointPositions).tcpPose;
      const positionError = Math.sqrt(solvedPose.position.reduce((sum, value, index) => sum + (value - target.position[index]) ** 2, 0));
      expect(positionError).toBeLessThan(1e-4);
      expect(result.orientationError).toBeLessThan(1e-4);
    }
  });

  it("returns structured failure for invalid IK input", () => {
    const invalidTarget: Pose = { position: [Number.NaN, 0, 0], rpy: { roll: 0, pitch: 0, yaw: 0 } };
    const result = solveDampedLeastSquaresIk(configuration, invalidTarget);
    expect(result.success).toBe(false);
    if (!result.success) expect(result.code).toBe("invalid_input");
  });
});

describe("trajectories", () => {
  const start: JointVector = [0, 0, 0, 0, 0, 0];
  const end: JointVector = [1, -0.5, 0.25, -1, 0.75, 0.1];
  const velocityLimits: JointVector = [1, 1, 1, 1, 1, 1];

  it("starts and ends at the requested joint positions with zero endpoint velocity", () => {
    const trajectory = createQuinticTrajectory(start, end, velocityLimits);
    const initial = sampleJointTrajectory(trajectory, 0);
    const terminal = sampleJointTrajectory(trajectory, trajectory.totalDuration);
    closeToVector(initial.positions, start, 1e-10);
    closeToVector(terminal.positions, end, 1e-10);
    closeToVector(initial.velocities, [0, 0, 0, 0, 0, 0], 1e-10);
    closeToVector(terminal.velocities, [0, 0, 0, 0, 0, 0], 1e-10);
  });

  it("selects a duration that respects velocity constraints", () => {
    expect(requiredQuinticDuration(start, end, velocityLimits)).toBeGreaterThanOrEqual(1.875);
    const trajectory = createQuinticTrajectory(start, end, velocityLimits);
    expect(validateTrajectoryVelocityConstraints(trajectory, velocityLimits)).toBe(true);
    for (let index = 0; index <= 100; index += 1) {
      const sample = sampleJointTrajectory(trajectory, trajectory.totalDuration * index / 100);
      sample.velocities.forEach((velocity, joint) => expect(Math.abs(velocity)).toBeLessThanOrEqual(velocityLimits[joint] + 1e-9));
    }
  });
});
