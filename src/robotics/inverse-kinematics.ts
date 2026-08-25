import { clampToJointLimits, isWithinJointLimits } from "./config";
import { geometricJacobian, forwardKinematics } from "./kinematics";
import { isFiniteVector, orientationErrorVector, rotationFromMatrix4, subtract3, transformFromPose, vector6Norm } from "./math";
import { IK_FAILURE_CODE } from "./types";
import type { IkFailure, IkOptions, IkResult, JointVector, Matrix3, Pose, RobotConfiguration, Vector3, Vector6 } from "./types";

export const DEFAULT_IK_OPTIONS: IkOptions = {
  maxIterations: 160,
  positionTolerance: 1e-5,
  orientationTolerance: 1e-5,
  positionWeight: 1,
  orientationWeight: 0.35,
  damping: 0.035,
  stepScale: 1,
  maxStep: 0.2
};

function isFinitePose(pose: Pose): boolean {
  return isFiniteVector(pose.position) && Number.isFinite(pose.rpy.roll) && Number.isFinite(pose.rpy.pitch) && Number.isFinite(pose.rpy.yaw);
}

function multiplyByTranspose(matrix: readonly Vector6[]): number[][] {
  const product: number[][] = [];
  for (let row = 0; row < 6; row += 1) {
    product[row] = [];
    for (let column = 0; column < 6; column += 1) {
      let value = 0;
      for (let index = 0; index < 6; index += 1) value += matrix[row][index] * matrix[column][index];
      product[row][column] = value;
    }
  }
  return product;
}

function transposeMultiplyVector(matrix: readonly Vector6[], value: Vector6): Vector6 {
  const result = [0, 0, 0, 0, 0, 0];
  for (let column = 0; column < 6; column += 1) {
    for (let row = 0; row < 6; row += 1) result[column] += matrix[row][column] * value[row];
  }
  return result as unknown as Vector6;
}

function solveLinearSystem(matrix: number[][], rightHandSide: Vector6): Vector6 | undefined {
  const augmented = matrix.map((row, index) => [...row, rightHandSide[index]]);
  for (let pivot = 0; pivot < 6; pivot += 1) {
    let pivotRow = pivot;
    for (let row = pivot + 1; row < 6; row += 1) {
      if (Math.abs(augmented[row][pivot]) > Math.abs(augmented[pivotRow][pivot])) pivotRow = row;
    }
    if (Math.abs(augmented[pivotRow][pivot]) < 1e-12) return undefined;
    [augmented[pivot], augmented[pivotRow]] = [augmented[pivotRow], augmented[pivot]];
    const pivotValue = augmented[pivot][pivot];
    for (let column = pivot; column <= 6; column += 1) augmented[pivot][column] /= pivotValue;
    for (let row = 0; row < 6; row += 1) {
      if (row === pivot) continue;
      const factor = augmented[row][pivot];
      for (let column = pivot; column <= 6; column += 1) augmented[row][column] -= factor * augmented[pivot][column];
    }
  }
  return [augmented[0][6], augmented[1][6], augmented[2][6], augmented[3][6], augmented[4][6], augmented[5][6]];
}

function errorVector(current: Vector3, target: Vector3, orientation: Vector3, settings: IkOptions): { vector: Vector6; position: number; orientation: number } {
  const positionDelta = subtract3(target, current);
  return {
    vector: [
      positionDelta[0] * settings.positionWeight,
      positionDelta[1] * settings.positionWeight,
      positionDelta[2] * settings.positionWeight,
      orientation[0] * settings.orientationWeight,
      orientation[1] * settings.orientationWeight,
      orientation[2] * settings.orientationWeight
    ],
    position: vector6Norm([positionDelta[0], positionDelta[1], positionDelta[2], 0, 0, 0]),
    orientation: vector6Norm([0, 0, 0, orientation[0], orientation[1], orientation[2]])
  };
}

function failure(code: IkFailure["code"], message: string, joints: JointVector, iterations: number, positionError: number, orientationError: number): IkFailure {
  return { success: false, code, message, jointPositions: joints, iterations, positionError, orientationError };
}

export function solveDampedLeastSquaresIk(
  configuration: RobotConfiguration,
  target: Pose,
  initialPosition: JointVector = configuration.homePosition,
  options: Partial<IkOptions> = {}
): IkResult {
  const safeInitial = isFiniteVector(initialPosition) && initialPosition.length === 6 ? initialPosition : configuration.homePosition;
  if (!isFinitePose(target) || !isFiniteVector(initialPosition) || initialPosition.length !== 6) {
    return failure(IK_FAILURE_CODE.INVALID_INPUT, "Target pose and initial joint position must be finite six-dimensional values.", safeInitial, 0, Number.POSITIVE_INFINITY, Number.POSITIVE_INFINITY);
  }
  const settings: IkOptions = { ...DEFAULT_IK_OPTIONS, ...options };
  if (settings.maxIterations <= 0 || settings.damping <= 0 || settings.stepScale <= 0 || settings.maxStep <= 0 || settings.positionWeight <= 0 || settings.orientationWeight <= 0) {
    return failure(IK_FAILURE_CODE.INVALID_INPUT, "IK iteration, damping, weights, and step settings must be positive.", clampToJointLimits(configuration, initialPosition), 0, Number.POSITIVE_INFINITY, Number.POSITIVE_INFINITY);
  }

  const targetRotation = rotationFromMatrix4(transformFromPose(target).matrix);
  let joints = clampToJointLimits(configuration, initialPosition);
  let lastPositionError = Number.POSITIVE_INFINITY;
  let lastOrientationError = Number.POSITIVE_INFINITY;
  let touchedLimit = false;

  for (let iteration = 0; iteration <= settings.maxIterations; iteration += 1) {
    const current = forwardKinematics(configuration, joints);
    const orientation = orientationErrorVector(rotationFromMatrix4(current.tcpTransform.matrix), targetRotation);
    const error = errorVector(current.tcpPose.position, target.position, orientation, settings);
    lastPositionError = error.position;
    lastOrientationError = error.orientation;
    if (error.position <= settings.positionTolerance && error.orientation <= settings.orientationTolerance) {
      return { success: true, jointPositions: joints, iterations: iteration, positionError: error.position, orientationError: error.orientation };
    }
    if (iteration === settings.maxIterations) break;

    const jacobian = geometricJacobian(configuration, joints);
    const damped = multiplyByTranspose(jacobian).map((row, rowIndex) => row.map((value, columnIndex) => value + (rowIndex === columnIndex ? settings.damping ** 2 : 0)));
    const taskStep = solveLinearSystem(damped, error.vector);
    if (taskStep === undefined || !isFiniteVector(taskStep)) {
      return failure(IK_FAILURE_CODE.SINGULAR, "The damped Jacobian system could not be solved.", joints, iteration, error.position, error.orientation);
    }

    // Δq = Jᵀ(JJᵀ + λ²I)⁻¹e. The linear solve produces a task-space vector;
    // multiplying by Jᵀ is what turns it into a six-joint update.
    const jointStep = transposeMultiplyVector(jacobian, taskStep);
    const step = jointStep.map((value) => Math.max(-settings.maxStep, Math.min(settings.maxStep, value * settings.stepScale))) as unknown as JointVector;
    const unclamped = joints.map((joint, index) => joint + step[index]) as unknown as JointVector;
    const next = clampToJointLimits(configuration, unclamped);
    touchedLimit = touchedLimit || !isWithinJointLimits(configuration, unclamped);
    if (next.every((joint, index) => Math.abs(joint - joints[index]) < 1e-12)) {
      return failure(IK_FAILURE_CODE.LIMIT_REACHED, "IK cannot make progress without violating a joint limit.", joints, iteration, error.position, error.orientation);
    }
    joints = next;
  }

  const residualIsLarge = lastPositionError > 0.02 || lastOrientationError > 0.15;
  const code = touchedLimit ? IK_FAILURE_CODE.LIMIT_REACHED : residualIsLarge ? IK_FAILURE_CODE.UNREACHABLE : IK_FAILURE_CODE.MAX_ITERATIONS;
  const message = code === IK_FAILURE_CODE.LIMIT_REACHED
    ? "IK reached a joint limit before meeting the pose tolerances."
    : code === IK_FAILURE_CODE.UNREACHABLE
      ? "The requested pose remains outside the reachable workspace."
      : "IK reached the iteration limit before meeting the pose tolerances.";
  return failure(code, message, joints, settings.maxIterations, lastPositionError, lastOrientationError);
}

export function poseError(configuration: RobotConfiguration, joints: JointVector, target: Pose): { position: number; orientation: number } {
  const current = forwardKinematics(configuration, joints);
  const orientation = orientationErrorVector(rotationFromMatrix4(current.tcpTransform.matrix), rotationFromMatrix4(transformFromPose(target).matrix));
  const position = subtract3(target.position, current.tcpPose.position);
  return { position: vector6Norm([position[0], position[1], position[2], 0, 0, 0]), orientation: vector6Norm([0, 0, 0, orientation[0], orientation[1], orientation[2]]) };
}

export function rotationDistance(current: Matrix3, target: Matrix3): number {
  return vector6Norm([0, 0, 0, ...orientationErrorVector(current, target)]);
}
