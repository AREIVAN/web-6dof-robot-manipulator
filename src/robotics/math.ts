import type { Matrix3, Matrix4, Pose, Rpy, Transform, Vector3, Vector6 } from "./types";

export const EPSILON = 1e-10;

export function vector3(x: number, y: number, z: number): Vector3 {
  return [x, y, z];
}

export function add3(a: Vector3, b: Vector3): Vector3 {
  return [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
}

export function subtract3(a: Vector3, b: Vector3): Vector3 {
  return [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
}

export function scale3(value: Vector3, scalar: number): Vector3 {
  return [value[0] * scalar, value[1] * scalar, value[2] * scalar];
}

export function dot3(a: Vector3, b: Vector3): number {
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

export function cross3(a: Vector3, b: Vector3): Vector3 {
  return [
    a[1] * b[2] - a[2] * b[1],
    a[2] * b[0] - a[0] * b[2],
    a[0] * b[1] - a[1] * b[0]
  ];
}

export function norm3(value: Vector3): number {
  return Math.sqrt(dot3(value, value));
}

export function isFiniteVector(value: readonly number[]): boolean {
  return value.every((item) => Number.isFinite(item));
}

export function identity3(): Matrix3 {
  return [1, 0, 0, 0, 1, 0, 0, 0, 1];
}

export function identity4(): Matrix4 {
  return [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1];
}

export function multiply3(a: Matrix3, b: Matrix3): Matrix3 {
  const result: number[] = [];
  for (let row = 0; row < 3; row += 1) {
    for (let column = 0; column < 3; column += 1) {
      result.push(
        a[row * 3] * b[column] +
        a[row * 3 + 1] * b[column + 3] +
        a[row * 3 + 2] * b[column + 6]
      );
    }
  }
  return result as unknown as Matrix3;
}

export function transpose3(matrix: Matrix3): Matrix3 {
  return [matrix[0], matrix[3], matrix[6], matrix[1], matrix[4], matrix[7], matrix[2], matrix[5], matrix[8]];
}

export function multiplyMatrixVector3(matrix: Matrix3, value: Vector3): Vector3 {
  return [
    matrix[0] * value[0] + matrix[1] * value[1] + matrix[2] * value[2],
    matrix[3] * value[0] + matrix[4] * value[1] + matrix[5] * value[2],
    matrix[6] * value[0] + matrix[7] * value[1] + matrix[8] * value[2]
  ];
}

export function multiply4(a: Matrix4, b: Matrix4): Matrix4 {
  const result: number[] = [];
  for (let row = 0; row < 4; row += 1) {
    for (let column = 0; column < 4; column += 1) {
      result.push(
        a[row * 4] * b[column] +
        a[row * 4 + 1] * b[column + 4] +
        a[row * 4 + 2] * b[column + 8] +
        a[row * 4 + 3] * b[column + 12]
      );
    }
  }
  return result as unknown as Matrix4;
}

export function inverse4(matrix: Matrix4): Matrix4 {
  const rotation: Matrix3 = [matrix[0], matrix[1], matrix[2], matrix[4], matrix[5], matrix[6], matrix[8], matrix[9], matrix[10]];
  const transposed = transpose3(rotation);
  const translation: Vector3 = [matrix[3], matrix[7], matrix[11]];
  const inverseTranslation = scale3(multiplyMatrixVector3(transposed, translation), -1);
  return [
    transposed[0], transposed[1], transposed[2], inverseTranslation[0],
    transposed[3], transposed[4], transposed[5], inverseTranslation[1],
    transposed[6], transposed[7], transposed[8], inverseTranslation[2],
    0, 0, 0, 1
  ];
}

export function rotationFromMatrix4(matrix: Matrix4): Matrix3 {
  return [matrix[0], matrix[1], matrix[2], matrix[4], matrix[5], matrix[6], matrix[8], matrix[9], matrix[10]];
}

export function translationFromMatrix4(matrix: Matrix4): Vector3 {
  return [matrix[3], matrix[7], matrix[11]];
}

export function rotationZyx(rpy: Rpy): Matrix3 {
  const { roll, pitch, yaw } = rpy;
  const sr = Math.sin(roll);
  const cr = Math.cos(roll);
  const sp = Math.sin(pitch);
  const cp = Math.cos(pitch);
  const sy = Math.sin(yaw);
  const cy = Math.cos(yaw);
  return [
    cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr,
    sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr,
    -sp, cp * sr, cp * cr
  ];
}

export function rpyFromRotation(rotation: Matrix3): Rpy {
  const pitch = Math.asin(Math.max(-1, Math.min(1, -rotation[6])));
  const cosPitch = Math.cos(pitch);
  if (Math.abs(cosPitch) > 1e-8) {
    return {
      roll: Math.atan2(rotation[7], rotation[8]),
      pitch,
      yaw: Math.atan2(rotation[3], rotation[0])
    };
  }
  return { roll: 0, pitch, yaw: Math.atan2(-rotation[1], rotation[4]) };
}

export function transformFromPose(pose: Pose): Transform {
  const rotation = rotationZyx(pose.rpy);
  return {
    matrix: [
      rotation[0], rotation[1], rotation[2], pose.position[0],
      rotation[3], rotation[4], rotation[5], pose.position[1],
      rotation[6], rotation[7], rotation[8], pose.position[2],
      0, 0, 0, 1
    ]
  };
}

export function poseFromTransform(transform: Transform): Pose {
  return {
    position: translationFromMatrix4(transform.matrix),
    rpy: rpyFromRotation(rotationFromMatrix4(transform.matrix))
  };
}

export function transformPoint(transform: Transform, point: Vector3): Vector3 {
  const matrix = transform.matrix;
  return [
    matrix[0] * point[0] + matrix[1] * point[1] + matrix[2] * point[2] + matrix[3],
    matrix[4] * point[0] + matrix[5] * point[1] + matrix[6] * point[2] + matrix[7],
    matrix[8] * point[0] + matrix[9] * point[1] + matrix[10] * point[2] + matrix[11]
  ];
}

export function dhTransform(link: { a: number; alpha: number; d: number; thetaOffset: number }, theta: number): Transform {
  const angle = theta + link.thetaOffset;
  const ct = Math.cos(angle);
  const st = Math.sin(angle);
  const ca = Math.cos(link.alpha);
  const sa = Math.sin(link.alpha);
  // Standard DH: RotZ(theta) · TransZ(d) · TransX(a) · RotX(alpha).
  // Keeping the a*cos(theta)/a*sin(theta) terms here is important: the
  // renderer and the Jacobian must see the same serial-chain convention.
  return { matrix: [ct, -st * ca, st * sa, link.a * ct, st, ct * ca, -ct * sa, link.a * st, 0, sa, ca, link.d, 0, 0, 0, 1] };
}

export function orientationErrorVector(current: Matrix3, target: Matrix3): Vector3 {
  const relative = multiply3(target, transpose3(current));
  const trace = relative[0] + relative[4] + relative[8];
  const cosine = Math.max(-1, Math.min(1, (trace - 1) / 2));
  const angle = Math.acos(cosine);
  const axisVector: Vector3 = [relative[7] - relative[5], relative[2] - relative[6], relative[3] - relative[1]];
  const sine = Math.sin(angle);
  if (angle < 1e-8) return [axisVector[0] / 2, axisVector[1] / 2, axisVector[2] / 2];
  if (Math.abs(sine) > 1e-7) return scale3(axisVector, angle / (2 * sine));
  const diagonal = [relative[0], relative[4], relative[8]];
  const index = diagonal[1] > diagonal[0] ? (diagonal[2] > diagonal[1] ? 2 : 1) : (diagonal[2] > diagonal[0] ? 2 : 0);
  const axis: Vector3 = index === 0
    ? [Math.sqrt(Math.max(0, (relative[0] + 1) / 2)), relative[1] / Math.max(1e-8, 2 * Math.sqrt(Math.max(0, (relative[0] + 1) / 2))), relative[2] / Math.max(1e-8, 2 * Math.sqrt(Math.max(0, (relative[0] + 1) / 2)))]
    : index === 1
      ? [relative[3] / Math.max(1e-8, 2 * Math.sqrt(Math.max(0, (relative[4] + 1) / 2))), Math.sqrt(Math.max(0, (relative[4] + 1) / 2)), relative[5] / Math.max(1e-8, 2 * Math.sqrt(Math.max(0, (relative[4] + 1) / 2)))]
      : [relative[6] / Math.max(1e-8, 2 * Math.sqrt(Math.max(0, (relative[8] + 1) / 2))), relative[7] / Math.max(1e-8, 2 * Math.sqrt(Math.max(0, (relative[8] + 1) / 2))), Math.sqrt(Math.max(0, (relative[8] + 1) / 2))];
  return scale3(axis, angle);
}

export function vector6Norm(value: Vector6): number {
  return Math.sqrt(value.reduce((sum, component) => sum + component * component, 0));
}
