import { assertValidRobotConfiguration } from "./config";
import { dhTransform, multiply4, poseFromTransform, rotationFromMatrix4, subtract3, cross3, transformPoint } from "./math";
import type { JointVector, KinematicResult, Matrix4, RobotConfiguration, Transform, Vector3, Vector6 } from "./types";

function originOf(transform: Matrix4): Vector3 {
  return [transform[3], transform[7], transform[11]];
}

function zAxisOf(transform: Matrix4): Vector3 {
  return [transform[2], transform[6], transform[10]];
}

export function forwardKinematics(configuration: RobotConfiguration, joints: JointVector): KinematicResult {
  assertValidRobotConfiguration(configuration);
  let current = configuration.baseTransform.matrix;
  const jointTransforms: Transform[] = [];
  const jointFramesBefore: Transform[] = [];
  const origins: Vector3[] = [];
  const axes: Vector3[] = [];
  for (let index = 0; index < configuration.jointCount; index += 1) {
    // For standard DH, revolute joint i rotates about z_(i-1). Capture the
    // origin and axis before multiplying A_i(q_i), not from the post-joint
    // transform returned in jointTransforms.
    const frameBeforeJoint: Transform = { matrix: current };
    jointFramesBefore.push(frameBeforeJoint);
    origins.push(originOf(frameBeforeJoint.matrix));
    axes.push(zAxisOf(frameBeforeJoint.matrix));
    current = multiply4(current, dhTransform(configuration.links[index], joints[index]).matrix);
    jointTransforms.push({ matrix: current });
  }
  const tcpTransform: Transform = { matrix: multiply4(current, configuration.toolTransform.matrix) };
  return {
    tcpTransform,
    tcpPose: poseFromTransform(tcpTransform),
    jointTransforms: jointTransforms as unknown as KinematicResult["jointTransforms"],
    jointFramesBefore: jointFramesBefore as unknown as KinematicResult["jointFramesBefore"],
    jointOrigins: origins as unknown as KinematicResult["jointOrigins"],
    jointAxes: axes as unknown as KinematicResult["jointAxes"]
  };
}

export function geometricJacobian(configuration: RobotConfiguration, joints: JointVector): readonly [Vector6, Vector6, Vector6, Vector6, Vector6, Vector6] {
  const kinematics = forwardKinematics(configuration, joints);
  const tcpOrigin = transformPoint(kinematics.tcpTransform, [0, 0, 0]);
  const columns: Vector6[] = kinematics.jointAxes.map((axis, index) => {
    const linear = cross3(axis, subtract3(tcpOrigin, kinematics.jointOrigins[index]));
    return [linear[0], linear[1], linear[2], axis[0], axis[1], axis[2]];
  });
  return [
    [columns[0][0], columns[1][0], columns[2][0], columns[3][0], columns[4][0], columns[5][0]],
    [columns[0][1], columns[1][1], columns[2][1], columns[3][1], columns[4][1], columns[5][1]],
    [columns[0][2], columns[1][2], columns[2][2], columns[3][2], columns[4][2], columns[5][2]],
    [columns[0][3], columns[1][3], columns[2][3], columns[3][3], columns[4][3], columns[5][3]],
    [columns[0][4], columns[1][4], columns[2][4], columns[3][4], columns[4][4], columns[5][4]],
    [columns[0][5], columns[1][5], columns[2][5], columns[3][5], columns[4][5], columns[5][5]]
  ];
}

export function positionFromJoints(configuration: RobotConfiguration, joints: JointVector): Vector3 {
  return forwardKinematics(configuration, joints).tcpPose.position;
}

export function rotationFromJoints(configuration: RobotConfiguration, joints: JointVector) {
  return rotationFromMatrix4(forwardKinematics(configuration, joints).tcpTransform.matrix);
}
