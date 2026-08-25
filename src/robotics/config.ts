import { identity4 } from "./math";
import type { DhLink, JointLimit, JointVector, RobotConfiguration, Transform } from "./types";

const IDENTITY_TRANSFORM: Transform = { matrix: identity4() };

const DEFAULT_LINKS: readonly [DhLink, DhLink, DhLink, DhLink, DhLink, DhLink] = [
  { a: 0, alpha: Math.PI / 2, d: 0.089159, thetaOffset: 0 },
  { a: -0.425, alpha: 0, d: 0, thetaOffset: 0 },
  { a: -0.39225, alpha: 0, d: 0, thetaOffset: 0 },
  { a: 0, alpha: Math.PI / 2, d: 0.10915, thetaOffset: 0 },
  { a: 0, alpha: -Math.PI / 2, d: 0.09465, thetaOffset: 0 },
  { a: 0, alpha: 0, d: 0.0823, thetaOffset: 0 }
];

const DEFAULT_LIMITS: readonly [JointLimit, JointLimit, JointLimit, JointLimit, JointLimit, JointLimit] = [
  { minPosition: -Math.PI, maxPosition: Math.PI, maxVelocity: 2.5 },
  { minPosition: -Math.PI, maxPosition: Math.PI, maxVelocity: 2.5 },
  { minPosition: -Math.PI, maxPosition: Math.PI, maxVelocity: 2.5 },
  { minPosition: -Math.PI, maxPosition: Math.PI, maxVelocity: 3 },
  { minPosition: -Math.PI, maxPosition: Math.PI, maxVelocity: 3 },
  { minPosition: -Math.PI, maxPosition: Math.PI, maxVelocity: 3 }
];

export const DEFAULT_ROBOT_CONFIGURATION: RobotConfiguration = {
  name: "six-dof-revolute",
  jointCount: 6,
  links: DEFAULT_LINKS,
  jointLimits: DEFAULT_LIMITS,
  baseTransform: IDENTITY_TRANSFORM,
  toolTransform: IDENTITY_TRANSFORM,
  homePosition: [0, -Math.PI / 2, Math.PI / 2, -Math.PI / 2, -Math.PI / 2, 0]
};

export function validateRobotConfiguration(configuration: RobotConfiguration): string[] {
  const errors: string[] = [];
  if (configuration.jointCount !== 6) errors.push("Only six-joint configurations are supported.");
  if (configuration.links.length !== 6) errors.push("Exactly six DH links are required.");
  if (configuration.jointLimits.length !== 6) errors.push("Exactly six joint limits are required.");
  configuration.jointLimits.forEach((limit, index) => {
    if (!(limit.minPosition < limit.maxPosition)) errors.push(`Joint ${index} has invalid position limits.`);
    if (!(limit.maxVelocity > 0) || !Number.isFinite(limit.maxVelocity)) errors.push(`Joint ${index} has invalid velocity limit.`);
  });
  if (configuration.homePosition.some((position, index) => position < configuration.jointLimits[index].minPosition || position > configuration.jointLimits[index].maxPosition)) {
    errors.push("Home position is outside joint limits.");
  }
  return errors;
}

export function assertValidRobotConfiguration(configuration: RobotConfiguration): void {
  const errors = validateRobotConfiguration(configuration);
  if (errors.length > 0) throw new Error(errors.join(" "));
}

export function clampToJointLimits(configuration: RobotConfiguration, joints: JointVector): JointVector {
  return joints.map((joint, index) => {
    const limit = configuration.jointLimits[index];
    return Math.max(limit.minPosition, Math.min(limit.maxPosition, joint));
  }) as unknown as JointVector;
}

export function isWithinJointLimits(configuration: RobotConfiguration, joints: JointVector, tolerance = 0): boolean {
  return joints.every((joint, index) => {
    const limit = configuration.jointLimits[index];
    return joint >= limit.minPosition - tolerance && joint <= limit.maxPosition + tolerance;
  });
}
