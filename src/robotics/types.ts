export const ROBOT_DOF = 6 as const;

export type Vector3 = readonly [number, number, number];
export type Vector6 = readonly [number, number, number, number, number, number];
export type JointVector = Vector6;
export type Matrix3 = readonly [
  number, number, number,
  number, number, number,
  number, number, number
];
export type Matrix4 = readonly [
  number, number, number, number,
  number, number, number, number,
  number, number, number, number,
  number, number, number, number
];

export interface Rpy {
  roll: number;
  pitch: number;
  yaw: number;
}

export interface Pose {
  position: Vector3;
  rpy: Rpy;
}

export interface Transform {
  matrix: Matrix4;
}

export interface JointLimit {
  minPosition: number;
  maxPosition: number;
  maxVelocity: number;
}

export interface DhLink {
  a: number;
  alpha: number;
  d: number;
  thetaOffset: number;
}

export interface RobotConfiguration {
  name: string;
  jointCount: typeof ROBOT_DOF;
  links: readonly [DhLink, DhLink, DhLink, DhLink, DhLink, DhLink];
  jointLimits: readonly [JointLimit, JointLimit, JointLimit, JointLimit, JointLimit, JointLimit];
  baseTransform: Transform;
  toolTransform: Transform;
  homePosition: JointVector;
}

export interface RobotState {
  jointPositions: JointVector;
  jointVelocities: JointVector;
  tcpPose: Pose;
  timestamp: number;
}

export interface KinematicResult {
  tcpTransform: Transform;
  tcpPose: Pose;
  jointTransforms: readonly [Transform, Transform, Transform, Transform, Transform, Transform];
  jointFramesBefore: readonly [Transform, Transform, Transform, Transform, Transform, Transform];
  jointOrigins: readonly [Vector3, Vector3, Vector3, Vector3, Vector3, Vector3];
  jointAxes: readonly [Vector3, Vector3, Vector3, Vector3, Vector3, Vector3];
}

export const IK_FAILURE_CODE = {
  INVALID_INPUT: "invalid_input",
  MAX_ITERATIONS: "max_iterations",
  LIMIT_REACHED: "limit_reached",
  NUMERICAL_FAILURE: "numerical_failure",
  UNREACHABLE: "unreachable",
  SINGULAR: "singular"
} as const;

export type IkFailureCode = (typeof IK_FAILURE_CODE)[keyof typeof IK_FAILURE_CODE];

export interface IkOptions {
  maxIterations: number;
  positionTolerance: number;
  orientationTolerance: number;
  positionWeight: number;
  orientationWeight: number;
  damping: number;
  stepScale: number;
  maxStep: number;
}

export interface IkSuccess {
  success: true;
  jointPositions: JointVector;
  iterations: number;
  positionError: number;
  orientationError: number;
}

export interface IkFailure {
  success: false;
  code: IkFailureCode;
  message: string;
  jointPositions: JointVector;
  iterations: number;
  positionError: number;
  orientationError: number;
}

export type IkResult = IkSuccess | IkFailure;

export interface JointTrajectorySample {
  time: number;
  positions: JointVector;
  velocities: JointVector;
  accelerations: JointVector;
}

export interface QuinticSegment {
  start: JointVector;
  end: JointVector;
  duration: number;
  coefficients: readonly [
    readonly [number, number, number, number, number, number],
    readonly [number, number, number, number, number, number],
    readonly [number, number, number, number, number, number],
    readonly [number, number, number, number, number, number],
    readonly [number, number, number, number, number, number],
    readonly [number, number, number, number, number, number]
  ];
}

export interface JointTrajectory {
  segments: readonly QuinticSegment[];
  totalDuration: number;
}
