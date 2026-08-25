import type { JointVector, Pose } from "../robotics/types";

export interface SavedPose {
  id: string;
  name: string;
  jointAngles: JointVector;
  tcpPose: Pose;
  duration: number;
  notes?: string;
}

export interface Routine {
  version: 1;
  name: string;
  poses: readonly SavedPose[];
  loop: boolean;
}

export const ROUTINE_VALIDATION_ERROR = {
  INVALID_JSON: "invalid_json",
  INVALID_SCHEMA: "invalid_schema"
} as const;

export type RoutineValidationError = (typeof ROUTINE_VALIDATION_ERROR)[keyof typeof ROUTINE_VALIDATION_ERROR];

export interface RoutineValidationFailure {
  valid: false;
  code: RoutineValidationError;
  message: string;
}

export interface RoutineValidationSuccess {
  valid: true;
  routine: Routine;
}

export type RoutineValidationResult = RoutineValidationSuccess | RoutineValidationFailure;
