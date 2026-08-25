import { ROUTINE_VALIDATION_ERROR } from "./types";
import type { Routine, RoutineValidationResult, SavedPose } from "./types";
import type { JointVector, Pose } from "../robotics/types";

function isRecord(value: unknown): value is Record<string, unknown> {
  return typeof value === "object" && value !== null && !Array.isArray(value);
}

function isFiniteVector(value: unknown, length: number): value is number[] {
  return Array.isArray(value) && value.length === length && value.every((component) => typeof component === "number" && Number.isFinite(component));
}

function parsePose(value: unknown, index: number): SavedPose | string {
  if (!isRecord(value) || typeof value.id !== "string" || typeof value.name !== "string" || !isFiniteVector(value.jointAngles, 6) || !isRecord(value.tcpPose)) {
    return `Pose ${index + 1} is missing a valid id, name, joint vector, or TCP pose.`;
  }
  const tcpPose = value.tcpPose;
  if (!isFiniteVector(tcpPose.position, 3) || !isRecord(tcpPose.rpy) || !isFiniteNumber(tcpPose.rpy.roll) || !isFiniteNumber(tcpPose.rpy.pitch) || !isFiniteNumber(tcpPose.rpy.yaw)) {
    return `Pose ${index + 1} contains an invalid TCP pose.`;
  }
  if (typeof value.duration !== "number" || !Number.isFinite(value.duration) || value.duration <= 0) return `Pose ${index + 1} must have a positive duration.`;
  const pose: Pose = {
    position: [tcpPose.position[0], tcpPose.position[1], tcpPose.position[2]],
    rpy: { roll: tcpPose.rpy.roll, pitch: tcpPose.rpy.pitch, yaw: tcpPose.rpy.yaw }
  };
  const savedPose: SavedPose = {
    id: value.id,
    name: value.name.trim(),
    jointAngles: value.jointAngles as unknown as JointVector,
    tcpPose: pose,
    duration: value.duration
  };
  if (typeof value.notes === "string") savedPose.notes = value.notes;
  return savedPose;
}

function isFiniteNumber(value: unknown): value is number {
  return typeof value === "number" && Number.isFinite(value);
}

export function validateRoutine(value: unknown): RoutineValidationResult {
  if (!isRecord(value) || value.version !== 1 || typeof value.name !== "string" || value.name.trim().length === 0 || !Array.isArray(value.poses)) {
    return { valid: false, code: ROUTINE_VALIDATION_ERROR.INVALID_SCHEMA, message: "Routine must contain version 1, a non-empty name, and a poses array." };
  }
  const poses: SavedPose[] = [];
  for (let index = 0; index < value.poses.length; index += 1) {
    const pose = parsePose(value.poses[index], index);
    if (typeof pose === "string") return { valid: false, code: ROUTINE_VALIDATION_ERROR.INVALID_SCHEMA, message: pose };
    poses.push(pose);
  }
  return { valid: true, routine: { version: 1, name: value.name.trim(), poses, loop: value.loop === true } };
}

export function serializeRoutine(routine: Routine): string {
  const validation = validateRoutine(routine);
  if (!validation.valid) throw new Error(validation.message);
  return JSON.stringify(validation.routine, null, 2);
}

export function deserializeRoutine(serialized: string): RoutineValidationResult {
  try {
    return validateRoutine(JSON.parse(serialized) as unknown);
  } catch {
    return { valid: false, code: ROUTINE_VALIDATION_ERROR.INVALID_JSON, message: "Routine is not valid JSON." };
  }
}
