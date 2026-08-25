import type { JointTrajectory, JointTrajectorySample, JointVector, QuinticSegment } from "./types";

const PEAK_NORMALIZED_QUINTIC_VELOCITY = 1.875;

function validateFiniteVector(value: readonly number[], name: string): void {
  if (value.some((component) => !Number.isFinite(component))) throw new Error(`${name} must contain only finite values.`);
}

function coefficients(start: number, end: number, duration: number): readonly [number, number, number, number, number, number] {
  const delta = end - start;
  return [start, 0, 0, 10 * delta / duration ** 3, -15 * delta / duration ** 4, 6 * delta / duration ** 5];
}

export function requiredQuinticDuration(start: JointVector, end: JointVector, maxVelocities: JointVector): number {
  validateFiniteVector(start, "Start joints");
  validateFiniteVector(end, "End joints");
  validateFiniteVector(maxVelocities, "Maximum velocities");
  return Math.max(...start.map((value, index) => {
    const velocity = maxVelocities[index];
    if (!(velocity > 0)) throw new Error(`Maximum velocity for joint ${index} must be positive.`);
    return PEAK_NORMALIZED_QUINTIC_VELOCITY * Math.abs(end[index] - value) / velocity;
  }), 1e-6);
}

export function createQuinticTrajectory(
  start: JointVector,
  end: JointVector,
  maxVelocities: JointVector,
  requestedDuration = 0
): JointTrajectory {
  const minimumDuration = requiredQuinticDuration(start, end, maxVelocities);
  if (!Number.isFinite(requestedDuration) || requestedDuration < 0) throw new Error("Requested duration must be finite and non-negative.");
  const duration = Math.max(minimumDuration, requestedDuration);
  const segment: QuinticSegment = {
    start,
    end,
    duration,
    coefficients: [
      coefficients(start[0], end[0], duration),
      coefficients(start[1], end[1], duration),
      coefficients(start[2], end[2], duration),
      coefficients(start[3], end[3], duration),
      coefficients(start[4], end[4], duration),
      coefficients(start[5], end[5], duration)
    ]
  };
  return { segments: [segment], totalDuration: duration };
}

function sampleSegment(segment: QuinticSegment, time: number): JointTrajectorySample {
  const t = Math.max(0, Math.min(segment.duration, time));
  if (t >= segment.duration) {
    return { time: segment.duration, positions: segment.end, velocities: [0, 0, 0, 0, 0, 0], accelerations: [0, 0, 0, 0, 0, 0] };
  }
  const positions: number[] = [];
  const velocities: number[] = [];
  const accelerations: number[] = [];
  segment.coefficients.forEach((coefficient) => {
    positions.push(coefficient[0] + coefficient[1] * t + coefficient[2] * t ** 2 + coefficient[3] * t ** 3 + coefficient[4] * t ** 4 + coefficient[5] * t ** 5);
    velocities.push(coefficient[1] + 2 * coefficient[2] * t + 3 * coefficient[3] * t ** 2 + 4 * coefficient[4] * t ** 3 + 5 * coefficient[5] * t ** 4);
    accelerations.push(2 * coefficient[2] + 6 * coefficient[3] * t + 12 * coefficient[4] * t ** 2 + 20 * coefficient[5] * t ** 3);
  });
  return { time: t, positions: positions as unknown as JointVector, velocities: velocities as unknown as JointVector, accelerations: accelerations as unknown as JointVector };
}

export function sampleJointTrajectory(trajectory: JointTrajectory, time: number): JointTrajectorySample {
  if (!Number.isFinite(time)) throw new Error("Sample time must be finite.");
  if (trajectory.segments.length === 0) throw new Error("A trajectory must contain at least one segment.");
  let elapsed = Math.max(0, time);
  for (const segment of trajectory.segments) {
    if (elapsed <= segment.duration) return sampleSegment(segment, elapsed);
    elapsed -= segment.duration;
  }
  const last = trajectory.segments[trajectory.segments.length - 1];
  return sampleSegment(last, last.duration);
}

export function validateTrajectoryVelocityConstraints(trajectory: JointTrajectory, maxVelocities: JointVector, tolerance = 1e-9): boolean {
  validateFiniteVector(maxVelocities, "Maximum velocities");
  return trajectory.segments.every((segment) => segment.coefficients.every((coefficient, joint) => {
    const duration = segment.duration;
    const peak = Math.max(
      Math.abs(coefficient[1]),
      Math.abs(coefficient[1] + 2 * coefficient[2] * duration + 3 * coefficient[3] * duration ** 2 + 4 * coefficient[4] * duration ** 3 + 5 * coefficient[5] * duration ** 4),
      Math.abs(1.875 * (segment.end[joint] - segment.start[joint]) / duration)
    );
    return peak <= maxVelocities[joint] + tolerance;
  }));
}
