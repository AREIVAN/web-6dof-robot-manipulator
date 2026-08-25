import { describe, expect, it } from "vitest";
import { DeterministicMotionExecutor } from "../src/control";
import { DEFAULT_ROBOT_CONFIGURATION, createQuinticTrajectory } from "../src/robotics";
import { deserializeRoutine, serializeRoutine, validateRoutine } from "../src/routines";
import type { JointVector, Pose } from "../src/robotics";
import type { Routine as RoutineType } from "../src/routines";

const configuration = DEFAULT_ROBOT_CONFIGURATION;
const start: JointVector = configuration.homePosition;
const end: JointVector = [0.2, -1.1, 1.2, -1.3, -1.1, 0.4];
const pose: Pose = { position: [0.2, 0.1, 0.5], rpy: { roll: 0.1, pitch: -0.2, yaw: 0.3 } };

describe("deterministic motion executor", () => {
  it("replays the same timestamped trajectory deterministically", () => {
    const trajectory = createQuinticTrajectory(start, end, [1, 1, 1, 1, 1, 1]);
    const first = new DeterministicMotionExecutor(configuration, start, 10);
    const second = new DeterministicMotionExecutor(configuration, start, 10);
    first.load(trajectory);
    second.load(trajectory);
    expect(first.advanceTo(10 + trajectory.totalDuration / 2)).toEqual(second.advanceTo(10 + trajectory.totalDuration / 2));
    expect(first.advanceTo(10 + trajectory.totalDuration).jointPositions).toEqual(end);
    expect(() => first.advanceTo(1)).toThrow();
  });
});

describe("routine serialization", () => {
  const routine: RoutineType = {
    version: 1,
    name: "pick-and-place",
    loop: false,
    poses: [{ id: "p1", name: "PICK", jointAngles: end, tcpPose: pose, duration: 2 }]
  };

  it("round-trips a validated routine", () => {
    const parsed = deserializeRoutine(serializeRoutine(routine));
    expect(parsed).toEqual({ valid: true, routine });
  });

  it("rejects malformed JSON and invalid pose schemas", () => {
    expect(deserializeRoutine("not-json").valid).toBe(false);
    const invalid = validateRoutine({ version: 1, name: "bad", loop: false, poses: [{ id: "bad", name: "", jointAngles: [0, 0], duration: 1 }] });
    expect(invalid.valid).toBe(false);
    if (!invalid.valid) expect(invalid.code).toBe("invalid_schema");
  });
});
