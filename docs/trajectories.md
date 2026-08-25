# Joint-Space Trajectories

Motion is generated in joint space, not by interpolating Three.js objects. A segment stores the start vector, goal vector, duration, and quintic coefficients.

For a joint displacement delta q, normalized time s=t/T, the zero-velocity/zero-acceleration time scaling is:

    h(s) = 10s^3 - 15s^4 + 6s^5

The joint position is:

    q(t) = q_0 + delta q h(t/T)

The default duration is extended when necessary so the peak quintic velocity, 1.875 |delta q| / T, does not exceed the configured joint velocity limit. The evaluator returns position, velocity, and acceleration. At the exact endpoint it returns the stored goal vector to avoid accumulated floating-point drift.

DeterministicMotionExecutor samples by monotonic timestamp and recomputes FK from the sampled joint vector. Pause and stop operations therefore preserve a valid robot configuration instead of leaving a visual-only animation state.
