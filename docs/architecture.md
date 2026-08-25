# Architecture

The simulator keeps one authoritative joint vector. Commands are validated, generated trajectories update RobotState, forward kinematics derives frames and TCP telemetry, and the Three.js viewport renders those same transforms.

    operator command -> limit validation -> trajectory -> q(t)
                                               |
                                  forward kinematics / FK
                                               |
                         TCP, frames, Jacobian, renderer

## Boundaries

- src/robotics/ is browser-independent numerical code. It uses SI units and does not import Three.js.
- src/control/ owns deterministic motion execution. A monotonic timestamp is sampled with requestAnimationFrame; the frame count never determines the robot position.
- src/routines/ owns portable pose/routine data and JSON validation.
- src/simulation/ converts FK row-major transforms into Three.js objects. It does not calculate alternative TCP values.
- src/app/ is the operator boundary: degrees/mm inputs are converted to radians/metres, commands are validated, and errors are surfaced.
- A future RobotBackend can replace DeterministicMotionExecutor without changing FK, IK, or the renderer contract.

## Robot convention

The generic arm uses six revolute joints and standard Denavit-Hartenberg links. Each joint transform is RotZ(q_i + offset_i) * TransZ(d_i) * TransX(a_i) * RotX(alpha_i). The base and tool are explicit transforms in src/robotics/config.ts.

## Failure policy

Invalid input, joint-limit violations, numerical singularities, and unreachable targets return structured results. No controller path writes NaN or Infinity into the state.
