# Web-Based 6-DOF Robot Manipulator Controller & Simulator

Interactive browser-based 6-DOF robotic arm simulator featuring forward and inverse kinematics, Jacobian-based Cartesian control, joint-space trajectories, transformation-matrix tools, interactive teach mode, and teach-and-repeat programming.

## Overview

This is a robotics application first and a visualization second. A single joint vector is the source of truth: commands are validated, trajectories update the joint state, forward kinematics derives every frame and TCP pose, and Three.js renders those transforms. The simulator runs entirely in the browser and is intentionally structured so a future ROS 2 or WebSocket backend can replace the simulation backend without changing the math or UI.

## Features

- Six-axis industrial-style serial manipulator with centralized dimensions and joint limits.
- Forward kinematics with homogeneous transforms, quaternion/RPY conversion, joint origins, and axes.
- Geometric 6×6 Jacobian with finite-difference validation tests.
- Damped-least-squares numerical inverse kinematics with orientation error, damping, limits, and structured failure reasons.
- Joint and Cartesian control, target transformation matrices, and smooth quintic joint trajectories.
- Teach mode with TCP target manipulation, bounded interactive IK, pose capture, and routine execution.
- Routine JSON import/export, pause/resume/stop/loop controls, live telemetry, coordinate frames, and TCP trail.
- Vitest tests for transforms, rotations, FK, Jacobian, IK, limits, trajectories, and serialization.

## Run locally

```bash
npm install
npm run dev
```

The app is static and requires no backend or ROS installation.

## Development commands

```bash
npm run typecheck
npm test
npm run lint
npm run build
```

## Architecture

```text
command → validation → trajectory → RobotState(q) → FK → renderer + telemetry
```

- `src/robotics/` contains the model, transformations, FK, Jacobian, orientation helpers, IK, constraints, and trajectories.
- `src/control/` contains motion execution and command-level control adapters.
- `src/routines/` contains pose/routine data and JSON validation.
- `src/simulation/` contains the Three.js scene and robot renderer.
- `src/ui/` contains workstation panels and event wiring.
- `tests/` contains the numerical and behavior regression suite.
- `docs/` contains the mathematical and architectural notes.

## Mathematical conventions

Internal distances are meters, angles are radians, and time is seconds. The end-effector orientation uses intrinsic ZYX yaw-pitch-roll (reported in the UI as roll, pitch, yaw). IK uses a damped least-squares step with a 6D position/orientation error. The trajectory generator uses a quintic time-scaling profile and automatically extends duration when joint velocity limits require it.

See [docs/kinematics.md](docs/kinematics.md), [docs/inverse-kinematics.md](docs/inverse-kinematics.md), [docs/trajectories.md](docs/trajectories.md), and [docs/architecture.md](docs/architecture.md).

## Deployment

The Vite build is suitable for static hosting. Set the Vite `base` option to the repository path when deploying to GitHub Pages, then publish `dist/` using the included workflow.

## Future ROS 2 integration

The browser currently uses a simulation backend. The backend boundary is deliberately kept separate from robotics math so a future adapter can implement `getJointState`, `sendJointTarget`, `stop`, and `home` over ROS 2/WebSocket without introducing a second source of truth in the renderer.

## Known limitations

- The robot is a generic educational/portfolio model, not a calibrated industrial arm.
- Collision checking, obstacle avoidance, multi-solution IK selection, and physical hardware drivers are roadmap items.

## License

MIT. See [LICENSE](LICENSE).
