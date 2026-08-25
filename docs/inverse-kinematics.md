# Inverse Kinematics

The default solver is iterative damped least squares. At each iteration it evaluates the current FK pose, builds a six-dimensional error, and solves:

    delta q = J^T (J J^T + lambda^2 I)^-1 e

The position error is a Cartesian metre vector. Orientation error is computed on SO(3) from the relative rotation matrix rather than by subtracting Euler angles. The default orientation weight is lower than position weight because the units differ.

## Safeguards

- Previous joint state is used as the seed for Cartesian commands and teach dragging.
- Candidate steps are clamped to a configurable maximum before joint limits are applied.
- All joint limits are checked in radians.
- Damping keeps the linear system solvable near singular configurations.
- A bounded iteration count protects interactive dragging.
- Invalid input returns invalid_input; stalled, singular, limit, max-iteration, and large-residual cases are reported separately.
- The last valid joint state is retained when interactive IK fails.

A successful result includes the joint vector and both position and orientation residuals. It is valid only when both residuals meet their tolerances.
