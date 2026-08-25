# Forward Kinematics and Jacobian

## Units and orientation

The robotics core uses metres, radians, and seconds. UI adapters display millimetres and degrees. RPY uses the intrinsic ZYX convention:

    R = R_z(yaw) R_y(pitch) R_x(roll)

The conversion helpers keep rotation matrices as row-major nine-element tuples and homogeneous transforms as row-major sixteen-element tuples.

## Forward kinematics

For joint vector q, the end-effector transform is:

    T_0^TCP = T_base A_1(q_1) A_2(q_2) ... A_6(q_6) T_tool

Each A_i is a standard DH transform. forwardKinematics also returns every joint frame, joint origin, and joint z-axis in world coordinates. Those arrays are the single source used by the geometric Jacobian and viewport.

## Geometric Jacobian

For a revolute joint i:

    J_v,i = z_i x (p_TCP - p_i)
    J_w,i = z_i

The implementation returns a 6x6 matrix with translational rows first and angular rows last. Tests compare the translational rows to finite-difference FK and compare angular rows to small rotation perturbations.

## Numerical validation

tests/robotics.test.ts checks rigid transform structure, Jacobian finite differences, FK-generated IK targets, rotation error, and trajectory boundary conditions.
