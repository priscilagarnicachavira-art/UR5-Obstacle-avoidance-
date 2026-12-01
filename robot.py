import numpy as np


# UR5 geometry reference (original: 
# https://github.com/parhamkebria/UR5
# https://www.universal-robots.com/articles/ur/application-installation/dh-parameters-for-calculations-of-kinematics-and-dynamics/
# I only use the physical dimensions. All kinematics below are calculated
# using the screw theory and Jacobian equations seen in class.


class Robot:
    def __init__(self):
        # Six revolute joints. All lengths are in meters and angles in radians.
        self.n = 6
        self.L1 = 0.089159
        self.L2 = 0.425
        self.L3 = 0.39225
        self.L4 = 0.10915
        self.L5 = 0.09465
        self.L6 = 0.0823

        # Positions of the frame origins in the home configuration (q = 0).
        # The reference frame is fixed at the base of the robot.
        # P0 is the base and P6 is the tool flange/end-effector.
        L = self.L2 + self.L3
        self.home_points = np.array([
            [0, 0, 0],
            [0, 0, self.L1],
            [-self.L2, 0, self.L1],
            [-L, 0, self.L1],
            [-L, -self.L4, self.L1],
            [-L, -self.L4, self.L1 - self.L5],
            [-L, -self.L4 - self.L6, self.L1 - self.L5]
        ], dtype=float)

        # Each row is the direction of a joint's rotation axis in the space
        # frame when all six joint angles are zero.
        self.axes = np.array([
            [0, 0, 1],
            [0, -1, 0],
            [0, -1, 0],
            [0, -1, 0],
            [0, 0, -1],
            [0, -1, 0]
        ], dtype=float)

        # For a revolute joint, the screw axis is S = [w; v], where
        # v = -w x r and r is any point on the joint's rotation axis.
        # Each column of Slist describes one joint in the home configuration.
        self.Slist = np.zeros((6, self.n))
        for i in range(self.n):
            w = self.axes[i]
            r = self.home_points[i]
            v = -np.cross(w, r)
            self.Slist[:, i] = np.concatenate((w, v))

        # M is the end-effector transformation matrix at q = 0.
        # Its rotation is Rx(pi/2) for this choice of UR5 tool frame.
        self.M = np.eye(4)
        self.M[:3, :3] = np.array([
            [1, 0, 0],
            [0, 0, -1],
            [0, 1, 0]
        ])
        self.M[:3, 3] = self.home_points[-1]

    @staticmethod
    def skew(w):
        # Convert a 3D vector to a skew-symmetric matrix.
        # This matrix lets me write a cross product as matrix multiplication.
        x, y, z = w
        return np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])

    def screw_exp(self, S, theta):
        # Calculate e^([S] theta) for a unit revolute screw axis.
        # The rotation uses Rodrigues' formula, and G relates v to translation.
        w = S[:3]
        v = S[3:]
        W = self.skew(w)
        I = np.eye(3)
        W2 = W @ W
        R = I + np.sin(theta) * W + (1 - np.cos(theta)) * W2
        G = (I * theta + (1 - np.cos(theta)) * W
             + (theta - np.sin(theta)) * W2)

        T = np.eye(4)
        T[:3, :3] = R
        T[:3, 3] = G @ v
        return T

    def adjoint(self, T):
        # The adjoint matrix changes the frame in which a twist is expressed.
        # For twist ordering [w; v], Ad_T = [[R, 0], [[p]R, R]].
        R = T[:3, :3]
        p = T[:3, 3]
        A = np.zeros((6, 6))
        A[:3, :3] = R
        A[3:, :3] = self.skew(p) @ R
        A[3:, 3:] = R
        return A

    def forward_kinematics(self, q):
        # Product of exponentials in the space frame:
        # T(q) = e^([S1]q1) ... e^([S6]q6) M.
        T = np.eye(4)
        for i in range(self.n):
            T = T @ self.screw_exp(self.Slist[:, i], q[i])
        return T @ self.M

    def joint_positions(self, q):
        # Apply the first i joint motions to home point Pi.
        # This gives seven points for plotting the six link segments.
        points = [self.home_points[0].copy()]
        T = np.eye(4)
        for i in range(self.n):
            T = T @ self.screw_exp(self.Slist[:, i], q[i])
            home = np.append(self.home_points[i + 1], 1.0)
            points.append((T @ home)[:3])
        return np.array(points)

    def space_jacobian(self, q):
        # The space Jacobian relates joint velocities to the spatial twist.
        # Column i is the home screw axis transformed by joints 1 to i-1.
        J = np.zeros((6, self.n))
        T = np.eye(4)
        for i in range(self.n):
            J[:, i] = self.adjoint(T) @ self.Slist[:, i]
            T = T @ self.screw_exp(self.Slist[:, i], q[i])
        return J

    def point_jacobian(self, q, point, link_index):
        # Position Jacobian of a point attached to link link_index (1 to 6).
        # A spatial twist gives point velocity p_dot = w x p + v.
        # Only joints upstream of the point can move that point.
        # This function will also be useful for obstacle avoidance on a link.
        J_space = self.space_jacobian(q)
        J = np.zeros((3, self.n))
        for i in range(link_index):
            w = J_space[:3, i]
            v = J_space[3:, i]
            J[:, i] = np.cross(w, point) + v
        return J

    def jacobian(self, q):
        # The project tracks position only, so the controller needs the
        # 3 x 6 position Jacobian rather than the full 6 x 6 space Jacobian.
        p = self.forward_kinematics(q)[:3, 3]
        return self.point_jacobian(q, p, self.n)


if __name__ == '__main__':
    # Test the robot model independently before writing the controllers.
    robot = Robot()
    q = np.deg2rad([0, -60, 90, -60, 45, 0])
    T = robot.forward_kinematics(q)
    J = robot.jacobian(q)
    print('Home transformation M:')
    print(robot.M)
    print('\nScrew axes Slist:')
    print(robot.Slist)
    print('\nEnd-effector position (m):')
    print(T[:3, 3])
    print('\nPosition Jacobian:')
    print(J)
    print('\nJacobian rank:', np.linalg.matrix_rank(J))
    print('Null-space dimension:', robot.n - np.linalg.matrix_rank(J))

    # Verify the analytical Jacobian by making a very small change to each
    # joint angle and measuring the resulting end-effector displacement.
    h = 1e-6
    J_check = np.zeros((3, robot.n))
    for i in range(robot.n):
        dq = np.zeros(robot.n)
        dq[i] = h
        p_plus = robot.forward_kinematics(q + dq)[:3, 3]
        p_minus = robot.forward_kinematics(q - dq)[:3, 3]
        J_check[:, i] = (p_plus - p_minus) / (2 * h)
    error = np.max(np.abs(J - J_check))
    print('\nMaximum Jacobian check error:', error)
    assert error < 1e-7
    assert np.allclose(robot.joint_positions(q)[-1], T[:3, 3])
    print('Kinematics checks passed.')
