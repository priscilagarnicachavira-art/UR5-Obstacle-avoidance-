import numpy as np


# For the dimensions of the UR5 I used the following references:
# https://github.com/parhamkebria/UR5
# https://www.universal-robots.com/articles/ur/application-installation/dh-parameters-for-calculations-of-kinematics-and-dynamics/
# I only used the physical dimensions of the robot. The kinematics
# are calculated using screw theory and the equations seen in class.


class Robot:

    # Here I define the robot with six revolute joints and its dimensions.
    # All lengths are in meters and angles are in radians.
    # I also define the position of each frame and the direction of each
    # joint axis when the robot is in its home configuration (q = 0).
    #
    # To calculate the screw axes, I use S = [w; v], where w is the
    # direction of rotation and v = -w x r, with r being a point
    # on the rotation axis of the joint.
    #
    # M is the transformation matrix that represents the position
    # and orientation of the end-effector in its home configuration.

    def __init__(self):
        self.n = 6
        self.L1 = 0.089159
        self.L2 = 0.425
        self.L3 = 0.39225
        self.L4 = 0.10915
        self.L5 = 0.09465
        self.L6 = 0.0823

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

        self.axes = np.array([
            [0, 0, 1],
            [0, -1, 0],
            [0, -1, 0],
            [0, -1, 0],
            [0, 0, -1],
            [0, -1, 0]
        ], dtype=float)

        self.Slist = np.zeros((6, self.n))

        for i in range(self.n):
            w = self.axes[i]
            r = self.home_points[i]
            v = -np.cross(w, r)
            self.Slist[:, i] = np.concatenate((w, v))

        self.M = np.eye(4)

        self.M[:3, :3] = np.array([
            [1, 0, 0],
            [0, 0, -1],
            [0, 1, 0]
        ])

        self.M[:3, 3] = self.home_points[-1]


    # This function converts a vector w into a skew-symmetric matrix.
    # I use this to represent the cross product as a matrix multiplication,
    # which is needed for the screw exponential and adjoint calculations.
    # It is a static method because it does not depend on the robot dimensions.

    @staticmethod
    def skew(w):
        x, y, z = w
        return np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])


    # This function calculates the matrix exponential of a screw axis.
    # S contains the angular and linear parts of the screw axis,
    # and theta is the angle that the joint rotates.
    # I use Rodrigues' formula to calculate the rotation matrix R,
    # and the matrix G to calculate the translation.
    # Both are combined into a 4x4 transformation matrix T.

    def screw_exp(self, S, theta):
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


    # This function calculates the adjoint matrix from a transformation T.
    # I separate T into its rotation matrix R and position vector p.
    # The adjoint allows me to express a twist in another reference frame.
    # I need this function when calculating the space Jacobian because
    # the screw axis of each joint depends on the previous joint movements.

    def adjoint(self, T):
        R = T[:3, :3]
        p = T[:3, 3]

        A = np.zeros((6, 6))

        A[:3, :3] = R
        A[3:, :3] = self.skew(p) @ R
        A[3:, 3:] = R

        return A


    # This function calculates the position and orientation of the
    # end-effector for a given set of joint angles q.
    # I use the product of exponentials in the space frame by multiplying
    # the screw exponential of each joint in order and then multiplying
    # the result by the home transformation matrix M.
    # The function returns the complete 4x4 transformation matrix.

    def forward_kinematics(self, q):
        T = np.eye(4)

        for i in range(self.n):
            T = T @ self.screw_exp(self.Slist[:, i], q[i])

        return T @ self.M


    # This function calculates the position of each frame of the robot
    # based on the current joint angles q.
    # Instead of only calculating the end-effector position, I calculate
    # the intermediate positions using the transformations up to each joint.
    # This gives me seven points, including the base and end-effector.
    # I use these points to draw the robot and calculate the distance
    # between its links and the obstacle.

    def joint_positions(self, q):
        points = [self.home_points[0].copy()]
        T = np.eye(4)

        for i in range(self.n):
            T = T @ self.screw_exp(self.Slist[:, i], q[i])
            home = np.append(self.home_points[i + 1], 1.0)
            points.append((T @ home)[:3])

        return np.array(points)


    # This function calculates the 6x6 space Jacobian of the robot.
    # The Jacobian relates the joint velocities to the spatial twist
    # of the end-effector.
    # Each column is calculated by transforming the original screw axis
    # using the adjoint of the previous joint transformations.
    # The input q represents the current angular position of the joints.

    def space_jacobian(self, q):
        J = np.zeros((6, self.n))
        T = np.eye(4)

        for i in range(self.n):
            J[:, i] = self.adjoint(T) @ self.Slist[:, i]
            T = T @ self.screw_exp(self.Slist[:, i], q[i])

        return J


    # This function calculates the position Jacobian of a point on the robot.
    # The inputs are the joint angles q, the Cartesian position of the point,
    # and link_index, which indicates the link where the point is located.
    #
    # I use the relationship p_dot = w x p + v to calculate the linear
    # velocity contribution of each joint to that point.
    # Only the joints that come before or move that link are considered,
    # since the remaining joints do not affect the position of that point.
    # This function is needed to calculate how to move the robot links
    # away from the obstacle.

    def point_jacobian(self, q, point, link_index):
        J_space = self.space_jacobian(q)
        J = np.zeros((3, self.n))

        for i in range(link_index):
            w = J_space[:3, i]
            v = J_space[3:, i]

            J[:, i] = np.cross(w, point) + v

        return J


    # This function calculates the position Jacobian of the end-effector.
    # Since my project only focuses on reaching a position and not
    # controlling the orientation, I use a 3x6 Jacobian.
    # The robot has six joints but only three position requirements,
    # which allows me to use the extra degrees of freedom for obstacle
    # avoidance when the position Jacobian has full row rank.

    def jacobian(self, q):
        p = self.forward_kinematics(q)[:3, 3]

        return self.point_jacobian(q, p, self.n)


# Here I test the robot model independently to make sure the kinematics
# work correctly before using the controllers.
# I print the home transformation, screw axes, end-effector position,
# position Jacobian, Jacobian rank, and null-space dimension.
#
# I also check the analytical Jacobian using a numerical approximation.
# I make a small positive and negative change to each joint angle
# and calculate the resulting change in the end-effector position.
# By dividing the position difference by 2*h, I can approximate
# each column of the Jacobian using the central difference method.
#
# Finally, I compare both Jacobians and check that the last point
# calculated by joint_positions matches the forward kinematics result.
# If these conditions are not satisfied, the assert statements
# will stop the program and indicate that something is incorrect.

if __name__ == '__main__':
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
