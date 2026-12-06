"""Velocity controllers for the UR5."""

import numpy as np


# This function calculates the pseudoinverse of the position Jacobian.
# Since my Jacobian is a 3x6 matrix, I cannot use a regular inverse.
# I use the equation J+ = J.T (J J.T)^(-1) that we saw in class.
# I first check that the Jacobian has full row rank so the equation
# can be used. I use np.linalg.solve instead of directly calculating
# the inverse to solve the same equation.

def pseudoinverse(J):
    if np.linalg.matrix_rank(J) != J.shape[0]:
        raise ValueError('Position Jacobian lost full row rank.')

    return np.linalg.solve(J @ J.T, J).T


# This function calculates how close each robot link is to the obstacle.
# The inputs are the robot model, the current joint angles q,
# the center of the obstacle, and the radii of the obstacle and links.
#
# I represent each link as a line segment with a radius around it.
# To find the closest point to the obstacle, I project the obstacle
# center onto each link using the dot product.
# I limit s between 0 and 1 so the closest point stays within the link.
#
# I calculate the distance between this point and the obstacle center
# and subtract both radii to obtain the surface clearance.
# A positive value means there is separation, zero means contact,
# and a negative value means there is a collision in my model.
#
# I return the clearance, closest point, offset vector, distance,
# and link index because these values are needed for obstacle avoidance.

def link_clearances(robot, q, center, obstacle_radius, link_radius):
    points = robot.joint_positions(q)
    result = []

    for i in range(robot.n):
        start, end = points[i], points[i+1]

        direction = end - start

        s = np.dot(center-start, direction) / np.dot(direction, direction)
        s = np.clip(s, 0.0, 1.0)

        closest = start + s * direction

        offset = closest - center
        distance = np.linalg.norm(offset)

        clearance = distance - obstacle_radius - link_radius

        result.append((clearance, closest, offset, distance, i+1))

    return result


# This function calculates the joint velocities for both controllers.
# The input avoid determines which controller I use. If it is False,
# the robot only follows the desired trajectory. If it is True,
# obstacle avoidance is also included.
#
# For the primary task, I calculate the current end-effector position
# using forward kinematics and obtain the position Jacobian.
# I add a correction to the desired velocity using the position error
# and the proportional gain kp. Then I multiply this corrected velocity
# by the pseudoinverse to obtain the joint velocities.
#
# For the secondary task, I use the null-space projection matrix
# N = I - J+J. This allows me to use the redundant degrees of freedom
# of the robot without changing the instantaneous end-effector velocity.
#
# When a link gets closer to the obstacle than the influence distance,
# I calculate a unit vector pointing away from the obstacle.
# I use the transpose of the point Jacobian to convert this avoidance
# direction into a contribution in joint space.
#
# The gain ka controls the strength of obstacle avoidance, and
# (influence - clearance) makes this contribution increase as the
# link gets closer to the obstacle. I add the contributions of all
# the links that are within the influence distance.
#
# Finally, I project the avoidance contribution into the null space
# and add it to the primary joint velocities. This allows the robot
# to change its configuration while still following the desired path.

def joint_velocity(robot, q, desired, desired_velocity, center,
                   obstacle_radius, link_radius, avoid=False,
                   kp=8.0, ka=75.0, influence=0.10):

    p = robot.forward_kinematics(q)[:3, 3]

    J = robot.jacobian(q)
    Jplus = pseudoinverse(J)

    vc = desired_velocity + kp * (desired - p)

    primary = Jplus @ vc

    secondary = np.zeros(robot.n)

    if avoid:
        N = np.eye(robot.n) - Jplus @ J

        b = np.zeros(robot.n)

        for clearance, point, offset, distance, index in link_clearances(
                robot, q, center, obstacle_radius, link_radius):

            if clearance < influence and distance > 1e-12:

                normal = offset / distance

                Jpoint = robot.point_jacobian(q, point, index)

                b += ka * (influence - clearance) * (Jpoint.T @ normal)

        secondary = N @ b

    return primary + secondary
