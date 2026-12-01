"""Velocity controllers for the UR5. """
import numpy as np


def pseudoinverse(J):
    # Lecture 16: J+ = J.T (J J.T)^(-1) for a full row rank matrix.
    # solve evaluates the same equation without explicitly forming an inverse.
    if np.linalg.matrix_rank(J) != J.shape[0]:
        raise ValueError('Position Jacobian lost full row rank.')
    return np.linalg.solve(J @ J.T, J).T


def link_clearances(robot, q, center, obstacle_radius, link_radius):
    # Represent each link as a capsule (a line segment with a radius).
    # Find the closest point on each segment to the obstacle center.
    points = robot.joint_positions(q)
    result = []
    for i in range(robot.n):
        start, end = points[i], points[i+1]
        direction = end - start
        # Project the obstacle center onto the line; clip to the segment.
        s = np.dot(center-start, direction) / np.dot(direction, direction)
        s = np.clip(s, 0.0, 1.0)
        closest = start + s * direction
        offset = closest - center
        distance = np.linalg.norm(offset)
        # Positive clearance = separated; negative = overlapping capsules/sphere.
        clearance = distance - obstacle_radius - link_radius
        result.append((clearance, closest, offset, distance, i+1))
    return result


def joint_velocity(robot, q, desired, desired_velocity, center,
                   obstacle_radius, link_radius, avoid=False,
                   kp=8.0, ka=75.0, influence=0.10):
    # The primary task is identical in both controllers.
    p = robot.forward_kinematics(q)[:3, 3]
    J = robot.jacobian(q)
    Jplus = pseudoinverse(J)
    vc = desired_velocity + kp * (desired - p)
    primary = Jplus @ vc
    secondary = np.zeros(robot.n)

    if avoid:
        # N projects any joint velocity into the position Jacobian null space.
        N = np.eye(robot.n) - Jplus @ J
        b = np.zeros(robot.n)
        for clearance, point, offset, distance, index in link_clearances(
                robot, q, center, obstacle_radius, link_radius):
            if clearance < influence and distance > 1e-12:
                # Unit vector pointing away from the obstacle.
                normal = offset / distance
                # The point Jacobian converts joint velocities into the
                # velocity of this closest point on the link.
                Jpoint = robot.point_jacobian(q, point, index)
                # Jpoint.T @ normal gives the joint-space gradient of distance.
                # The repulsive term grows linearly as clearance decreases.
                b += ka * (influence - clearance) * (Jpoint.T @ normal)
        # Only retain the component that does not change end-effector velocity.
        secondary = N @ b
    return primary + secondary
