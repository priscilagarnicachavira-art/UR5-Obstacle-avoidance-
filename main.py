import argparse
from pathlib import Path

import numpy as np
import matplotlib.pyplot as plt
from robot import Robot
from controller import joint_velocity, link_clearances


# I define the same environment for both controllers. All distances are in
# meters and all joint angles used in the calculations are in radians.
robot = Robot()
q0 = np.deg2rad([0, -60, 90, -60, 45, 0])
A = robot.forward_kinematics(q0)[:3, 3]
B = A + np.array([0.08, 0.36, 0.02])
obstacle_center = np.array([-0.50, 0.11, 0.28])
obstacle_radius = 0.045
link_radius = 0.025  # Simplified collision radius, not actual UR5 mesh geometry.


def desired_position(s):
    # s is the fraction of the path completed, from 0 to 1.
    # This is a straight line in Cartesian space, not in joint space.
    return A + s * (B - A)


def plot_environment(ax, q):
    # Forward kinematics gives the position of every frame origin.
    # I join consecutive origins to represent the six links of the robot.
    points = robot.joint_positions(q)
    ax.plot(*points.T, 'o-', color='steelblue', linewidth=5,
            markersize=7, label='UR5 (link centerlines)')
    ax.scatter(*points[-1], color='black', s=45, label='End-effector')

    # The sphere is defined using its center, radius and spherical angles.
    # Its position is fixed throughout the future simulation.
    u = np.linspace(0, 2 * np.pi, 50)
    v = np.linspace(0, np.pi, 25)
    x = obstacle_center[0] + obstacle_radius * np.outer(np.cos(u), np.sin(v))
    y = obstacle_center[1] + obstacle_radius * np.outer(np.sin(u), np.sin(v))
    z = obstacle_center[2] + obstacle_radius * np.outer(np.ones_like(u), np.cos(v))
    ax.plot_surface(x, y, z, color='orange', alpha=0.8, linewidth=0)
    ax.scatter(*obstacle_center, color='darkorange', s=30, label='Obstacle')

    # Plot the desired path. This is NOT the actual trajectory yet.
    path = np.array([desired_position(s) for s in np.linspace(0, 1, 100)])
    ax.plot(*path.T, 'k--', linewidth=1.5, label='Desired A to B path')
    ax.scatter(*A, color='green', s=65, label='A: start')
    ax.scatter(*B, color='magenta', marker='D', s=65, label='B: goal')
    ax.text(* (A + [0, 0, 0.025]), 'A')
    ax.text(* (B + [0, 0, 0.025]), 'B')

    # Fixed limits and equal physical axis scales make distances comparable.
    ax.set(xlabel='X (m)', ylabel='Y (m)', zlabel='Z (m)',
           xlim=(-0.85, 0.15), ylim=(-0.40, 0.60), zlim=(-0.10, 0.90))
    ax.set_box_aspect((1, 1, 1))
    ax.view_init(elev=23, azim=-62)
    ax.legend(loc='upper left', fontsize=8)


# Both controllers use identical timing and tracking gain.
T_FINAL = 5.0  # seconds
DT = 0.02     # seconds
KP = 8.0      # 1/s
KA = 75.0     # avoidance gain, selected by numerical testing
INFLUENCE = 0.10  # start avoiding when surface clearance is below 10 cm


def simulate(avoid):
    # Begin both runs from exactly the same joint configuration.
    q = q0.copy()
    times = np.linspace(0, T_FINAL, round(T_FINAL / DT) + 1)
    desired, actual, configurations, clearance, error = [], [], [], [], []
    # This is the derivative of the straight-line desired trajectory.
    vd = (B - A) / T_FINAL

    for i, t in enumerate(times):
        pd = desired_position(t / T_FINAL)
        p = robot.forward_kinematics(q)[:3, 3]
        distances = link_clearances(robot, q, obstacle_center,
                                    obstacle_radius, link_radius)
        # Record the same measurements for each controller at every time step.
        desired.append(pd)
        actual.append(p)
        configurations.append(q.copy())
        clearance.append(min(item[0] for item in distances))
        error.append(np.linalg.norm(pd - p))

        if i < len(times) - 1:
            q_dot = joint_velocity(robot, q, pd, vd, obstacle_center,
                                   obstacle_radius, link_radius, avoid=avoid,
                                   kp=KP, ka=KA, influence=INFLUENCE)
            # Euler integration: convert joint velocities to joint angles.
            q = q + DT * q_dot

    return dict(time=times, desired=np.array(desired), actual=np.array(actual),
                q=np.array(configurations), clearance=np.array(clearance),
                error=np.array(error))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--no-show', action='store_true')
    args = parser.parse_args()
    output = Path(__file__).resolve().parent

    basic = simulate(False)
    designed = simulate(True)
    for name, result in [('Basic', basic), ('Designed', designed)]:
        print(name + ' controller:')
        print('  Minimum clearance (mm):', round(1000*min(result['clearance']), 3))
        print('  Maximum tracking error (mm):', round(1000*max(result['error']), 3))
        print('  Final tracking error (mm):', round(1000*result['error'][-1], 3))
        print('  Collision samples:', np.sum(result['clearance'] <= 0))

    # Comparison of both configurations at the time of the basic controller's
    # smallest clearance, not at two different times.
    k = int(np.argmin(basic['clearance']))
    fig = plt.figure(figsize=(14, 6.6))
    for i, (name, result) in enumerate([('Basic', basic), ('Null-space', designed)]):
        ax = fig.add_subplot(1, 2, i+1, projection='3d')
        plot_environment(ax, result['q'][k])
        ax.plot(*result['actual'][:k+1].T, color='blue', linewidth=2,
                label='Actual path to this time')
        d = result['clearance'][k]*1000
        status = 'COLLISION' if d <= 0 else 'CLEAR'
        ax.set_title(f'{name} | t = {result["time"][k]:.2f} s\n'
                     f'Clearance = {d:.1f} mm | {status}',
                     color='firebrick' if d <= 0 else 'darkgreen')
        ax.legend(loc='upper left', fontsize=7)
    fig.tight_layout()
    fig.savefig(output / 'controller_comparison.png', dpi=160)

    # The zero-clearance line separates collision from a clear configuration.
    fig2, (ax1, ax2) = plt.subplots(2, 1, figsize=(9, 7), sharex=True)
    for name, result in [('Basic', basic), ('Null-space', designed)]:
        ax1.plot(result['time'], 1000*result['clearance'], label=name)
        ax2.plot(result['time'], 1000*result['error'], label=name)
    ax1.axhline(0, color='black', linestyle='--', label='Collision threshold')
    ax1.set_ylabel('Minimum clearance (mm)')
    ax2.set_ylabel('Tracking error (mm)')
    ax2.set_xlabel('Time (s)')
    for ax in (ax1, ax2):
        ax.grid(True, alpha=0.3)
        ax.legend()
    fig2.tight_layout()
    fig2.savefig(output / 'controller_metrics.png', dpi=160)

    # Saved data so the numbers can be reproduced and plotted later with visualization. 
    np.savez(output / 'simulation_data.npz', **{
        name + '_' + key: value
        for name, result in [('basic', basic), ('designed', designed)]
        for key, value in result.items()})
    print('Results saved in:', output)
    if not args.no_show:
        plt.show()
    plt.close('all')


if __name__ == '__main__':
    main()
