import argparse
from pathlib import Path

import numpy as np
import matplotlib.pyplot as plt
from robot import Robot
from controller import joint_velocity, link_clearances


# Here I define the robot, its initial joint configuration,
# the starting and final positions, and the spherical obstacle.
# Both controllers will use the same conditions.
# All distances are in meters and joint angles are in radians.

robot = Robot()
q0 = np.deg2rad([0, -60, 90, -60, 45, 0])
A = robot.forward_kinematics(q0)[:3, 3]
B = A + np.array([0.08, 0.36, 0.02])
obstacle_center = np.array([-0.50, 0.11, 0.28])
obstacle_radius = 0.045
link_radius = 0.025


# This function calculates the desired position of the end-effector
# as it moves from point A to point B in a straight line.
# The variable s represents how much of the path is completed,
# where 0 is the starting point and 1 is the final point.

def desired_position(s):
    return A + s * (B - A)


# This function is used to visualize the robot and its environment.
# The input q represents the current joint angles, and ax is where
# the 3D plot is created. I use the position of each frame to draw
# the robot links and spherical equations to draw the obstacle.
# I also plot the desired path and both points A and B.
# The same axis limits and viewing angle are used for both controllers
# so their configurations can be compared under the same conditions.

def plot_environment(ax, q):
    points = robot.joint_positions(q)
    ax.plot(*points.T, 'o-', color='steelblue', linewidth=5,
            markersize=7, label='UR5 (link centerlines)')
    ax.scatter(*points[-1], color='black', s=45, label='End-effector')

    u = np.linspace(0, 2 * np.pi, 50)
    v = np.linspace(0, np.pi, 25)

    x = obstacle_center[0] + obstacle_radius * np.outer(np.cos(u), np.sin(v))
    y = obstacle_center[1] + obstacle_radius * np.outer(np.sin(u), np.sin(v))
    z = obstacle_center[2] + obstacle_radius * np.outer(np.ones_like(u), np.cos(v))

    ax.plot_surface(x, y, z, color='orange', alpha=0.8, linewidth=0)
    ax.scatter(*obstacle_center, color='darkorange', s=30, label='Obstacle')

    path = np.array([desired_position(s) for s in np.linspace(0, 1, 100)])
    ax.plot(*path.T, 'k--', linewidth=1.5, label='Desired A to B path')

    ax.scatter(*A, color='green', s=65, label='A: start')
    ax.scatter(*B, color='magenta', marker='D', s=65, label='B: goal')
    ax.text(*(A + [0, 0, 0.025]), 'A')
    ax.text(*(B + [0, 0, 0.025]), 'B')

    ax.set(xlabel='X (m)', ylabel='Y (m)', zlabel='Z (m)',
           xlim=(-0.85, 0.15), ylim=(-0.40, 0.60), zlim=(-0.10, 0.90))

    ax.set_box_aspect((1, 1, 1))
    ax.view_init(elev=23, azim=-62)
    ax.legend(loc='upper left', fontsize=8)


# These are the parameters used during the simulation.

T_FINAL = 5.0     # Total simulation time in seconds.
DT = 0.02         # Time between each update.
KP = 8.0          # Gain used to correct the position error (1/s).
KA = 75.0         # Avoidance gain that I selected by testing.
INFLUENCE = 0.10  # Distance at which obstacle avoidance starts (m).


# This function simulates the movement of the robot from A to B.
# The input avoid determines which controller is being used.
# If it is False, the basic controller is used, and if it is True,
# the controller with obstacle avoidance is used.
#
# At each time step, I calculate the desired and actual position,
# the clearance between the robot links and the obstacle, and the
# position error. The joint velocities are calculated using the
# controller function, and the joint angles are updated using Euler
# integration by multiplying the joint velocities by the time step
# and adding them to the current joint angles.
#
# All the values are stored so I can compare both controllers later.
# A negative clearance means there is an overlap with the obstacle,
# zero means contact, and a positive value means there is separation.

def simulate(avoid):
    q = q0.copy()
    times = np.linspace(0, T_FINAL, round(T_FINAL / DT) + 1)

    desired, actual, configurations, clearance, error = [], [], [], [], []

    vd = (B - A) / T_FINAL

    for i, t in enumerate(times):
        pd = desired_position(t / T_FINAL)
        p = robot.forward_kinematics(q)[:3, 3]

        distances = link_clearances(robot, q, obstacle_center,
                                    obstacle_radius, link_radius)

        desired.append(pd)
        actual.append(p)
        configurations.append(q.copy())
        clearance.append(min(item[0] for item in distances))
        error.append(np.linalg.norm(pd - p))

        if i < len(times) - 1:
            q_dot = joint_velocity(robot, q, pd, vd, obstacle_center,
                                   obstacle_radius, link_radius, avoid=avoid,
                                   kp=KP, ka=KA, influence=INFLUENCE)

            q = q + DT * q_dot

    return dict(time=times, desired=np.array(desired), actual=np.array(actual),
                q=np.array(configurations), clearance=np.array(clearance),
                error=np.array(error))


# This is the main function where I run and compare both controllers.
# First, I run the simulation without obstacle avoidance and then
# with obstacle avoidance, using the same initial conditions.
#
# I compare the minimum clearance, maximum position error, final
# position error, and the number of samples where contact or
# collision occurs. I convert the distances to millimeters
# because the results are easier to read this way.
#
# For the 3D comparison, I use the time when the basic controller
# gets closest to the obstacle and show both robot configurations
# at that same time to see the difference between them.
#
# I also create graphs of the clearance and tracking error over time
# to see if the designed controller avoids the obstacle while still
# following the desired path. Finally, I save the images and numerical
# results so they can be used later without running the simulation again.
# The --no-show option allows me to run the code without opening the plots.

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

    np.savez(output / 'simulation_data.npz', **{
        name + '_' + key: value
        for name, result in [('basic', basic), ('designed', designed)]
        for key, value in result.items()})

    print('Results saved in:', output)

    if not args.no_show:
        plt.show()

    plt.close('all')


# This makes sure the main function only runs when this file
# is executed directly and not when it is imported into another file.

if __name__ == '__main__':
    main()
