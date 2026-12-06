"""Animate both UR5 controllers."""

import argparse
from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, FFMpegWriter
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
from main import (robot, simulate, A, B, obstacle_center, obstacle_radius,
                  link_radius, T_FINAL)
from controller import link_clearances


# This function creates the capsule shape used to represent each robot link.
# Start and end are the positions of the two ends of the link, and radius
# is the same radius I used for the collision calculations.
# I use cross products to obtain three perpendicular vectors that help
# me define the orientation of the capsule in 3D space.
# The capsule is made of a cylinder with two hemispheres at its ends.
# I connect the points of each ring to create the surface of the link.
# This is a simplified representation of the robot, not its actual CAD model.

def capsule_faces(start, end, radius):
    w = end - start
    w /= np.linalg.norm(w)

    ref = np.eye(3)[np.argmin(np.abs(w))]

    u = np.cross(w, ref)
    u /= np.linalg.norm(u)

    v = np.cross(w, u)

    phi = np.linspace(0, 2*np.pi, 14, endpoint=False)

    radial = np.cos(phi)[:, None]*u + np.sin(phi)[:, None]*v

    rings = []

    for center, angles in [(start, np.linspace(-np.pi/2, 0, 5)),
                           (end, np.linspace(0, np.pi/2, 5))]:

        for a in angles:
            rings.append(center + radius*np.sin(a)*w
                         + radius*np.cos(a)*radial)

    rings = np.array(rings)

    lo, hi = rings[:-1], rings[1:]

    faces = np.stack([lo, np.roll(lo, -1, axis=1),
                      np.roll(hi, -1, axis=1), hi], axis=2)

    return faces.reshape(-1, 4, 3)


# This function adds shading to the robot links so they look more
# three-dimensional in the animation.
# Faces contains the points that form the surface, and rgb is the color.
# I calculate the normal vector of each face using a cross product
# and compare it with a fixed light direction using a dot product.
# This is only used for visualization and does not affect the controller.

def colors(faces, rgb):
    n = np.cross(faces[:, 1]-faces[:, 0], faces[:, 2]-faces[:, 0])

    n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-15)

    light = np.array([-0.4, -0.6, 1.0])
    light /= np.linalg.norm(light)

    return (0.48+0.52*np.clip(n@light, 0, 1))[:, None]*np.array(rgb)


# This function creates the environment for each animation panel.
# The input ax is where the plot is created, result contains the
# simulation data, and name identifies the controller.
# Elev and azim define the angle from which the robot is viewed.
#
# I draw the obstacle, the desired trajectory, and points A and B.
# I also create empty plots for the actual trajectory, the desired
# position, and the actual position of the end-effector.
# These will be updated as the animation runs.
# Each of the six robot links has its own surface so I can update
# its position and color individually.

def make_panel(ax, result, name, elev, azim):
    a = np.linspace(0, 2*np.pi, 30)
    b = np.linspace(0, np.pi, 16)

    x = obstacle_center[0]+obstacle_radius*np.outer(np.cos(a), np.sin(b))
    y = obstacle_center[1]+obstacle_radius*np.outer(np.sin(a), np.sin(b))
    z = obstacle_center[2]+obstacle_radius*np.outer(np.ones_like(a), np.cos(b))

    ax.plot_surface(x, y, z, color='darkorange', alpha=.85, linewidth=0)

    ax.plot(*result['desired'].T, 'k--', lw=1.2,
            label='Desired path', zorder=21)

    ax.plot([A[0]], [A[1]], [A[2]], 'o',
            color='green', ms=7, zorder=24)

    ax.plot([B[0]], [B[1]], [B[2]], 'D',
            color='magenta', ms=7, zorder=24)

    ax.text(*(A+[0, 0, .025]), 'A')
    ax.text(*(B+[0, 0, .025]), 'B')

    actual, = ax.plot([], [], [], color='royalblue', lw=3,
                      label='Actual path', zorder=20)

    target, = ax.plot([], [], [], 'o', mfc='none', mec='black',
                      ms=9, label='Desired point', zorder=22)

    tool, = ax.plot([], [], [], 'o', color='royalblue',
                    ms=4, label='Actual tool', zorder=23)

    surfaces = []

    for i in range(robot.n):
        surf = Poly3DCollection([], linewidths=0, edgecolors='none')
        ax.add_collection3d(surf)
        surfaces.append(surf)

    ax.set(xlabel='X (m)', ylabel='Y (m)', zlabel='Z (m)',
           xlim=(-.85, .15), ylim=(-.4, .6), zlim=(-.1, .9))

    ax.set_box_aspect((1, 1, 1))
    ax.view_init(elev=elev, azim=azim)

    if elev == 0:
        ax.set_proj_type('ortho')
        ax.set_xticks([])
        ax.set_xlabel('')

    if elev == 90:
        ax.set_proj_type('ortho')
        ax.set_zticks([])
        ax.set_zlabel('')

    ax.legend(loc='upper left', fontsize=8)

    title = ax.set_title(name, fontsize=12, fontweight='bold', pad=20)

    note = ax.text2D(.50, 1.015, '', transform=ax.transAxes,
                     fontsize=9, ha='center')

    return result, name, surfaces, actual, target, tool, title, note


# This function updates the robot and its information for each frame.
# Panel contains the objects created in make_panel, and k is the
# index of the current simulation sample.
#
# I obtain the joint angles from the simulation and use forward
# kinematics to calculate the position of each robot link.
# I also use the clearance function to check if any link is
# touching or overlapping the obstacle.
# If the clearance is zero or negative, the link changes to red.
# Otherwise, the link remains blue.
#
# I update the actual trajectory, the desired and actual end-effector
# positions, the minimum clearance, and the tracking error.

def update_panel(panel, k):
    result, name, surfaces, actual, target, tool, title, note = panel

    q = result['q'][k]

    points = robot.joint_positions(q)

    distances = link_clearances(robot, q, obstacle_center,
                                obstacle_radius, link_radius)

    for i, surf in enumerate(surfaces):
        faces = capsule_faces(points[i], points[i+1], link_radius)

        surf.set_verts(faces)

        rgb = (.85, .24, .26) if distances[i][0] <= 0 else (.57, .74, .87)

        surf.set_facecolor(colors(faces, rgb))

    actual.set_data_3d(*result['actual'][:k+1].T)
    target.set_data_3d(*result['desired'][k:k+1].T)
    tool.set_data_3d(*result['actual'][k:k+1].T)

    d = result['clearance'][k]*1000

    status = 'COLLISION' if d <= 0 else 'CLEAR'

    title.set_text(f'{name}\nt = {result["time"][k]:.2f} s | {d:+.1f} mm | {status}')

    title.set_color('firebrick' if d <= 0 else 'darkgreen')

    note.set_text(f'Tracking error: {1000*result["error"][k]:.3f} mm')


# This function creates and saves the animation using the simulation data.
# Results contains the data for each panel, names identifies the
# controllers, and views contains their viewing angles.
# Filename is where the video will be saved, and fps is the number
# of frames displayed per second.
# Snapshot is the simulation index used to save a comparison image,
# and show determines if the animation window will be displayed.
#
# The simulation runs at 50 samples per second, but I select a smaller
# number of samples for the video. This only changes how the movement
# is displayed and does not change the controller or the simulation.
# I use Matplotlib for the animation and FFmpeg to save it as an MP4 file.

def make_animation(results, names, views, filename, fps, snapshot, show):
    fig = plt.figure(figsize=(12, 6), dpi=100)

    fig.suptitle('UR5 position tracking | simplified capsule collision model',
                 fontsize=14)

    panels = [make_panel(fig.add_subplot(1, 2, i+1, projection='3d'), r, n, *v)
              for i, (r, n, v) in enumerate(zip(results, names, views))]

    fig.subplots_adjust(left=.02, right=.97, top=.81, bottom=.05, wspace=.03)

    indices = np.rint(np.linspace(0, len(results[0]['time'])-1,
                                  round(T_FINAL*fps)+1)).astype(int)

    # This function updates both panels at the same simulation index
    # so the movements can be compared at the same time.

    def update(k):
        for panel in panels:
            update_panel(panel, k)

    update(snapshot)

    fig.savefig(filename.with_suffix('.png'), dpi=150)

    movie = FuncAnimation(fig, update, frames=indices,
                          interval=1000/fps, blit=False, repeat=False)

    movie.save(filename, writer=FFMpegWriter(
        fps=fps,
        codec='libx264',
        extra_args=['-pix_fmt', 'yuv420p', '-movflags', '+faststart']))

    print('Saved:', filename, flush=True)

    if show:
        plt.show()

    plt.close(fig)


# This is the main function where I run both simulations and
# create the videos using the results from main.py.
# I added options to change the frame rate, select which video
# to generate, and decide whether to display the animation.
#
# First, I check if FFmpeg is installed since it is needed
# to save the videos.
# Then I run both controllers using the same simulation parameters
# and find the sample where the basic controller has its minimum clearance.
#
# I create one video comparing the basic and designed controllers
# and another video showing the designed controller from the side
# and top views. Both videos and their comparison images are
# saved inside the videos folder.

def main():
    parser = argparse.ArgumentParser(description=__doc__)

    parser.add_argument('--fps', type=int, default=15,
                        choices=range(5, 26), metavar='5-25')

    parser.add_argument('--view',
                        choices=['all', 'comparison', 'designed'],
                        default='all')

    parser.add_argument('--show', action='store_true')

    args = parser.parse_args()

    output = Path(__file__).resolve().parent/'videos'
    output.mkdir(exist_ok=True)

    if not FFMpegWriter.isAvailable():
        raise SystemExit('Install FFmpeg: sudo apt install ffmpeg')

    basic = simulate(False)
    designed = simulate(True)

    k = int(np.argmin(basic['clearance']))

    print(f'Basic minimum: {1000*basic["clearance"].min():.3f} mm',
          flush=True)

    print(f'Designed minimum: {1000*designed["clearance"].min():.3f} mm',
          flush=True)

    if args.view in ('all', 'comparison'):
        make_animation([basic, designed],
                       ['Basic controller', 'Null-space controller'],
                       [(23, -62), (23, -62)],
                       output/'comparison.mp4',
                       args.fps, k, args.show)

    if args.view in ('all', 'designed'):
        make_animation([designed, designed],
                       ['Designed | side view', 'Designed | top view'],
                       [(0, 0), (90, -90)],
                       output/'designed_views.mp4',
                       args.fps, k, args.show)


# This makes sure the main function only runs when this file
# is executed directly and not when imported into another file.

if __name__ == '__main__':
    main()
