import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
import sys, os
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
import configs.params as p
from src.system import total_energy, desired_energy

ANIMATIONS_DIR = os.path.join(os.path.dirname(__file__), '..', 'animations')


def forward_kinematics(q):
    """Compute joint and end-effector positions from joint angles."""
    q1, q2 = q[0], q[1]
    x1 = p.l1 * np.sin(q1)
    y1 = -p.l1 * np.cos(q1)
    x2 = x1 + p.l2 * np.sin(q1 + q2)
    y2 = y1 - p.l2 * np.cos(q1 + q2)
    return np.array([0, x1, x2]), np.array([0, y1, y2])


def generate_animation(t, x, tau, mode_arr, skip=8, save=True):
    """
    Generate an animation of the acrobot swing-up.

    Args:
        t:         time array
        x:         state array (N, 4)
        tau:       torque array (N,)
        mode_arr:  controller mode array (N,)
        skip:      frame skip for speed (animate every `skip`-th step)
        save:      whether to save to file
    """
    E_d = desired_energy()

    fig, ax = plt.subplots(figsize=(6, 6))
    ax.set_xlim(-2.5, 2.5)
    ax.set_ylim(-2.5, 2.5)
    ax.set_aspect('equal')
    ax.grid(True, alpha=0.3)
    ax.set_xlabel('x [m]', fontsize=11)
    ax.set_ylabel('y [m]', fontsize=11)
    ax.set_title('Acrobot Swing-Up Animation', fontsize=13, fontweight='bold')

    # Draw upright target as ghost
    x_up, y_up = forward_kinematics(np.array([np.pi, 0.0]))
    ax.plot(x_up, y_up, 'o--', color='gray', alpha=0.3, linewidth=2,
            markersize=8, label='Target (upright)')

    # Pivot point
    ax.plot(0, 0, 'ks', markersize=10, zorder=5)

    # Links
    line, = ax.plot([], [], 'o-', color='#1f77b4', linewidth=4,
                    markersize=10, markerfacecolor='#ff7f0e', zorder=4)

    # Trace of end-effector
    trace, = ax.plot([], [], '-', color='#ff7f0e', alpha=0.2, linewidth=0.5)
    trace_x, trace_y = [], []

    # Text overlays
    time_text = ax.text(0.02, 0.98, '', transform=ax.transAxes, fontsize=10,
                        verticalalignment='top', fontfamily='monospace',
                        bbox=dict(boxstyle='round,pad=0.3', facecolor='wheat', alpha=0.8))

    ax.legend(loc='lower right', fontsize=9)

    indices = range(0, len(t), skip)
    n_frames = len(list(indices))

    def init():
        line.set_data([], [])
        trace.set_data([], [])
        time_text.set_text('')
        return line, trace, time_text

    def animate(frame_idx):
        i = frame_idx * skip
        if i >= len(t):
            i = len(t) - 1

        q = x[i, :2]
        xs, ys = forward_kinematics(q)
        line.set_data(xs, ys)

        trace_x.append(xs[-1])
        trace_y.append(ys[-1])
        trace.set_data(trace_x, trace_y)

        E = total_energy(x[i, :2], x[i, 2:])
        mode = mode_arr[i] if i < len(mode_arr) else 'unknown'
        mode_label = 'LQR' if mode == 'lqr' else 'Swing-Up'
        time_text.set_text(
            f't = {t[i]:5.2f} s\n'
            f'E = {E:6.2f} J  (target: {E_d:.2f} J)\n'
            f'τ = {tau[i]:6.2f} N·m\n'
            f'Mode: {mode_label}'
        )

        return line, trace, time_text

    anim = FuncAnimation(fig, animate, init_func=init,
                         frames=n_frames, interval=20, blit=True)

    if save:
        os.makedirs(ANIMATIONS_DIR, exist_ok=True)
        filepath = os.path.join(ANIMATIONS_DIR, 'acrobot_swingup.gif')
        print(f"Saving animation to {os.path.abspath(filepath)} ...")
        anim.save(filepath, writer='pillow', fps=30)
        print("Animation saved.")

    plt.close(fig)
    return anim
