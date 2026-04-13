import numpy as np
import matplotlib.pyplot as plt
import sys, os
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
import configs.params as p
from src.system import desired_energy

FIGURES_DIR = os.path.join(os.path.dirname(__file__), '..', 'figures')


def wrap_angle(theta):
    return (theta + np.pi) % (2 * np.pi) - np.pi


def plot_state_trajectories(t, x, mode_arr, save=True):
    """Plot q1, q2 (wrapped), dq1, dq2 over time with controller mode shading."""
    fig, axes = plt.subplots(2, 2, figsize=(12, 8), sharex=True)
    labels = [r'$q_1$ [rad]', r'$q_2$ [rad]',
              r'$\dot{q}_1$ [rad/s]', r'$\dot{q}_2$ [rad/s]']
    targets = [np.pi, 0.0, 0.0, 0.0]
    colors = ['#1f77b4', '#ff7f0e', '#2ca02c', '#d62728']

    # Prepare display data: wrap q2 for readability
    x_display = x.copy()
    x_display[:, 1] = wrap_angle(x[:, 1])

    mode_arr_np = np.array(mode_arr)
    lqr_mask = mode_arr_np == 'lqr'

    for i, ax in enumerate(axes.flat):
        ax.plot(t, x_display[:, i], color=colors[i], linewidth=1.2, label=labels[i])
        ax.axhline(targets[i], color='gray', linestyle='--', alpha=0.6, label='Target')
        ax.set_ylabel(labels[i], fontsize=12)
        ax.legend(fontsize=9, loc='upper right')
        ax.grid(True, alpha=0.3)

    # Shade LQR regions after setting y-limits
    for ax in axes.flat:
        if np.any(lqr_mask):
            ymin, ymax = ax.get_ylim()
            ax.fill_between(t, ymin, ymax, where=lqr_mask,
                          alpha=0.1, color='green', label='_nolegend_')
            ax.set_ylim(ymin, ymax)

    axes[1, 0].set_xlabel('Time [s]', fontsize=12)
    axes[1, 1].set_xlabel('Time [s]', fontsize=12)
    fig.suptitle('Acrobot State Trajectories', fontsize=14, fontweight='bold')
    plt.tight_layout()

    if save:
        os.makedirs(FIGURES_DIR, exist_ok=True)
        fig.savefig(os.path.join(FIGURES_DIR, 'state_trajectories.png'), dpi=150, bbox_inches='tight')
    return fig


def plot_control_signal(t, tau, mode_arr, save=True):
    """Plot control torque over time with mode indication."""
    fig, ax = plt.subplots(figsize=(10, 4))

    mode_arr_np = np.array(mode_arr)
    swing_mask = mode_arr_np == 'swing_up'
    lqr_mask = mode_arr_np == 'lqr'

    ax.plot(t[swing_mask], tau[swing_mask], '.', color='#1f77b4',
            markersize=0.8, label='Swing-up', rasterized=True)
    ax.plot(t[lqr_mask], tau[lqr_mask], '.', color='#2ca02c',
            markersize=0.8, label='LQR', rasterized=True)

    ax.axhline(p.tau_max, color='red', linestyle='--', alpha=0.5, label=f'Saturation (±{p.tau_max} N·m)')
    ax.axhline(-p.tau_max, color='red', linestyle='--', alpha=0.5)

    ax.set_xlabel('Time [s]', fontsize=12)
    ax.set_ylabel(r'Torque $\tau$ [N·m]', fontsize=12)
    ax.set_title('Control Signal', fontsize=14, fontweight='bold')
    ax.legend(fontsize=10)
    ax.grid(True, alpha=0.3)
    plt.tight_layout()

    if save:
        os.makedirs(FIGURES_DIR, exist_ok=True)
        fig.savefig(os.path.join(FIGURES_DIR, 'control_signal.png'), dpi=150, bbox_inches='tight')
    return fig


def plot_energy(t, energy_arr, save=True):
    """Plot total energy over time vs desired energy."""
    E_d = desired_energy()

    fig, ax = plt.subplots(figsize=(10, 4))
    ax.plot(t, energy_arr, color='#1f77b4', linewidth=1.2, label='Total energy $E(t)$')
    ax.axhline(E_d, color='red', linestyle='--', linewidth=1.5, label=f'Desired energy $E_d = {E_d:.2f}$ J')

    ax.set_xlabel('Time [s]', fontsize=12)
    ax.set_ylabel('Energy [J]', fontsize=12)
    ax.set_title('Energy Convergence During Swing-Up', fontsize=14, fontweight='bold')
    ax.legend(fontsize=10)
    ax.grid(True, alpha=0.3)
    plt.tight_layout()

    if save:
        os.makedirs(FIGURES_DIR, exist_ok=True)
        fig.savefig(os.path.join(FIGURES_DIR, 'energy.png'), dpi=150, bbox_inches='tight')
    return fig


def plot_phase_portrait(x, save=True):
    """Plot phase portrait (q1, dq1) with color gradient for time."""
    fig, axes = plt.subplots(1, 2, figsize=(12, 5))
    N = len(x)
    colors = np.linspace(0, 1, N)

    # Joint 1 phase portrait
    sc1 = axes[0].scatter(wrap_angle(x[:, 0] - np.pi), x[:, 2],
                          c=colors, cmap='viridis', s=0.5, rasterized=True)
    axes[0].plot(0, 0, 'r*', markersize=15, label='Upright equilibrium')
    axes[0].set_xlabel(r'$q_1 - \pi$ [rad]', fontsize=12)
    axes[0].set_ylabel(r'$\dot{q}_1$ [rad/s]', fontsize=12)
    axes[0].set_title('Phase Portrait: Joint 1', fontsize=12, fontweight='bold')
    axes[0].legend(fontsize=9)
    axes[0].grid(True, alpha=0.3)

    # Joint 2 phase portrait
    sc2 = axes[1].scatter(wrap_angle(x[:, 1]), x[:, 3],
                          c=colors, cmap='viridis', s=0.5, rasterized=True)
    axes[1].plot(0, 0, 'r*', markersize=15, label='Upright equilibrium')
    axes[1].set_xlabel(r'$q_2$ [rad]', fontsize=12)
    axes[1].set_ylabel(r'$\dot{q}_2$ [rad/s]', fontsize=12)
    axes[1].set_title('Phase Portrait: Joint 2', fontsize=12, fontweight='bold')
    axes[1].legend(fontsize=9)
    axes[1].grid(True, alpha=0.3)

    cbar = fig.colorbar(sc2, ax=axes, label='Normalized time')
    fig.suptitle('Phase Portraits with Time-Gradient Coloring', fontsize=14, fontweight='bold')
    plt.tight_layout()

    if save:
        os.makedirs(FIGURES_DIR, exist_ok=True)
        fig.savefig(os.path.join(FIGURES_DIR, 'phase_portrait.png'), dpi=150, bbox_inches='tight')
    return fig


def plot_tracking_error(t, x, save=True):
    """Plot angular distance from upright equilibrium over time."""
    dq1 = wrap_angle(x[:, 0] - np.pi)
    dq2 = wrap_angle(x[:, 1])
    angle_error = np.sqrt(dq1**2 + dq2**2)

    fig, ax = plt.subplots(figsize=(10, 4))
    ax.plot(t, angle_error, color='#d62728', linewidth=1.0)
    ax.axhline(0, color='gray', linestyle='--', alpha=0.5)

    ax.set_xlabel('Time [s]', fontsize=12)
    ax.set_ylabel('Angular error [rad]', fontsize=12)
    ax.set_title('Distance from Upright Equilibrium', fontsize=14, fontweight='bold')
    ax.grid(True, alpha=0.3)
    plt.tight_layout()

    if save:
        os.makedirs(FIGURES_DIR, exist_ok=True)
        fig.savefig(os.path.join(FIGURES_DIR, 'tracking_error.png'), dpi=150, bbox_inches='tight')
    return fig


def generate_all_plots(t, x, tau, energy_arr, mode_arr):
    """Generate and save all plots."""
    plot_state_trajectories(t, x, mode_arr)
    plot_control_signal(t, tau, mode_arr)
    plot_energy(t, energy_arr)
    plot_phase_portrait(x)
    plot_tracking_error(t, x)
    plt.close('all')
    print(f"All plots saved to {os.path.abspath(FIGURES_DIR)}")
