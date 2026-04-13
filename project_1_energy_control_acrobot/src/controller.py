import numpy as np
import sys, os
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
import configs.params as p
from src.system import total_energy, desired_energy, compute_lqr_gain


def wrap_angle(theta):
    """Wrap angle to [-pi, pi]."""
    return (theta + np.pi) % (2 * np.pi) - np.pi


def energy_swing_up(state):
    """
    Energy-based swing-up controller for the acrobot.

    Three components work together:

    1. Energy pumping: tau_e = -k_e * (E - E_d) * tanh(dq2)
       Drives total mechanical energy toward the upright energy E_d.
       The tanh saturates the velocity dependence, preventing unbounded
       amplification of the elbow velocity.
       Lyapunov analysis: V = 0.5*(E - E_d)^2, V_dot <= 0.

    2. Viscous damping: tau_d = -k_d2 * dq2
       Opposes elbow rotation. Overpowered by the energy term when
       E is far from E_d; takes over when E ≈ E_d, braking the elbow.

    3. Elbow spring: tau_s = -k_p2 * sin(q2)
       Restoring torque toward q2 = 0 (straight arm configuration).
       Couples elbow kinetic energy into shoulder oscillation through
       the inertial coupling between joints.
    """
    q = state[:2]
    qdot = state[2:]
    dq2 = qdot[1]

    E = total_energy(q, qdot)
    E_d = desired_energy()
    E_tilde = E - E_d

    tau_e = -p.k_e * E_tilde * np.tanh(dq2)
    tau_d = -p.k_d2 * dq2
    tau_s = -p.k_p2 * np.sin(q[1])

    return tau_e + tau_d + tau_s


def lqr_stabilize(state, K):
    """LQR stabilization about the upright equilibrium with angle wrapping."""
    dx = state.copy() - p.x_upright
    dx[0] = wrap_angle(dx[0])
    dx[1] = wrap_angle(dx[1])
    return float(-K @ dx)


def is_near_upright(state):
    """Check if the state is within the switching region around the upright equilibrium."""
    dq1 = wrap_angle(state[0] - p.x_upright[0])
    dq2 = wrap_angle(state[1] - p.x_upright[1])
    angle_dist = np.sqrt(dq1**2 + dq2**2)
    vel_dist = np.sqrt(state[2]**2 + state[3]**2)
    return angle_dist < p.switch_threshold and vel_dist < p.switch_vel_threshold


class AcrobotController:
    """
    Two-phase switching controller for the acrobot.

    Phase 1 (swing-up): Energy-based control pumps the system to
    the energy of the upright equilibrium while regulating the elbow.

    Phase 2 (LQR): Linear-quadratic regulator stabilizes the system
    once it enters a neighborhood of the upright position.

    The mode is determined purely by the current state at each time step.
    When the system is near upright with low velocity, LQR is used;
    otherwise, the energy-based swing-up controller is applied.
    """

    def __init__(self):
        self.K = compute_lqr_gain()
        self.mode = 'swing_up'

    def compute_torque(self, state):
        """Compute control torque based on current state."""
        if is_near_upright(state):
            self.mode = 'lqr'
            tau = lqr_stabilize(state, self.K)
        else:
            self.mode = 'swing_up'
            tau = energy_swing_up(state)

        tau = np.clip(tau, -p.tau_max, p.tau_max)
        return float(tau)
