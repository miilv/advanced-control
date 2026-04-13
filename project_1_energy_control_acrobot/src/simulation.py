import numpy as np
import sys, os
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
import configs.params as p
from src.system import dynamics, total_energy, desired_energy
from src.controller import AcrobotController


def simulate():
    """
    Run the acrobot simulation using fixed-step RK4 integration.

    Returns:
        t_arr:      (N,) time array
        x_arr:      (N, 4) state array [q1, q2, dq1, dq2]
        tau_arr:    (N,) control torque array
        energy_arr: (N,) total energy array
        mode_arr:   (N,) controller mode ('swing_up' or 'lqr')
    """
    controller = AcrobotController()

    N = int(p.t_final / p.dt) + 1
    t_arr = np.linspace(0, p.t_final, N)
    x_arr = np.zeros((N, 4))
    tau_arr = np.zeros(N)
    energy_arr = np.zeros(N)
    mode_arr = []

    x = p.x0.copy()
    E_d = desired_energy()

    for i in range(N):
        x_arr[i] = x
        tau = controller.compute_torque(x)
        tau_arr[i] = tau
        energy_arr[i] = total_energy(x[:2], x[2:])
        mode_arr.append(controller.mode)

        if i < N - 1:
            # RK4 integration step
            dt = t_arr[i + 1] - t_arr[i]
            k1 = np.array(dynamics(t_arr[i], x, tau))
            k2 = np.array(dynamics(t_arr[i] + dt / 2, x + dt / 2 * k1, tau))
            k3 = np.array(dynamics(t_arr[i] + dt / 2, x + dt / 2 * k2, tau))
            k4 = np.array(dynamics(t_arr[i] + dt, x + dt * k3, tau))
            x = x + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4)

    return t_arr, x_arr, tau_arr, energy_arr, mode_arr
