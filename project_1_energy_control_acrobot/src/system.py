import numpy as np
from scipy import linalg
import sys, os
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
import configs.params as p


def inertia_matrix(q):
    """Compute the 2x2 inertia matrix M(q)."""
    q2 = q[1]
    d1 = p.m1 * p.lc1**2 + p.I1 + p.m2 * (p.l1**2 + p.lc2**2 + 2 * p.l1 * p.lc2 * np.cos(q2)) + p.I2
    d2 = p.m2 * (p.lc2**2 + p.l1 * p.lc2 * np.cos(q2)) + p.I2
    d3 = p.m2 * p.lc2**2 + p.I2
    return np.array([[d1, d2],
                     [d2, d3]])


def coriolis_matrix(q, qdot):
    """Compute the 2x2 Coriolis and centrifugal matrix C(q, qdot)."""
    q2 = q[1]
    h = -p.m2 * p.l1 * p.lc2 * np.sin(q2)
    return np.array([[h * qdot[1], h * (qdot[0] + qdot[1])],
                     [-h * qdot[0], 0.0]])


def gravity_vector(q):
    """Compute the gravity vector g(q) = dV/dq (standard manipulator equation convention)."""
    q1, q2 = q[0], q[1]
    g1 = (p.m1 * p.lc1 + p.m2 * p.l1) * p.g * np.sin(q1) + p.m2 * p.lc2 * p.g * np.sin(q1 + q2)
    g2 = p.m2 * p.lc2 * p.g * np.sin(q1 + q2)
    return np.array([g1, g2])


def potential_energy(q):
    """Compute potential energy V(q). Zero reference: both links hanging down (q1=0, q2=0)."""
    q1, q2 = q[0], q[1]
    y1 = -p.lc1 * np.cos(q1)
    y2 = -p.l1 * np.cos(q1) - p.lc2 * np.cos(q1 + q2)
    # Reference: hanging down
    y1_ref = -p.lc1
    y2_ref = -p.l1 - p.lc2
    return p.m1 * p.g * (y1 - y1_ref) + p.m2 * p.g * (y2 - y2_ref)


def kinetic_energy(q, qdot):
    """Compute kinetic energy T(q, qdot) = 0.5 * qdot^T M(q) qdot."""
    M = inertia_matrix(q)
    return 0.5 * qdot @ M @ qdot


def total_energy(q, qdot):
    """Compute total mechanical energy E = T + V."""
    return kinetic_energy(q, qdot) + potential_energy(q)


def desired_energy():
    """Energy at the upright equilibrium (q1=pi, q2=0, qdot=0)."""
    q_up = np.array([np.pi, 0.0])
    qdot_zero = np.array([0.0, 0.0])
    return total_energy(q_up, qdot_zero)


def dynamics(t, state, tau):
    """
    Compute state derivative: xdot = f(x, tau).

    state = [q1, q2, dq1, dq2]
    tau   = scalar torque applied at joint 2

    Returns: [dq1, dq2, ddq1, ddq2]
    """
    q = state[:2]
    qdot = state[2:]

    M = inertia_matrix(q)
    C = coriolis_matrix(q, qdot)
    gv = gravity_vector(q)

    # B = [0, 1]^T: only joint 2 is actuated
    tau_vec = np.array([0.0, tau])

    # M * qddot = tau_vec - C * qdot - g
    qddot = np.linalg.solve(M, tau_vec - C @ qdot - gv)

    return np.concatenate([qdot, qddot])


def linearize_upright():
    """
    Linearize the acrobot dynamics about the upright equilibrium
    (q1=pi, q2=0, qdot=0, tau=0).

    Returns A (4x4), B (4x1) such that dx_dot = A dx + B du.
    """
    q_up = np.array([np.pi, 0.0])
    qdot_zero = np.array([0.0, 0.0])

    M = inertia_matrix(q_up)
    M_inv = np.linalg.inv(M)

    # Gravity linearization: dg/dq at upright
    # g1 = (m1*lc1 + m2*l1)*g*sin(q1) + m2*lc2*g*sin(q1+q2)
    # g2 = m2*lc2*g*sin(q1+q2)
    # At q1=pi, q2=0: sin(q1)=0, cos(q1)=-1, sin(q1+q2)=0, cos(q1+q2)=-1
    dg1_dq1 = (p.m1 * p.lc1 + p.m2 * p.l1) * p.g * np.cos(np.pi) + p.m2 * p.lc2 * p.g * np.cos(np.pi)
    dg1_dq2 = p.m2 * p.lc2 * p.g * np.cos(np.pi)
    dg2_dq1 = p.m2 * p.lc2 * p.g * np.cos(np.pi)
    dg2_dq2 = p.m2 * p.lc2 * p.g * np.cos(np.pi)

    G = np.array([[dg1_dq1, dg1_dq2],
                  [dg2_dq1, dg2_dq2]])

    # At equilibrium with zero velocity, C(q, 0) = 0, so:
    # M * qddot = -G * dq + B * tau
    # qddot = -M_inv @ G @ dq + M_inv @ B * tau

    A = np.zeros((4, 4))
    A[0:2, 2:4] = np.eye(2)
    A[2:4, 0:2] = -M_inv @ G

    B_input = np.array([0.0, 1.0])
    B = np.zeros((4, 1))
    B[2:4, 0] = M_inv @ B_input

    return A, B


def compute_lqr_gain():
    """Compute the LQR gain matrix K for stabilization about the upright equilibrium."""
    A, B = linearize_upright()
    P = linalg.solve_continuous_are(A, B, p.Q, p.R)
    K = np.linalg.inv(p.R) @ B.T @ P
    return K.flatten()  # shape (4,)
