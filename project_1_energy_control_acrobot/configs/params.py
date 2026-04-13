import numpy as np

# ============================================================
# Physical parameters of the acrobot
# ============================================================
m1 = 1.0        # mass of link 1 [kg]
m2 = 1.0        # mass of link 2 [kg]
l1 = 1.0        # length of link 1 [m]
l2 = 1.0        # length of link 2 [m]
lc1 = 0.5       # distance to COM of link 1 [m]
lc2 = 0.5       # distance to COM of link 2 [m]
I1 = 1.0 / 12.0 # moment of inertia of link 1 about its COM [kg*m^2]
I2 = 1.0 / 12.0 # moment of inertia of link 2 about its COM [kg*m^2]
g = 9.81         # gravitational acceleration [m/s^2]

# ============================================================
# Controller parameters
# ============================================================
# Energy-based swing-up gain
k_e = 4.0

# Elbow restoring spring gain
k_p2 = 15.0

# Elbow viscous damping gain
k_d2 = 1.0

# Torque saturation
tau_max = 20.0

# LQR weighting matrices
Q = np.diag([10.0, 10.0, 1.0, 1.0])
R = np.array([[1.0]])

# Switching thresholds for LQR activation
switch_threshold = 0.6       # angle distance from upright [rad]
switch_vel_threshold = 3.0   # velocity magnitude [rad/s]

# ============================================================
# Simulation parameters
# ============================================================
t_final = 30.0    # simulation duration [s]
dt = 0.01         # time step for recording [s]
x0 = np.array([0.0, 0.0, 0.1, 0.0])  # initial state [q1, q2, dq1, dq2] (small push)

# Upright equilibrium: both links pointing up
x_upright = np.array([np.pi, 0.0, 0.0, 0.0])
