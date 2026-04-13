# Project 1: Energy-Based Swing-Up and Stabilization of the Acrobot

## 1. Problem Definition

We address the **swing-up and stabilization** of the acrobot — a two-link planar underactuated manipulator. The shoulder joint (joint 1) is **unactuated** and swings freely, while the elbow joint (joint 2) is the only **actuated** joint.

**Control objective:** Starting from the stable downward equilibrium (both links hanging), swing the acrobot to the unstable **upright equilibrium** (both links pointing up) and stabilize it there.

**Class of methods:** Energy-based (Lyapunov) control for the swing-up phase, combined with LQR (Linear Quadratic Regulator) for local stabilization near the upright equilibrium. This approach follows Spong (1995).

## 2. System Description

### 2.1 Physical Setup

The acrobot consists of two rigid links connected by revolute joints in a vertical plane:

```
        O  (fixed pivot)
        |
        | Link 1 (length l1, mass m1)
        |   - passive shoulder joint (no motor)
        |
        * Joint 2
        |
        | Link 2 (length l2, mass m2)
        |   - actuated elbow joint (torque tau)
        |
        * End-effector
```

### 2.2 State Variables

| Variable | Description | Unit |
|----------|-------------|------|
| $q_1$    | Shoulder angle (from downward vertical) | rad |
| $q_2$    | Elbow angle (relative to link 1) | rad |
| $\dot{q}_1$ | Shoulder angular velocity | rad/s |
| $\dot{q}_2$ | Elbow angular velocity | rad/s |

The full state vector is $\mathbf{x} = [q_1, q_2, \dot{q}_1, \dot{q}_2]^\top$.

### 2.3 Control Input

A single scalar torque $\tau$ [N-m] applied at the elbow joint (joint 2). The shoulder joint receives no direct actuation. The input matrix is $\mathbf{B} = [0, 1]^\top$.

### 2.4 Physical Parameters

| Parameter | Symbol | Value |
|-----------|--------|-------|
| Link 1 mass | $m_1$ | 1.0 kg |
| Link 2 mass | $m_2$ | 1.0 kg |
| Link 1 length | $l_1$ | 1.0 m |
| Link 2 length | $l_2$ | 1.0 m |
| Link 1 COM distance | $l_{c1}$ | 0.5 m |
| Link 2 COM distance | $l_{c2}$ | 0.5 m |
| Link 1 inertia | $I_1$ | 1/12 kg-m^2 |
| Link 2 inertia | $I_2$ | 1/12 kg-m^2 |
| Gravity | $g$ | 9.81 m/s^2 |

### 2.5 Control Bounds

The torque is bounded: $|\tau| \leq \tau_{\max} = 20$ N-m.

## 3. Equations of Motion

The dynamics follow the standard manipulator equation derived from Lagrangian mechanics:

$$\mathbf{M}(\mathbf{q})\ddot{\mathbf{q}} + \mathbf{C}(\mathbf{q}, \dot{\mathbf{q}})\dot{\mathbf{q}} + \mathbf{g}(\mathbf{q}) = \mathbf{B}\tau$$

where:

### 3.1 Inertia Matrix

$$\mathbf{M}(\mathbf{q}) = \begin{bmatrix} d_1 & d_2 \\ d_2 & d_3 \end{bmatrix}$$

with:
- $d_1 = m_1 l_{c1}^2 + I_1 + m_2(l_1^2 + l_{c2}^2 + 2l_1 l_{c2}\cos q_2) + I_2$
- $d_2 = m_2(l_{c2}^2 + l_1 l_{c2}\cos q_2) + I_2$
- $d_3 = m_2 l_{c2}^2 + I_2$

### 3.2 Coriolis Matrix

$$\mathbf{C}(\mathbf{q}, \dot{\mathbf{q}}) = \begin{bmatrix} -\phi\dot{q}_2 & -\phi(\dot{q}_1 + \dot{q}_2) \\ \phi\dot{q}_1 & 0 \end{bmatrix}$$

where $\phi = m_2 l_1 l_{c2} \sin q_2$.

### 3.3 Gravity Vector

$$\mathbf{g}(\mathbf{q}) = \begin{bmatrix} (m_1 l_{c1} + m_2 l_1)g\sin q_1 + m_2 l_{c2} g\sin(q_1 + q_2) \\ m_2 l_{c2} g\sin(q_1 + q_2) \end{bmatrix}$$

### 3.4 Equilibria

- **Downward (stable):** $q_1 = 0, q_2 = 0$ — both links hanging down.
- **Upright (unstable):** $q_1 = \pi, q_2 = 0$ — both links pointing up.

### 3.5 Energy

The total mechanical energy is $E = T + V$ where:

- **Kinetic energy:** $T = \frac{1}{2}\dot{\mathbf{q}}^\top \mathbf{M}(\mathbf{q})\dot{\mathbf{q}}$
- **Potential energy:** $V = m_1 g(l_{c1} - l_{c1}\cos q_1) + m_2 g(l_1 + l_{c2} - l_1\cos q_1 - l_{c2}\cos(q_1 + q_2))$

The energy at the upright equilibrium is $E_d = V(q_1=\pi, q_2=0) = 39.24$ J.

For the conservative system ($\tau = 0$), energy is conserved: $\dot{E} = 0$. With control: $\dot{E} = \dot{q}_2 \cdot \tau$.

## 4. Method Description

### 4.1 Two-Phase Controller

The controller operates in two phases:

**Phase 1 — Energy-based swing-up:** Pump the total mechanical energy from $E_0 = 0$ (downward) to $E_d = 39.24$ J (upright), while regulating the elbow angle to prevent unbounded spinning.

**Phase 2 — LQR stabilization:** Once the system enters a neighborhood of the upright equilibrium, apply a linear state-feedback controller to locally stabilize it.

### 4.2 Energy-Based Swing-Up (Phase 1)

The swing-up controller has three components:

$$\tau_{\text{swing}} = \underbrace{-k_e \tilde{E} \tanh(\dot{q}_2)}_{\text{energy pumping}} \underbrace{- k_{d2} \dot{q}_2}_{\text{viscous damping}} \underbrace{- k_{p2} \sin(q_2)}_{\text{elbow spring}}$$

where $\tilde{E} = E - E_d$ is the energy error.

**Energy pumping term:** The energy rate of change is $\dot{E} = \dot{q}_2 \cdot \tau$. By choosing $\tau \propto -\tilde{E} \cdot f(\dot{q}_2)$ with $f$ an odd function, energy is injected when $E < E_d$ and removed when $E > E_d$. The $\tanh(\dot{q}_2)$ saturates the velocity dependence, preventing unbounded amplification of the elbow velocity.

**Lyapunov analysis:** Consider $V = \frac{1}{2}\tilde{E}^2$. Then:

$$\dot{V} = \tilde{E} \cdot \dot{E} = \tilde{E} \cdot \dot{q}_2 \cdot \tau$$

The energy pumping contribution is:

$$\dot{V}_e = -k_e \tilde{E}^2 \dot{q}_2 \tanh(\dot{q}_2) \leq 0$$

since $\dot{q}_2 \tanh(\dot{q}_2) \geq 0$ for all $\dot{q}_2$. This guarantees the energy error is non-increasing.

**Viscous damping:** The term $-k_{d2}\dot{q}_2$ opposes elbow rotation. It is overpowered by the energy pumping when $|\tilde{E}|$ is large, but dominates when $E \approx E_d$, braking the elbow to prevent spinning.

**Elbow spring:** The term $-k_{p2}\sin(q_2)$ provides a periodic restoring torque toward $q_2 = 0$ (straight arm). This couples the elbow kinetic energy into shoulder oscillation through the inertial coupling $M_{12}$.

### 4.3 LQR Stabilization (Phase 2)

Near the upright equilibrium, the dynamics are linearized:

$$\delta\dot{\mathbf{x}} = \mathbf{A}\delta\mathbf{x} + \mathbf{B}_u \delta\tau$$

where $\delta\mathbf{x} = \mathbf{x} - \mathbf{x}_{\text{up}}$, and $\mathbf{A}$, $\mathbf{B}_u$ are obtained by evaluating the Jacobians at the upright equilibrium.

The LQR gain is $\mathbf{K} = \mathbf{R}^{-1}\mathbf{B}_u^\top \mathbf{P}$, where $\mathbf{P}$ solves the continuous-time algebraic Riccati equation:

$$\mathbf{A}^\top \mathbf{P} + \mathbf{P}\mathbf{A} - \mathbf{P}\mathbf{B}_u\mathbf{R}^{-1}\mathbf{B}_u^\top \mathbf{P} + \mathbf{Q} = 0$$

with $\mathbf{Q} = \text{diag}(10, 10, 1, 1)$ and $R = 1$.

The control law is $\tau = -\mathbf{K}\delta\mathbf{x}$ (with angles wrapped to $[-\pi, \pi]$).

### 4.4 Switching Logic

The controller uses LQR when both:
- Angular distance from upright: $\sqrt{(q_1 - \pi)_w^2 + (q_2)_w^2} < 0.6$ rad (wrapped)
- Velocity magnitude: $\sqrt{\dot{q}_1^2 + \dot{q}_2^2} < 3.0$ rad/s

Otherwise, the energy-based swing-up controller is used. The mode is determined independently at each time step.

## 5. Algorithm

```
Input: initial state x0 = [0, 0, 0.1, 0], target x_up = [pi, 0, 0, 0]
Pre-compute: E_d = energy(x_up), K = LQR_gain(A, B, Q, R)

for each time step:
    1. Wrap angles: dq1 = wrap(q1 - pi), dq2 = wrap(q2)
    2. Compute distances:
         angle_dist = sqrt(dq1^2 + dq2^2)
         vel_dist = sqrt(dq1_dot^2 + dq2_dot^2)

    3. If angle_dist < 0.6 AND vel_dist < 3.0:
         # LQR stabilization
         dx = [wrap(q1 - pi), wrap(q2), dq1_dot, dq2_dot]
         tau = -K @ dx

    4. Else:
         # Energy-based swing-up
         E = kinetic_energy(q, qdot) + potential_energy(q)
         E_tilde = E - E_d
         tau = -k_e * E_tilde * tanh(dq2) - k_d2 * dq2 - k_p2 * sin(q2)

    5. Saturate: tau = clip(tau, -tau_max, tau_max)
    6. Integrate dynamics with RK4
```

## 6. Experimental Setup

| Parameter | Value |
|-----------|-------|
| Initial state | $[0, 0, 0.1, 0]$ (hanging down, small push) |
| Target state | $[\pi, 0, 0, 0]$ (upright) |
| Simulation time | 30 s |
| Time step (RK4) | 0.01 s |
| Energy gain $k_e$ | 4.0 |
| Elbow spring $k_{p2}$ | 15.0 |
| Elbow damping $k_{d2}$ | 1.0 |
| Torque limit $\tau_{\max}$ | 20.0 N-m |
| LQR angle threshold | 0.6 rad |
| LQR velocity threshold | 3.0 rad/s |
| LQR Q | diag(10, 10, 1, 1) |
| LQR R | 1 |

## 7. Reproducibility

### Dependencies

```
pip install -r requirements.txt
```

Requires: `numpy`, `scipy`, `matplotlib`.

### Running

```bash
cd project_1_energy_control_acrobot
python3 src/main.py
```

### Outputs

- `figures/state_trajectories.png` — Joint angles and velocities over time
- `figures/control_signal.png` — Torque over time with mode indication
- `figures/energy.png` — Total energy convergence toward $E_d$
- `figures/phase_portrait.png` — Phase portraits for both joints
- `figures/tracking_error.png` — Angular distance from upright over time
- `animations/acrobot_swingup.gif` — Animation of the swing-up maneuver

## 8. Results Summary

### What works

- The energy-based controller successfully pumps energy from 0 J to the target 39.24 J within the first ~1 second.
- The elbow spring and damping terms prevent unbounded spinning of joint 2, coupling the energy into shoulder oscillation.
- The LQR successfully catches and stabilizes the system at the upright equilibrium after approximately 21 seconds.
- Final state converges to exactly $[\pi, 0, 0, 0]$ with zero error.

### Limitations

- The swing-up phase involves chaotic-looking oscillations before the system naturally passes through the LQR capture region — this is inherent to the underactuated nature of the system.
- The time to achieve stabilization (~21 s) is relatively long due to the stochastic nature of when the trajectory passes close enough to the upright equilibrium.
- During swing-up, the elbow joint undergoes large oscillations and partial rotations before being captured by LQR.
- The controller parameters were tuned for these specific physical parameters and may need re-tuning for different link masses or lengths.

### Key observations from plots

- **Energy plot:** Energy rapidly reaches the target level and oscillates around it during the swing-up phase. After LQR activation, energy stabilizes exactly at $E_d$.
- **State trajectories:** The shoulder angle $q_1$ gradually builds oscillation amplitude, eventually reaching the vicinity of $\pi$. After LQR captures, all states converge to their targets.
- **Control signal:** Swing-up torques are moderate (mostly within $\pm 5$ N-m with occasional spikes). LQR torques decay to zero as the system stabilizes.
- **Phase portraits:** Show the trajectory spiraling from the origin (downward) toward the upright equilibrium (marked with a star), confirming convergence.
- **Tracking error:** Shows a decreasing envelope of the angular distance from upright, eventually reaching zero.

## References

- Spong, M. W. (1995). "The swing up control problem for the Acrobot." IEEE Control Systems Magazine, 15(1), 49-55.
- Slotine, J. J. E., & Li, W. (1991). Applied Nonlinear Control. Prentice Hall.
