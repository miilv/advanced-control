#!/usr/bin/env python3
"""
Acrobot Swing-Up and Stabilization via Energy-Based Control + LQR.

This script runs the full simulation pipeline:
1. Simulates the acrobot with the two-phase controller
2. Generates publication-quality plots
3. Creates an animation of the swing-up maneuver
"""
import sys
import os

# Ensure project root is on the path
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

import numpy as np
import configs.params as p
from src.simulation import simulate
from src.visualization import generate_all_plots
from src.animation import generate_animation
from src.system import desired_energy


def main():
    print("=" * 60)
    print("  Acrobot Swing-Up: Energy-Based Control + LQR")
    print("=" * 60)
    print(f"\nPhysical parameters:")
    print(f"  m1 = {p.m1} kg, m2 = {p.m2} kg")
    print(f"  l1 = {p.l1} m, l2 = {p.l2} m")
    print(f"  g  = {p.g} m/s^2")
    print(f"\nController parameters:")
    print(f"  Energy gain k_e = {p.k_e}")
    print(f"  Torque limit     = ±{p.tau_max} N·m")
    print(f"  Switch threshold = {p.switch_threshold} rad")
    print(f"\nSimulation:")
    print(f"  Duration = {p.t_final} s, dt = {p.dt} s")
    print(f"  x0 = {p.x0}")
    print(f"  Target energy = {desired_energy():.4f} J")

    # Run simulation
    print("\n[1/3] Running simulation...")
    t, x, tau, energy, modes = simulate()

    # Summary
    final_q1_err = abs(((x[-1, 0] - np.pi + np.pi) % (2 * np.pi)) - np.pi)
    final_q2_err = abs(((x[-1, 1] + np.pi) % (2 * np.pi)) - np.pi)
    switch_count = sum(1 for i in range(1, len(modes)) if modes[i] != modes[i-1])
    first_lqr = next((t[i] for i in range(len(modes)) if modes[i] == 'lqr'), None)

    print(f"\n  Final angle error:  |q1-π| = {final_q1_err:.4f} rad, |q2| = {final_q2_err:.4f} rad")
    print(f"  Final energy:       {energy[-1]:.4f} J (target: {desired_energy():.4f} J)")
    print(f"  Mode switches:      {switch_count}")
    if first_lqr is not None:
        print(f"  First LQR activation: t = {first_lqr:.2f} s")
    else:
        print(f"  LQR was never activated (swing-up did not converge)")

    # Generate plots
    print("\n[2/3] Generating plots...")
    generate_all_plots(t, x, tau, energy, modes)

    # Generate animation
    print("\n[3/3] Generating animation...")
    generate_animation(t, x, tau, modes, skip=8)

    print("\nDone! Check figures/ and animations/ directories.")


if __name__ == '__main__':
    main()
