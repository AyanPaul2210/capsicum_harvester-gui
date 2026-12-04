#!/usr/bin/env python3
"""
Forward Kinematics Calculator for the RoboArm (5-DOF).

Uses the exact URDF link lengths and Product-of-Exponentials (PoE) formulation
from ik.py to compute the end-effector position for any given joint angles.

Usage:
    python3 fk_calculator.py                         # interactive mode
    python3 fk_calculator.py 0 -11 53 0 31           # angles in degrees
    python3 fk_calculator.py --rad 0 -0.19 0.93 0 0.54  # angles in radians
"""
import numpy as np
import sys


# ── URDF link lengths (metres) — matches ik.py exactly ──────────
L1 = 0.182644   # base → joint2  (joint1 Z 0.017144 + joint2 Z 0.1655)
L2 = 0.22112    # joint2 → joint3
L3 = 0.128      # joint3 → joint4
L4 = 0.095      # joint4 → joint5
L5 = 0.041      # joint5 → wrist tip
EE = 0.1        # ee_offset (gripper extension)

TOTAL_HEIGHT = L1 + L2 + L3 + L4 + L5 + EE   # 0.767764 m at home


# ── PoE helpers ─────────────────────────────────────────────────
def skew(v):
    return np.array([
        [0,    -v[2],  v[1]],
        [v[2],  0,    -v[0]],
        [-v[1], v[0],  0   ]
    ])


def matrix_exp(S, theta):
    w, v = S[:3], S[3:]
    if np.linalg.norm(w) < 1e-6:
        T = np.eye(4)
        T[:3, 3] = v * theta
        return T
    so3 = skew(w)
    so3_sq = so3 @ so3
    R = np.eye(3) + np.sin(theta) * so3 + (1 - np.cos(theta)) * so3_sq
    G = np.eye(3) * theta + (1 - np.cos(theta)) * so3 + (theta - np.sin(theta)) * so3_sq
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = G @ v
    return T


# ── Screw axes (space frame) and home configuration ────────────
M = np.eye(4)
M[2, 3] = TOTAL_HEIGHT

S_list = np.array([
    [0,  0, 1, 0, 0, 0],                                       # joint1 – Z rotation
    [1,  0, 0, 0, L1, 0],                                      # joint2 – X rotation at height L1
    [-1, 0, 0, 0, -(L1 + L2), 0],                              # joint3 – -X rotation
    [0,  0, 1, 0, 0, 0],                                       # joint4 – Z rotation
    [-1, 0, 0, 0, -(L1 + L2 + L3 + L4), 0],                    # joint5 – -X rotation
]).T  # shape (6, 5)


def fk(theta_rad):
    """Return 4×4 homogeneous transform of ee_link given joint angles in radians."""
    T = np.eye(4)
    for i in range(5):
        T = T @ matrix_exp(S_list[:, i], theta_rad[i])
    return T @ M


def compute(theta_deg):
    """Convenience: accept degrees, return position + full transform."""
    theta_rad = np.deg2rad(theta_deg)
    T = fk(theta_rad)
    pos = T[:3, 3]
    return pos, T


# ── CLI ─────────────────────────────────────────────────────────
def print_result(label, theta_deg):
    pos, T = compute(theta_deg)
    print(f"\n{'─' * 50}")
    print(f"Joint angles (deg): {list(theta_deg)}")
    print(f"Joint angles (rad): {[f'{np.deg2rad(a):.4f}' for a in theta_deg]}")
    print(f"{'─' * 50}")
    print(f"EE position (m):  x={pos[0]:.4f},  y={pos[1]:.4f},  z={pos[2]:.4f}")
    print(f"Distance from origin: {np.linalg.norm(pos):.4f} m")
    print(f"\nFull 4×4 transform:\n{np.array2string(T, precision=4, suppress_small=True)}")
    print(f"{'─' * 50}\n")
    return pos


def main():
    args = sys.argv[1:]

    # Direct CLI usage
    if args:
        use_rad = False
        if args[0] == '--rad':
            use_rad = True
            args = args[1:]
        if len(args) != 5:
            print("Error: provide exactly 5 joint angles.")
            print("Usage: python3 fk_calculator.py [--rad] j1 j2 j3 j4 j5")
            sys.exit(1)
        vals = [float(a) for a in args]
        if use_rad:
            theta_deg = np.rad2deg(vals)
        else:
            theta_deg = np.array(vals)
        print_result("Result", theta_deg)
        return

    # Interactive mode
    print("RoboArm FK Calculator  (type 'q' to quit)")
    print(f"Total arm height at home: {TOTAL_HEIGHT:.4f} m\n")
    while True:
        try:
            raw = input("Enter 5 joint angles in degrees (j1 j2 j3 j4 j5): ").strip()
        except (EOFError, KeyboardInterrupt):
            break
        if raw.lower() in ('q', 'quit', 'exit'):
            break
        parts = raw.replace(',', ' ').split()
        if len(parts) != 5:
            print("  ⚠  Need exactly 5 values.")
            continue
        try:
            theta_deg = np.array([float(p) for p in parts])
        except ValueError:
            print("  ⚠  Could not parse numbers.")
            continue
        print_result("Result", theta_deg)


if __name__ == '__main__':
    main()
