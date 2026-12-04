"""
A2: Inertial dead reckoning using IMU only.

Usage:
    python a2_trajectory.py <folder>

Outputs:
    fig1_with_calibration.png
    fig2_without_calibration.png
"""

import sys
import glob
import os
import numpy as np
import pandas as pd
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

# --------------------------------------------------
# A1 calibration
# --------------------------------------------------

b_a = np.array([-2.54e-2, 5.46e-2, 1.25e-2])
S_a = np.array([1.39e-4, -5.88e-4, 5.27e-5])

b_g = np.array([-5.01e-3, -3.47e-4, -2.95e-3])

g = 9.8126

folder = sys.argv[1]


# --------------------------------------------------
# data loading
# --------------------------------------------------

def load(path):

    d = pd.read_csv(path)

    t = d["field.header.stamp"].values * 1e-9
    t = t - t[0]

    acc = d[
        [f"field.linear_acceleration.{c}" for c in "xyz"]
    ].values

    gyr = d[
        [f"field.angular_velocity.{c}" for c in "xyz"]
    ].values

    return t, acc, gyr


# --------------------------------------------------
# quaternion math
# --------------------------------------------------

def quat_mul(p, q):

    return np.array([
        p[3]*q[0] + p[0]*q[3] + p[1]*q[2] - p[2]*q[1],
        p[3]*q[1] - p[0]*q[2] + p[1]*q[3] + p[2]*q[0],
        p[3]*q[2] + p[0]*q[1] - p[1]*q[0] + p[2]*q[3],
        p[3]*q[3] - p[0]*q[0] - p[1]*q[1] - p[2]*q[2]
    ])


def quat_to_R(q):

    x, y, z, w = q

    return np.array([
        [1-2*(y*y+z*z), 2*(x*y-z*w),   2*(x*z+y*w)],
        [2*(x*y+z*w),   1-2*(x*x+z*z), 2*(y*z-x*w)],
        [2*(x*z-y*w),   2*(y*z+x*w),   1-2*(x*x+y*y)]
    ])


# --------------------------------------------------
# initial attitude
# --------------------------------------------------

def initial_rotation(acc0):

    z = acc0 / np.linalg.norm(acc0)

    x = np.array([1.0, 0.0, 0.0])

    x = x - np.dot(x, z) * z

    x /= np.linalg.norm(x)

    y = np.cross(z, x)

    return np.column_stack((x, y, z)).T


# --------------------------------------------------
# inertial navigation
# --------------------------------------------------

def trajectory(t, acc, gyr, calibrate=True, t_init=0.5):

    if calibrate:

        acc = (acc - b_a) / (1.0 + S_a)

        gyr = gyr - b_g

    # initial attitude from gravity

    acc0 = acc[t < t_init].mean(axis=0)

    R0 = initial_rotation(acc0)

    q = np.array([0., 0., 0., 1.])

    vel = np.zeros(3)

    pos = np.zeros(3)

    pos_hist = [pos.copy()]

    for i in range(1, len(t)):

        dt = t[i] - t[i-1]

        # -------------------------
        # attitude update
        # -------------------------

        th = gyr[i] * dt

        n = np.linalg.norm(th)

        if n > 1e-12:

            dq = np.r_[
                th/n * np.sin(n/2),
                np.cos(n/2)
            ]

        else:

            dq = np.array([0.,0.,0.,1.])

        q = quat_mul(q, dq)

        q /= np.linalg.norm(q)

        R = R0 @ quat_to_R(q)

        # -------------------------
        # accel to world frame
        # -------------------------

        a_world = R @ acc[i]

        # remove gravity

        a_world = a_world - np.array([0, 0, g])

        # -------------------------
        # integrate
        # -------------------------

        vel += a_world * dt

        pos += vel * dt

        pos_hist.append(pos.copy())

    return np.array(pos_hist)


# --------------------------------------------------
# run all files
# --------------------------------------------------

files = sorted(glob.glob(os.path.join(folder, "*.csv")))

rows = []

for calibrate, title, fn in [

    (True,
     "Figure 1: calibrated IMU",
     "fig1_with_calibration.png"),

    (False,
     "Figure 2: raw IMU",
     "fig2_without_calibration.png")

]:

    plt.figure(figsize=(7, 6))

    for f in files:

        t, acc, gyr = load(f)

        P = trajectory(
            t,
            acc,
            gyr,
            calibrate=calibrate
        )

        label = os.path.basename(f)[:-4]

        plt.plot(
            P[:,0],
            P[:,1],
            label=label
        )

        plt.plot(
            P[0,0],
            P[0,1],
            'go'
        )

        plt.plot(
            P[-1,0],
            P[-1,1],
            'rs'
        )

        drift = np.linalg.norm(P[-1,:2])

        rows.append(
            (
                label,
                "calibrated" if calibrate else "uncalibrated",
                drift
            )
        )

    plt.axis("equal")
    plt.grid(True, alpha=0.3)

    plt.xlabel("x [m]")
    plt.ylabel("y [m]")

    plt.title(title)

    plt.legend(fontsize=7)

    plt.tight_layout()

    plt.savefig(fn, dpi=150)

    plt.close()


print()
print("Trajectory summary")
print()

print(f"{'run':25s} {'variant':15s} {'final position [m]':>20s}")

for r in rows:

    print(
        f"{r[0]:25s} "
        f"{r[1]:15s} "
        f"{r[2]:20.2f}"
    )