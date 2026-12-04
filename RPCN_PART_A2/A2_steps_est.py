"""
A2: IMU dead reckoning using

    - heading from gyroscope
    - speed from step detection

Comparison:
    1. calibrated IMU
    2. raw IMU

Usage:
    python A2.py <folder>

Outputs:
    fig1_with_calibration.png
    fig2_without_calibration.png
    step_detection.png
"""

import sys
import glob
import os

import numpy as np
import pandas as pd

import matplotlib
matplotlib.use("Agg")

import matplotlib.pyplot as plt

from scipy.signal import butter, filtfilt, find_peaks


# =====================================================
# A1 calibration
# =====================================================

b_a = np.array([
    -2.54e-2,
     5.46e-2,
     1.25e-2
])

S_a = np.array([
     1.39e-4,
    -5.88e-4,
     5.27e-5
])

b_g = np.array([
    -5.01e-3,
    -3.47e-4,
    -2.95e-3
])

g = 9.8126


# =====================================================
# input folder
# =====================================================

folder = sys.argv[1]

files = sorted(
    glob.glob(
        os.path.join(folder, "*.csv")
    )
)

if len(files) == 0:
    raise RuntimeError(
        f"No csv files found in {folder}"
    )


# =====================================================
# load csv
# =====================================================

def load(path):

    d = pd.read_csv(path)

    t = d["field.header.stamp"].values * 1e-9

    t = t - t[0]

    acc = d[
        [f"field.linear_acceleration.{c}"
         for c in "xyz"]
    ].values

    gyr = d[
        [f"field.angular_velocity.{c}"
         for c in "xyz"]
    ].values

    return t, acc, gyr


# =====================================================
# skew matrix
# =====================================================

def skew(w):

    wx, wy, wz = w

    return np.array([
        [0,   -wz,  wy],
        [wz,   0,  -wx],
        [-wy, wx,   0 ]
    ])


# =====================================================
# initial orientation from gravity
# =====================================================

def initial_rotation(acc0):
    """
    world <- body

    gravity fixes roll/pitch.
    yaw = 0
    """

    z = acc0 / np.linalg.norm(acc0)

    x = np.array([1.0, 0.0, 0.0])

    x = x - np.dot(x, z) * z

    x /= np.linalg.norm(x)

    y = np.cross(z, x)

    return np.column_stack((x, y, z)).T


# =====================================================
# speed estimation from walking cadence
# =====================================================

def estimate_speed(t, acc):

    fs = 1.0 / np.median(np.diff(t))

    amag = np.linalg.norm(acc, axis=1)

    amag = amag - np.mean(amag)

    low = 0.7/(fs/2)
    high = 3.0/(fs/2)

    b, a = butter(
        2,
        [low, high],
        btype="band"
    )

    af = filtfilt(b, a, amag)

    peaks, _ = find_peaks(
        af,
        prominence=np.std(af)*0.3,
        distance=int(0.3*fs)
    )

    speed = np.zeros(len(t))

    window = 5.0

    step_length = 0.75

    for i in range(len(t)):

        t0 = t[i] - window/2
        t1 = t[i] + window/2

        nsteps = np.sum(
            (t[peaks] >= t0) &
            (t[peaks] <= t1)
        )

        cadence = nsteps / window

        speed[i] = cadence * step_length

    return speed, peaks, af


# =====================================================
# trajectory
# =====================================================

def trajectory(
        t,
        acc,
        gyr,
        calibrate=True,
        t_init=0.5):

    if calibrate:

        acc = (acc - b_a) / (1 + S_a)

        gyr = gyr - b_g

    speed, peaks, af = estimate_speed(
        t,
        acc
    )

    acc0 = acc[t < t_init].mean(axis=0)

    R = initial_rotation(acc0)

    pos = np.zeros(2)

    traj = [pos.copy()]

    for i in range(1, len(t)):

        dt = t[i] - t[i-1]

        w = gyr[i]

        W = skew(w)

        #
        # first-order matrix integration
        #
        R = R @ (np.eye(3) + W*dt)

        #
        # keep orthonormal
        #
        U, _, Vt = np.linalg.svd(R)

        R = U @ Vt

        #
        # forward speed in body frame
        #
        v_body = np.array([
            speed[i],
            0.0,
            0.0
        ])

        v_world = R @ v_body

        pos += v_world[:2] * dt

        traj.append(pos.copy())

    return (
        np.array(traj),
        speed,
        peaks,
        af
    )


# =====================================================
# plots
# =====================================================

rows = []

for calibrate, title, outfile in [

    (
        True,
        "Figure 1: With IMU calibration",
        "fig1_with_calibration.png"
    ),

    (
        False,
        "Figure 2: Without IMU calibration",
        "fig2_without_calibration.png"
    )

]:

    plt.figure(figsize=(7, 6))

    for k, f in enumerate(files):

        t, acc, gyr = load(f)

        (
            P,
            speed,
            peaks,
            af
        ) = trajectory(
            t,
            acc,
            gyr,
            calibrate
        )

        label = (
            os.path.basename(f)
            .replace(".csv", "")
            .lstrip("_")
        )

        plt.plot(
            P[:, 0],
            P[:, 1],
            linewidth=2,
            label=label
        )

        plt.plot(
            P[0, 0],
            P[0, 1],
            "go"
        )

        plt.plot(
            P[-1, 0],
            P[-1, 1],
            "rs"
        )

        distance = np.sum(
            speed[:-1] * np.diff(t)
        )

        rows.append(
            (
                label,
                "calibrated"
                if calibrate
                else "uncalibrated",
                distance,
                np.linalg.norm(P[-1])
            )
        )

        #
        # save step figure only once
        #
        if calibrate and k == 0:

            plt.figure(figsize=(10, 4))

            plt.plot(
                t,
                af,
                linewidth=1
            )

            plt.plot(
                t[peaks],
                af[peaks],
                "ro"
            )

            plt.xlabel("Time [s]")
            plt.ylabel("Filtered magnitude")

            plt.title("Step detection")

            plt.grid(True)

            plt.tight_layout()

            plt.savefig(
                "step_detection.png",
                dpi=150
            )

            plt.close()

    plt.axis("equal")

    plt.grid(True, alpha=0.3)

    plt.xlabel("x [m]")
    plt.ylabel("y [m]")

    plt.title(title)

    plt.legend(fontsize=7)

    plt.tight_layout()

    plt.savefig(
        outfile,
        dpi=150
    )

    plt.close()


# =====================================================
# summary
# =====================================================

print()

print(
    f"{'run':25s}"
    f"{'variant':15s}"
    f"{'distance[m]':>15s}"
    f"{'final_disp[m]':>16s}"
)

for row in rows:

    print(
        f"{row[0]:25s}"
        f"{row[1]:15s}"
        f"{row[2]:15.2f}"
        f"{row[3]:16.2f}"
    )