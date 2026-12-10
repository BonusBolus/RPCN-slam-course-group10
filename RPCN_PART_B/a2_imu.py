"""A2: 2D dead reckoning from IMU csv (exported rosbag), with and without A1 calibration.
Usage: python a2_trajectory.py <folder_with_csv> [speed_m_per_s]
Speed model: constant speed along body x while walking, zero while standing still
(walking is detected from step peaks in the accelerometer magnitude).
Outputs: fig1_with_calibration.png, fig2_without_calibration.png, printed drift table.
"""
import sys, glob, os
import numpy as np, pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

# ---- A1 calibration values (Table 1, g = 9.8126) ----
b_a = np.array([-2.54e-2, 5.46e-2, 1.25e-2])        # accel bias [m/s^2]
S_a = np.array([1.39e-4, -5.88e-4, 5.27e-5])        # accel scale factor error [-]
b_g = np.array([-5.01e-3, -3.47e-4, -2.95e-3])      # gyro bias [rad/s]

folder = sys.argv[1]
V = float(sys.argv[2]) if len(sys.argv) > 2 else 1.0  # assumed walking speed (body x-axis)

def load(path):
    d = pd.read_csv(path)
    t = d["field.header.stamp"].values * 1e-9
    t = t - t[0]
    acc = d[[f"field.linear_acceleration.{c}" for c in "xyz"]].values
    gyr = d[[f"field.angular_velocity.{c}" for c in "xyz"]].values
    return t, acc, gyr

def quat_mul(p, q):                                  # quaternions as [x, y, z, w]
    return np.array([
        p[3]*q[0] + p[0]*q[3] + p[1]*q[2] - p[2]*q[1],
        p[3]*q[1] - p[0]*q[2] + p[1]*q[3] + p[2]*q[0],
        p[3]*q[2] + p[0]*q[1] - p[1]*q[0] + p[2]*q[3],
        p[3]*q[3] - p[0]*q[0] - p[1]*q[1] - p[2]*q[2]])

def quat_to_R(q):
    x, y, z, w = q
    return np.array([
        [1-2*(y*y+z*z), 2*(x*y-z*w),   2*(x*z+y*w)],
        [2*(x*y+z*w),   1-2*(x*x+z*z), 2*(y*z-x*w)],
        [2*(x*z-y*w),   2*(y*z+x*w),   1-2*(x*x+y*y)]])

def initial_rotation(acc0):
    """world<-body rotation from gravity (z up), yaw set to 0."""
    z = acc0 / np.linalg.norm(acc0)                  # up direction in body frame
    x = np.array([1.0, 0, 0]) - z[0]*z
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    return np.column_stack((x, y, z)).T

def detect_steps(t, acc, h=0.2, min_dt=0.35):
    """Step events = peaks of the (smoothed) accel magnitude above gravity."""
    s = pd.Series(np.linalg.norm(acc, axis=1) - 9.81).rolling(15, center=True, min_periods=1).mean().values
    pk = np.where((s[1:-1] > s[:-2]) & (s[1:-1] >= s[2:]) & (s[1:-1] > h))[0] + 1
    steps = []
    for i in pk:
        if steps and t[i] - t[steps[-1]] < min_dt:
            if s[i] > s[steps[-1]]: steps[-1] = i
        else:
            steps.append(i)
    return np.array(steps)

def walking_mask(t, steps, max_gap=1.5):
    """True between consecutive steps that are < max_gap s apart (standing still -> v = 0)."""
    m = np.zeros(len(t), bool)
    for a, b in zip(steps[:-1], steps[1:]):
        if t[b] - t[a] < max_gap: m[a:b] = True
    return m

def trajectory(t, acc, gyr, calibrate, moving, t_init=0.5):
    if calibrate:
        acc = (acc - b_a) / (1 + S_a)                # remove accel bias and scale error
        gyr = gyr - b_g                              # remove gyro bias
    R0 = initial_rotation(acc[t < t_init].mean(axis=0))    # IMU is static at start
    q = np.array([0, 0, 0, 1.0])
    p = np.zeros(2); pos = [p.copy()]
    for i in range(1, len(t)):
        dt = t[i] - t[i-1]
        th = gyr[i] * dt; n = np.linalg.norm(th)     # integrate gyro -> orientation
        dq = np.r_[th/n*np.sin(n/2), np.cos(n/2)] if n > 1e-12 else np.array([0, 0, 0, 1.0])
        q = quat_mul(q, dq); q /= np.linalg.norm(q)
        R = R0 @ quat_to_R(q)                        # world<-body
        v = V if moving[i] else 0.0                  # constant speed along body x while walking
        v_world = R @ np.array([v, 0.0, 0.0])
        p = p + v_world[:2] * dt
        pos.append(p.copy())
    return np.array(pos)

files = sorted(glob.glob(os.path.join(folder, "*.csv")))
rows = []
for calibrate, name, fn in [(True, "Figure 1: with IMU calibration", "fig1_with_calibration.png"),
                            (False, "Figure 2: without calibration", "fig2_without_calibration.png")]:
    plt.figure(figsize=(6, 5))
    for f in files:
        t, acc, gyr = load(f)
        moving = walking_mask(t, detect_steps(t, acc))   # same mask for both variants
        P = trajectory(t, acc, gyr, calibrate, moving)
        label = os.path.basename(f)[:-4].lstrip("_")
        plt.plot(P[:, 0], P[:, 1], label=label)
        plt.plot(*P[0], "go"); plt.plot(*P[-1], "rs")      # start (green), end (red)
        rows.append((label, "calibrated" if calibrate else "uncalibrated", np.linalg.norm(P[-1])))
    plt.axis("equal"); plt.grid(alpha=0.3)
    plt.xlabel("x [m]"); plt.ylabel("y [m]"); plt.title(name); plt.legend(fontsize=7)
    plt.tight_layout(); plt.savefig(fn, dpi=150); plt.close()

print(f"speed = {V} m/s")
print(f"{'run':25s} {'variant':14s} start-end drift [m]")
for r in rows:
    print(f"{r[0]:25s} {r[1]:14s} {r[2]:.1f}")
