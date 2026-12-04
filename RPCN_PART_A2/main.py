#!/usr/bin/env python3
"""
IMU-only dead reckoning: x,y trajectory, uncalibrated vs calibrated.

Usage:
    python imu_trajectory.py your_imu.csv
    python imu_trajectory.py your_imu.csv --static 5 --zupt

Requires: numpy, pandas, scipy, matplotlib
"""
import argparse
import numpy as np
import pandas as pd
try:
    import matplotlib.pyplot as plt
    HAVE_MPL = True
except Exception as e:  # e.g. DLL blocked by Windows app-control policy
    print(f"matplotlib unavailable ({e}); falling back to plotly HTML output")
    HAVE_MPL = False
from scipy.spatial.transform import Rotation as R

G = 9.8126  # local gravity, Enschede [m/s^2]

# ---------------- Calibration parameters (from the LaTeX passage) ----------------
B_A = np.array([-2.54e-2, 5.46e-2, 1.25e-2])      # accel bias   [m/s^2]
S_A = np.array([1.39e-4, -5.88e-4, 5.27e-5])      # accel scale  [-]
B_G = np.array([-5.01e-3, -3.47e-4, -2.95e-3])    # gyro bias    [rad/s]
S_G = np.zeros(3)                                  # gyro scale not calibrated (S_g = 0)


def calibrate(f, w):
    """f_cal = (f - b_a)/(1+S_a),  w_cal = w - b_g (S_g = 0)."""
    f_cal = (f - B_A) / (1.0 + S_A)
    w_cal = (w - B_G) / (1.0 + S_G)
    return f_cal, w_cal


def load(path):
    df = pd.read_csv(path)
    t = df["field.header.stamp"].to_numpy(dtype=np.float64) * 1e-9  # ns -> s
    t -= t[0]
    w = df[["field.angular_velocity.x",
            "field.angular_velocity.y",
            "field.angular_velocity.z"]].to_numpy(dtype=float)
    f = df[["field.linear_acceleration.x",
            "field.linear_acceleration.y",
            "field.linear_acceleration.z"]].to_numpy(dtype=float)
    return t, w, f


def initial_attitude(f_static):
    """Roll/pitch from gravity (static start), yaw = 0."""
    fx, fy, fz = f_static
    roll = np.arctan2(fy, fz)
    pitch = np.arctan2(-fx, np.hypot(fy, fz))
    return R.from_euler("ZYX", [0.0, pitch, roll])  # body -> world


def dead_reckon(t, f, w, n_static, zupt=False):
    n = len(t)
    dt = np.diff(t, prepend=t[0])
    dt[0] = 0.0

    # Attitude: integrate gyro, R_k = R_{k-1} * Exp(w*dt)
    R0 = initial_attitude(f[:n_static].mean(axis=0)).as_matrix()
    dR = R.from_rotvec(w * dt[:, None]).as_matrix()
    Rs = np.empty((n, 3, 3))
    Rs[0] = R0
    for k in range(1, n):
        Rs[k] = Rs[k - 1] @ dR[k]

    # Specific force -> world frame, remove gravity
    a_w = np.einsum("nij,nj->ni", Rs, f) - np.array([0.0, 0.0, G])

    # Optional: zero-velocity update during the initial static period
    v = np.zeros((n, 3))
    p = np.zeros((n, 3))
    for k in range(1, n):
        if zupt and k < n_static:
            v[k] = 0.0
        else:
            v[k] = v[k - 1] + 0.5 * (a_w[k] + a_w[k - 1]) * dt[k]
        p[k] = p[k - 1] + 0.5 * (v[k] + v[k - 1]) * dt[k]
    return p, v, a_w


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("csv")
    ap.add_argument("--static", type=float, default=2.0,
                    help="seconds at start where IMU is assumed stationary "
                         "(used for initial leveling) [default 2]")
    ap.add_argument("--zupt", action="store_true",
                    help="hold velocity at zero during the static period")
    args = ap.parse_args()

    t, w, f = load(args.csv)
    n_static = max(10, int(np.searchsorted(t, args.static)))
    print(f"{len(t)} samples, {t[-1]:.1f} s, ~{len(t)/t[-1]:.1f} Hz, "
          f"static window = {n_static} samples")

    # --- uncalibrated ---
    p_raw, _, _ = dead_reckon(t, f, w, n_static, args.zupt)

    # --- calibrated ---
    f_c, w_c = calibrate(f, w)
    p_cal, _, _ = dead_reckon(t, f_c, w_c, n_static, args.zupt)

    print(f"Final position raw : x={p_raw[-1,0]:.2f} m, y={p_raw[-1,1]:.2f} m")
    print(f"Final position cal : x={p_cal[-1,0]:.2f} m, y={p_cal[-1,1]:.2f} m")

    if HAVE_MPL:
        fig, ax = plt.subplots(1, 3, figsize=(16, 5))
        for a, p, title in [(ax[0], p_raw, "Uncalibrated"),
                            (ax[1], p_cal, "Calibrated")]:
            a.plot(p[:, 0], p[:, 1], lw=1)
            a.plot(p[0, 0], p[0, 1], "go", label="start")
            a.plot(p[-1, 0], p[-1, 1], "rx", label="end")
            a.set_title(title)
            a.set_xlabel("x [m]")
            a.set_ylabel("y [m]")
            a.axis("equal")
            a.grid(True)
            a.legend()
        ax[2].plot(p_raw[:, 0], p_raw[:, 1], lw=1, label="uncalibrated")
        ax[2].plot(p_cal[:, 0], p_cal[:, 1], lw=1, label="calibrated")
        ax[2].set_title("Overlay")
        ax[2].set_xlabel("x [m]")
        ax[2].set_ylabel("y [m]")
        ax[2].axis("equal")
        ax[2].grid(True)
        ax[2].legend()
        fig.suptitle("IMU-only dead-reckoning trajectory")
        fig.tight_layout()
        plt.show()

    else:
        import plotly.graph_objects as go
        from plotly.subplots import make_subplots
        fig = make_subplots(rows=1, cols=3, subplot_titles=(
            "Uncalibrated", "Calibrated", "Overlay"))
        for col, (p, name) in enumerate([(p_raw, "uncalibrated"),
                                         (p_cal, "calibrated")], start=1):
            fig.add_trace(go.Scatter(x=p[:, 0], y=p[:, 1], mode="lines",
                                     name=name), row=1, col=col)
            fig.add_trace(go.Scatter(x=[p[0, 0]], y=[p[0, 1]], mode="markers",
                                     marker=dict(color="green", size=9),
                                     name="start", showlegend=(col == 1)),
                          row=1, col=col)
            fig.add_trace(go.Scatter(x=[p[-1, 0]], y=[p[-1, 1]], mode="markers",
                                     marker=dict(color="red", symbol="x", size=9),
                                     name="end", showlegend=(col == 1)),
                          row=1, col=col)
        fig.add_trace(go.Scatter(x=p_raw[:, 0], y=p_raw[:, 1], mode="lines",
                                 name="uncalibrated"), row=1, col=3)
        fig.add_trace(go.Scatter(x=p_cal[:, 0], y=p_cal[:, 1], mode="lines",
                                 name="calibrated"), row=1, col=3)
        for c in (1, 2, 3):
            fig.update_xaxes(title_text="x [m]", row=1, col=c)
            fig.update_yaxes(title_text="y [m]", scaleanchor=f"x{'' if c == 1 else c}",
                             row=1, col=c)
        fig.update_layout(title="IMU-only dead-reckoning trajectory", height=550)
        fig.write_html("imu_trajectory.html", auto_open=True)
        print("Saved imu_trajectory.html")

if __name__ == "__main__":
    main()