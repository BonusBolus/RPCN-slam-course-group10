"""Figure 2: IMU dead reckoning (A2) vs. 2D lidar SLAM vs. lidar-IMU fusion, one walk.
Also: submaps created going to vs. returning from the farthest point.
The IMU trajectory uses the A2 code (copy in a2_imu.py: A1 calibration, gyro integration,
step detection, constant walking speed 1 m/s) on the IMU csv exported from the same bag.
Usage: python plot_fig2.py <imu_csv> <lidar_tag> <fusion_tag> [nodes_per_submap]
  e.g. python plot_fig2.py ../RPCN_PART_A2/group10/_202611301732.55.csv my_robot_tuned_r1 my_robot_tuned_imu_r1 90
"""
import sys, os, io, runpy, contextlib
import numpy as np, pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = os.path.dirname(os.path.abspath(__file__))
imu_csv, lid_tag, fus_tag = sys.argv[1:4]
run = os.path.basename(imu_csv)[:-4].lstrip("_")
N_SUB = int(sys.argv[4]) if len(sys.argv) > 4 else 90

# --- A2 IMU trajectory (calibrated), reusing the A2 code ---
import tempfile
with tempfile.TemporaryDirectory() as tmp, contextlib.redirect_stdout(io.StringIO()):
    cwd = os.getcwd(); os.chdir(tmp)                 # a2_imu.py writes its own figures; keep them out of the way
    sys.argv = ["a2_imu.py", tmp]                      # empty folder -> only defines the functions
    a2 = runpy.run_path(os.path.join(HERE, "a2_imu.py"))
    os.chdir(cwd)
t, acc, gyr = a2["load"](imu_csv)
moving = a2["walking_mask"](t, a2["detect_steps"](t, acc))
imu = a2["trajectory"](t, acc, gyr, True, moving)

lid = pd.read_csv(f"{HERE}/results/{lid_tag}_traj.csv")
fus = pd.read_csv(f"{HERE}/results/{fus_tag}_traj.csv")

def length(x, y): return np.sum(np.hypot(np.diff(x), np.diff(y)))
def drift(x, y): return np.hypot(x[-1] - x[0], y[-1] - y[0])

rows = [("IMU only (A2, calibrated, v=1 m/s)", imu[:, 0], imu[:, 1]),
        ("2D lidar (Cartographer, tuned)", lid.x.values, lid.y.values),
        ("lidar + IMU fusion (Cartographer)", fus.x.values, fus.y.values)]
plt.figure(figsize=(7, 6))
for (name, x, y), st in zip(rows, ["-", "-", "--"]):
    plt.plot(x, y, st, lw=1.3, label=f"{name}: drift {drift(x, y):.2f} m")
    plt.plot(x[-1], y[-1], "s", ms=5, color=plt.gca().lines[-1].get_color())
plt.plot(0, 0, "ko", label="start")
plt.axis("equal"); plt.grid(alpha=0.3); plt.xlabel("x [m]"); plt.ylabel("y [m]")
plt.title(f"Figure 2: trajectories of walk {run}"); plt.legend(fontsize=8, loc="best")
plt.tight_layout(); plt.savefig(f"{HERE}/fig2_trajectories.png", dpi=150)

print(f"{'trajectory':38s} {'length [m]':>10s} {'start-end [m]':>13s}")
for name, x, y in rows:
    print(f"{name:38s} {length(x, y):10.1f} {drift(x, y):13.2f}")

# --- submaps going vs returning (new submap every N_SUB nodes) ---
d = np.hypot(lid.x - lid.x[0], lid.y - lid.y[0]).values
k = int(np.argmax(d)); n = len(lid)
starts = np.arange(0, n, N_SUB)
print(f"\nnodes={n}, farthest point at node {k} ({d[k]:.1f} m from start, t={lid.t[k]-lid.t[0]:.0f} s of {lid.t.iloc[-1]-lid.t[0]:.0f} s)")
print(f"submaps started going out: {np.sum(starts <= k)}, returning: {np.sum(starts > k)}, total {len(starts)}")
print(f"path going out: {length(lid.x[:k+1].values, lid.y[:k+1].values):.1f} m, returning: {length(lid.x[k:].values, lid.y[k:].values):.1f} m")
