import pandas as pd
import numpy as np

# ============================================================================
# Load data
# ============================================================================
# 24 static files: 4 runs x 6 orientations. Orientation per file (i % 6):
#   0: +z up   1: +z down   2: +y down   3: +y up   4: +x down   5: +x up

N_FILES = 24

acc = np.zeros((N_FILES, 3))
gyr = np.zeros((N_FILES, 3))

for i in range(N_FILES):
    data = pd.read_csv(f'converted_txt/MT_037004D1-{i:03d}.txt')
    acc[i] = data[['acc_x', 'acc_y', 'acc_z']].mean().to_numpy()
    gyr[i] = data[['gyr_x', 'gyr_y', 'gyr_z']].mean().to_numpy()

# File indices where each sensor axis points up / down
UP = {
    'x': [5, 11, 17, 23],
    'y': [3, 9, 15, 21],
    'z': [0, 6, 12, 18],
}
DOWN = {
    'x': [4, 10, 16, 22],
    'y': [2, 8, 14, 20],
    'z': [1, 7, 13, 19],
}
AXES = ['x', 'y', 'z']

# ============================================================================
# Two-position calibration
#
#   meas_up   = b + (1 + S) * ref
#   meas_down = b - (1 + S) * ref
#
#   b = (meas_up + meas_down) / 2
#   S = (meas_up - meas_down - 2*ref) / (2*ref)
# ============================================================================

def two_position(meas_up, meas_down, ref):
    b = (meas_up + meas_down) / 2
    S = (meas_up - meas_down - 2 * ref) / (2 * ref)
    return b, S


def calibrate(data, ref):
    """Bias and scale factor per axis, using the mean of all 4 runs."""
    b, S = {}, {}
    for k, axis in enumerate(AXES):
        meas_up = np.mean(data[UP[axis], k])
        meas_down = np.mean(data[DOWN[axis], k])
        b[axis], S[axis] = two_position(meas_up, meas_down, ref)
    return b, S


def run_to_run(data, ref):
    """Std (ddof=1) of bias and scale factor over the 4 individual runs."""
    b_std, S_std = {}, {}
    for k, axis in enumerate(AXES):
        b_runs, S_runs = [], []
        for u, d in zip(UP[axis], DOWN[axis]):
            b, S = two_position(data[u, k], data[d, k], ref)
            b_runs.append(b)
            S_runs.append(S)
        b_std[axis] = np.std(b_runs, ddof=1)
        S_std[axis] = np.std(S_runs, ddof=1)
    return b_std, S_std

# ============================================================================
# Reference values
# ============================================================================

g = 9.81                              # m/s^2
phi = np.deg2rad(52.22)               # latitude Enschede
omega_e = 7.292115e-5                 # rad/s
omega_v = omega_e * np.sin(phi)       # vertical Earth-rate component, rad/s

RAD_S_TO_DEG_H = np.rad2deg(1) * 3600

# ============================================================================
# Calibration
# ============================================================================

B_a, S_a = calibrate(acc, g)
B_g, S_g = calibrate(gyr, omega_v)

B_a_inst, S_a_inst = run_to_run(acc, g)
B_g_inst, S_g_inst = run_to_run(gyr, omega_v)

# ============================================================================
# Print results
# ============================================================================

def print_table(title, unit, values, fmt):
    print(f"\n{title} [{unit}]")
    for axis in AXES:
        print(f"  {axis}: {values[axis]:{fmt}}")


print("=" * 60)
print("Reference values")
print("=" * 60)
print(f"  g                 = {g} m/s^2")
print(f"  latitude          = {np.rad2deg(phi):.2f} deg")
print(f"  omega_e           = {omega_e:.6e} rad/s")
print(f"  omega_e * sin(phi) = {omega_v:.6e} rad/s"
      f"  ({omega_v * RAD_S_TO_DEG_H:.2f} deg/h)")

print("\n" + "=" * 60)
print("TABLE 1: Calibration (mean of 4 runs)")
print("=" * 60)
print_table("Accelerometer bias", "m/s^2", B_a, ".6f")
print_table("Accelerometer scale factor", "-", S_a, ".6f")
print_table("Gyroscope bias", "rad/s", B_g, ".6e")
print_table("Gyroscope bias", "deg/h", {a: B_g[a] * RAD_S_TO_DEG_H for a in AXES}, ".3f")
print_table("Gyroscope scale factor", "-", S_g, ".4f")

print("\n" + "=" * 60)
print("TABLE 2: Run-to-run instability (std over 4 runs)")
print("=" * 60)
print_table("Accelerometer bias instability", "m/s^2", B_a_inst, ".6f")
print_table("Accelerometer scale factor instability", "-", S_a_inst, ".6f")
print_table("Gyroscope bias instability", "rad/s", B_g_inst, ".6e")
print_table("Gyroscope bias instability", "deg/h",
            {a: B_g_inst[a] * RAD_S_TO_DEG_H for a in AXES}, ".3f")
print_table("Gyroscope scale factor instability", "-", S_g_inst, ".4f")

print("\n" + "=" * 60)
print("Quality check: gyro bias instability vs Earth-rate signal")
print("=" * 60)
for axis in AXES:
    ratio = B_g_inst[axis] / omega_v
    print(f"  {axis}: bias instability / (omega_e sin phi) = {ratio:.2f}")
print("  Ratio >~ 1: Earth rate not resolvable, S_g is unreliable.")
