import pandas as pd
import numpy as np

# ============================================================================
# Load data
# ============================================================================

acc_x = []
acc_y = []
acc_z = []

gyr_x = []
gyr_y = []
gyr_z = []

mag_x = []
mag_y = []
mag_z = []

for i in range(24):

    if i < 10:
        filename = f'converted_txt/MT_037004D1-00{i}.txt'
    else:
        filename = f'converted_txt/MT_037004D1-0{i}.txt'

    data = pd.read_csv(filename)

    acc_x.append(np.mean(data['acc_x']))
    acc_y.append(np.mean(data['acc_y']))
    acc_z.append(np.mean(data['acc_z']))

    gyr_x.append(np.mean(data['gyr_x']))
    gyr_y.append(np.mean(data['gyr_y']))
    gyr_z.append(np.mean(data['gyr_z']))

    mag_x.append(np.mean(data['mag_x']))
    mag_y.append(np.mean(data['mag_y']))
    mag_z.append(np.mean(data['mag_z']))

acc_x = np.array(acc_x)
acc_y = np.array(acc_y)
acc_z = np.array(acc_z)

gyr_x = np.array(gyr_x)
gyr_y = np.array(gyr_y)
gyr_z = np.array(gyr_z)

mag_x = np.array(mag_x)
mag_y = np.array(mag_y)
mag_z = np.array(mag_z)

# ============================================================================
# Accelerometer calibration
# ============================================================================

g = 9.81

F_up_x   = np.mean(acc_x[[5,11,17,23]])
F_down_x = np.mean(acc_x[[4,10,16,22]])

F_up_y   = np.mean(acc_y[[3,9,15,21]])
F_down_y = np.mean(acc_y[[2,8,14,20]])

F_up_z   = np.mean(acc_z[[0,6,12,18]])
F_down_z = np.mean(acc_z[[1,7,13,19]])

B_a_x = (F_up_x + F_down_x)/2
B_a_y = (F_up_y + F_down_y)/2
B_a_z = (F_up_z + F_down_z)/2

S_a_x = (F_up_x - F_down_x)/(2*g) - 1
S_a_y = (F_up_y - F_down_y)/(2*g) - 1
S_a_z = (F_up_z - F_down_z)/(2*g) - 1

print("\nAccelerometer Bias")
print(B_a_x, B_a_y, B_a_z)

print("\nAccelerometer Scale Factors")
print(S_a_x, S_a_y, S_a_z)

# ============================================================================
# Gyroscope calibration using Earth Rate
# ============================================================================

phi = np.deg2rad(52.22)          # Enschede
omega_e = 7.292115e-5           # rad/s

omega_n = np.array([
    omega_e * np.cos(phi),
    0.0,
    omega_e * np.sin(phi)
])

pred_x = []
pred_y = []
pred_z = []

omega_enu = omega_e * np.array([0.0, np.cos(phi), np.sin(phi)])   # E, N, U

for i in range(24):
    a = np.array([acc_x[i], acc_y[i], acc_z[i]])
    z_s = a / np.linalg.norm(a)                  # Up (accelerometer measures +g up)

    m = np.array([mag_x[i], mag_y[i], mag_z[i]])
    y_s = m - np.dot(m, z_s) * z_s               # horizontal part → magnetic North
    if np.linalg.norm(y_s) < 1e-6:
        raise ValueError(f"File {i}: magnetic field is vertical, heading undefined")
    y_s = y_s / np.linalg.norm(y_s)

    x_s = np.cross(y_s, z_s)                     # East = North × Up

    R = np.column_stack((x_s, y_s, z_s))         # C_ENU^s: ENU → sensor
    omega_s = R @ omega_enu

    pred_x.append(omega_s[0])
    pred_y.append(omega_s[1])
    pred_z.append(omega_s[2])

pred_x = np.array(pred_x)
pred_y = np.array(pred_y)
pred_z = np.array(pred_z)

# ============================================================================
# Fit gyro model:
#
# omega_measured = bias + scale * omega_predicted
#
# ============================================================================
kx, bx = np.polyfit(pred_x, gyr_x, 1)
ky, by = np.polyfit(pred_y, gyr_y, 1)
kz, bz = np.polyfit(pred_z, gyr_z, 1)

S_g_x = kx - 1
S_g_y = ky - 1
S_g_z = kz - 1

B_g_x = bx
B_g_y = by
B_g_z = bz

print("\nGyroscope Bias")
print(B_g_x, B_g_y, B_g_z)

print("\nGyroscope Scale Factors")
print(S_g_x, S_g_y, S_g_z)

# ============================================================================
# Quality check
# ============================================================================

print("\nExpected Earth-rate magnitude")
print(np.linalg.norm(omega_n))

print("\nStd gyro data")
print(np.std(gyr_x))
print(np.std(gyr_y))
print(np.std(gyr_z))

# ============================================================================
# TABLE 2
# Run-to-run instability
# ============================================================================

Bx_runs = []
By_runs = []
Bz_runs = []

Sx_runs = []
Sy_runs = []
Sz_runs = []

for k in range(4):

    # --------------------------------------------------------
    # X-axis
    # --------------------------------------------------------

    Fu_x = acc_x[[5,11,17,23][k]]
    Fd_x = acc_x[[4,10,16,22][k]]

    Bx_runs.append((Fu_x + Fd_x)/2)
    Sx_runs.append((Fu_x - Fd_x)/(2*g) - 1)

    # --------------------------------------------------------
    # Y-axis
    # --------------------------------------------------------

    Fu_y = acc_y[[3,9,15,21][k]]
    Fd_y = acc_y[[2,8,14,20][k]]

    By_runs.append((Fu_y + Fd_y)/2)
    Sy_runs.append((Fu_y - Fd_y)/(2*g) - 1)

    # --------------------------------------------------------
    # Z-axis
    # --------------------------------------------------------

    Fu_z = acc_z[[0,6,12,18][k]]
    Fd_z = acc_z[[1,7,13,19][k]]

    Bz_runs.append((Fu_z + Fd_z)/2)
    Sz_runs.append((Fu_z - Fd_z)/(2*g) - 1)

# ------------------------------------------------------------
# Accelerometer instability
# ------------------------------------------------------------

B_a_inst_x = np.std(Bx_runs, ddof=1)
B_a_inst_y = np.std(By_runs, ddof=1)
B_a_inst_z = np.std(Bz_runs, ddof=1)

S_a_inst_x = np.std(Sx_runs, ddof=1)
S_a_inst_y = np.std(Sy_runs, ddof=1)
S_a_inst_z = np.std(Sz_runs, ddof=1)

# ------------------------------------------------------------
# Gyroscope instability
# ------------------------------------------------------------

# Four repetitions of each orientation

gx_bias_runs = [
    np.mean([
        gyr_x[0], gyr_x[1], gyr_x[2],
        gyr_x[3], gyr_x[4], gyr_x[5]
    ]),
    np.mean([
        gyr_x[6], gyr_x[7], gyr_x[8],
        gyr_x[9], gyr_x[10], gyr_x[11]
    ]),
    np.mean([
        gyr_x[12], gyr_x[13], gyr_x[14],
        gyr_x[15], gyr_x[16], gyr_x[17]
    ]),
    np.mean([
        gyr_x[18], gyr_x[19], gyr_x[20],
        gyr_x[21], gyr_x[22], gyr_x[23]
    ])
]

gy_bias_runs = [
    np.mean(gyr_y[0:6]),
    np.mean(gyr_y[6:12]),
    np.mean(gyr_y[12:18]),
    np.mean(gyr_y[18:24])
]

gz_bias_runs = [
    np.mean(gyr_z[0:6]),
    np.mean(gyr_z[6:12]),
    np.mean(gyr_z[12:18]),
    np.mean(gyr_z[18:24])
]

B_g_inst_x = np.std(gx_bias_runs, ddof=1)
B_g_inst_y = np.std(gy_bias_runs, ddof=1)
B_g_inst_z = np.std(gz_bias_runs, ddof=1)

print("\n================ TABLE 2 ================")

print("\nAccelerometer Bias Instability [m/s²]")
print("X =", B_a_inst_x)
print("Y =", B_a_inst_y)
print("Z =", B_a_inst_z)

print("\nAccelerometer Scale Factor Instability [-]")
print("X =", S_a_inst_x)
print("Y =", S_a_inst_y)
print("Z =", S_a_inst_z)

print("\nGyroscope Bias Instability [rad/s]")
print("X =", B_g_inst_x)
print("Y =", B_g_inst_y)
print("Z =", B_g_inst_z)

print("\nGyroscope Scale Factor Instability")
print("N/A (Earth-rate calibration not observable with available data)")