"""Plot Cartographer maps + trajectories from results/<tag>.pgm/.yaml/_traj.csv side by side.
Usage: python plot_maps.py out.png tag1 tag2 ...
"""
import sys, os, re
import numpy as np, pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from PIL import Image

R = os.path.join(os.path.dirname(os.path.abspath(__file__)), "results")
out, tags = sys.argv[1], sys.argv[2:]
fig, axs = plt.subplots(1, len(tags), figsize=(5 * len(tags), 5), squeeze=False)
for ax, tag in zip(axs[0], tags):
    y = open(f"{R}/{tag}.yaml").read()
    res = float(re.search(r"resolution: ([\d.]+)", y).group(1))
    ox, oy = [float(v) for v in re.search(r"origin: \[([-\d.e]+), ([-\d.e]+)", y).groups()]
    img = np.array(Image.open(f"{R}/{tag}.pgm"))
    h, w = img.shape
    ax.imshow(img, cmap="gray", extent=[ox, ox + w * res, oy, oy + h * res])
    t = pd.read_csv(f"{R}/{tag}_traj.csv")
    ax.plot(t.x, t.y, "r-", lw=0.8)
    ax.plot(t.x.iloc[0], t.y.iloc[0], "go"); ax.plot(t.x.iloc[-1], t.y.iloc[-1], "bs", ms=4)
    n = open(f"{R}/{tag}_submaps.txt").read().count("submap_index")
    d = np.hypot(t.x.iloc[-1] - t.x.iloc[0], t.y.iloc[-1] - t.y.iloc[0])
    ax.set_title(f"{tag}\nsubmaps={n}, start-end={d:.2f} m", fontsize=9)
    ax.set_xlabel("x [m]"); ax.set_ylabel("y [m]")
plt.tight_layout(); plt.savefig(out, dpi=110)
