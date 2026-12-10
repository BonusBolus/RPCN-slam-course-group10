# Part B – tuned Cartographer run (reproduce report_B.md)

Files:
- `rpcn_part_b/configuration_files/my_robot_tuned.lua` – tuned lidar-only config (Figure 1)
- `rpcn_part_b/configuration_files/my_robot_tuned_imu.lua` – same + `use_imu_data = true` (fusion, Figure 2)
- `rpcn_part_b/configuration_files/fig1.rviz` – `demo_2d.rviz` with the constraint lines hidden, so the trajectory is visible
- `tuning/` – comparison plots used for the parameter discussion
- `report_B.md` – report draft with Figure 1, Figure 2 and the discussion

## 1. Docker (Mac: RViz in the browser)

```
cd RPCN_PART_B
docker build . -t rpcnb                      # course image (once)
docker build -f Dockerfile.mac . -t rpcnb-mac   # adds a virtual screen + VNC (once)
./run_docker_mac.sh                          # open http://localhost:6080/vnc.html
```
Bags go in `bagfiles/` (e.g. `bagfiles/group10/_202611301732.55.bag`). Outputs go to `RPCN_PART_B/results/` (git-ignored).

On Linux the normal `run_docker.sh` works too. Then mount `scripts/` and `results/` the same way as in `run_docker_mac.sh`.

## 2. Run Cartographer

Cartographer's **offline node** reads the bag directly, as fast as possible, with the same config, URDF and topic remaps as `rpcn_part_b.launch` (`/scan0` → scan, `/imu/data` → imu, bag `/tf_static` ignored). We used it because real-time `rosbag play` under emulation (Apple Silicon) dropped scans. Also, `/finish_trajectory` hangs once `/clock` stops at the end of the bag.

```
# map + trajectory + submap list, no GUI (~1 min per walk)
docker exec assignment_part_b bash /scripts/run_offline.sh group10/_202611301732.55.bag my_robot_tuned.lua my_robot_tuned_r1
docker exec assignment_part_b bash /scripts/run_offline.sh group10/_202611301732.55.bag my_robot_tuned_imu.lua my_robot_tuned_imu_r1
docker exec assignment_part_b bash -c 'source /opt/ros/noetic/setup.bash; python3 /scripts/traj_to_csv.py my_robot_tuned_r1 my_robot_tuned_imu_r1'

# Figure 1: same run with RViz, screenshot -> results/fig1_r1_rviz.png
docker exec assignment_part_b bash /scripts/run_rviz_offline.sh group10/_202611301732.55.bag my_robot_tuned.lua fig1_r1 fig1.rviz
```

## 3. Plots (on the host, needs numpy, pandas, matplotlib, pillow)

```
# Figure 2 (+ going/returning submap count). The IMU csv is the A2 export of the same bag.
python plot_fig2.py <path>/_202611301732.55.csv my_robot_tuned_r1 my_robot_tuned_imu_r1 90
# map + trajectory side by side for any runs
python plot_maps.py results/compare.png my_robot_tuned_r1 my_robot_tuned_imu_r1
```
`a2_imu.py` is a copy of the A2 dead-reckoning code with step detection, which `plot_fig2.py` uses for the IMU trajectory.
