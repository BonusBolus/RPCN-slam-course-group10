# Exercise B – Lidar-inertial sensor fusion in 2D (Group 10)

## Data and setup

We used the three backpack walks recorded on 30 Nov (17:32:55, 17:36:24, 17:39:44; about 180 s each). Each walk starts and ends at the same place. Cartographer (ROS Noetic, course Docker image) uses the horizontal Hokuyo UTM-30LX (`/scan0`: 270°, 1081 beams, 40 Hz) and the Xsens IMU (`/imu/data`: 100 Hz). The sensor frames come from the course URDF (`calib.urdf`).

**Parameter tuning (`my_robot_tuned.lua`).** We evaluated each setting by the quality of the map and the distance between the start and end of the optimized trajectory, which should be about 0 because every walk is a closed loop.

| Parameter | Course value | Tuned | Reason |
|---|---|---|---|
| `max_range` / `missing_data_ray_length` | 6 / 8.5 m | **30 / 30 m** | UTM-30LX range is 30 m. Long corridors need the long beams. |
| `use_online_correlative_scan_matching` | false | **true** | A brute-force search gives Ceres a good initial guess at turns. |
| `motion_filter.max_angle_radians` | 0.2° | **1°** | 0.2° inserts almost every scan, so there are many redundant nodes. |
| `motion_filter.max_distance_meters` | 0.3 m | **0.2 m** | denser nodes along straight corridors |
| `submaps.num_range_data` | 200 | **90** | smaller submaps → more loop-closure candidates |
| `POSE_GRAPH.optimize_every_n_nodes` | 1000 | **90** | The global optimization runs regularly instead of only at the end. |

## Figure 1

![Figure 1](fig1_rviz_cropped.png)

*Figure 1: Cartographer result in RViz after parameter tuning (walk 17:32:55, lidar only). It shows the occupancy-grid submaps, the optimized trajectory (blue) and the submap frames. The whole walk (84.5 m) is visible, and the end point lies 3 cm from the start.*

## Discussion

**Keyframes, poses and submaps.** A keyframe (lidar lecture 1) is a scan that is kept as a reference instead of being thrown away. In Cartographer, each scan that passes the *motion filter* becomes a **trajectory node**, and these nodes are the keyframes. The poses shown in RViz (the trajectory line) are the poses of these nodes after pose-graph optimization. A **submap** is a small local occupancy grid built from a fixed number of consecutive nodes (`num_range_data`). Each node is inserted into two submaps (the current one and the next one), so consecutive submaps overlap. The pose graph contains both nodes and submaps. Its edges are intra-submap constraints (node ↔ the submap it was inserted into) and inter-submap constraints (loop closures).

**Conditions for creating submaps.** A scan becomes a node only if the motion filter accepts it: the sensor has moved more than `max_distance_meters` (0.2 m), rotated more than `max_angle_radians` (1°), or more than `max_time_seconds` (5 s) have passed since the last node. When the newest submap has received `num_range_data` (90) nodes, a new submap is started. A submap is *finished* after 2 × `num_range_data` insertions, and only then can it be used for loop closure. Submaps are therefore created by **number of nodes**, not by area or novelty.

**How submaps are used.** *Local SLAM:* each new scan is matched against the current (unfinished) submap, which is scan-to-map matching: first the correlative search, then Ceres refinement. This gives the local pose, and the scan is then inserted into the submap. *Global SLAM:* finished submaps are the "map pieces" that new nodes are compared with to find loop closures. Finally, all submaps are placed at their optimized poses to form the global map, as in Figure 1.

**Going vs. returning.** In walk 17:32:55, the farthest point (24.2 m from the start) is reached at node 728 of 1125. **9 submaps** were created on the way there and **4** on the way back (13 in total). The way back is shorter (33 m vs. 51 m). Also, the way out contains the extra corridor and a 180° turn at its end, which create many nodes through the 1° angle threshold. Cartographer creates new submaps even in areas it has already mapped. Local SLAM never re-uses old submaps; only global SLAM links the new submaps to the old ones through loop closures. So the number of submaps follows the number of nodes on each leg, not whether the area is new. In a symmetric out-and-back walk, it would be about the same in both directions.

**Smallest number of submaps.** We increased `num_range_data` until the SLAM failed (walk 17:32:55):

| Scan matching | num_range_data → submaps (start-end error) |
|---|---|
| Ceres only (course setting) | 50 → 71 (2.2 m), **200 → 18 (0.01 m)**, 400 → 9 (16.1 m ✗), 800 → 5 (0.9 m), 1500 → 3 (8.0 m ✗) |
| Correlative + Ceres (tuned) | 90 → 13 (0.03 m), 200 → 6 (0.02 m), 400 → 3 (0.02 m), 700 → 2 (0.01 m), 1500 → 1 (0.01 m) |

With Ceres only, the result is fragile. About **18 submaps** are needed, and larger submaps fail at the last 180° turn. Very small submaps (50 scans) contain too little structure for a good match, so the map drifts. With correlative matching, **2–3 submaps** are enough on this short (≈85 m), feature-rich walk, as long as consecutive submaps overlap (each node is inserted into two submaps). With a single submap, everything is matched to one map, so there are no loop closures at all. That only works because the walk is short. On longer walks a single growing submap would collect drift that nothing can correct.

**Loop closing.** In the background, the constraint builder tries to match nodes against finished submaps that are close in the current pose-graph estimate (`sampling_ratio` 0.3). It uses a fast correlative scan matcher with branch-and-bound over a search window of ±7 m and ±30°. If the match score exceeds `constraint_builder.min_score` (0.55), an inter-submap constraint is added. Every `optimize_every_n_nodes` nodes, and once more when the trajectory is finished, a sparse pose adjustment (Ceres) optimizes all node and submap poses together. Each constraint is weighted by its covariance, and a Huber loss limits the effect of wrong matches. In our walks the loop closes near the start corridor, which pulls the end of the trajectory back onto the start (error 1–7 cm in all three walks).

## Figure 2

![Figure 2](fig2_trajectories.png)

*Figure 2: Walk 17:32:55. IMU dead reckoning from exercise A2 (calibrated, assumed walking speed 1 m/s), 2D lidar SLAM (tuned config, Figure 1) and lidar-IMU fusion (`my_robot_tuned_imu.lua` = same config with `use_imu_data = true`). Squares mark the end points.*

| Trajectory | Path length | Start-end drift |
|---|---|---|
| IMU only (A2) | 172.2 m | 5.51 m |
| 2D lidar | 84.5 m | 0.03 m |
| Lidar + IMU fusion | 83.9 m | 0.05 m |

The other two walks give the same lidar and fusion results: 84.5–84.6 m long, with drift between 0.01 and 0.07 m.

**Why is the drift different?** The IMU trajectory has no external reference. Its heading comes from integrating the gyro, so any remaining bias grows without bound. Its distance comes from an *assumed* speed. The shape and the turns agree with the lidar, but the IMU path is **twice as long** (172 m vs. 84.5 m). The real average walking speed was therefore about 0.5 m/s, not 1 m/s, and this scale error is the largest part of the IMU error. The lidar trajectory is measured against the environment. Scan-to-submap matching limits local drift to centimetres, and loop closure removes what is left. That is why both Cartographer trajectories end within a few centimetres of the start. Fusion is not visibly better than lidar alone here. The corridors contain enough structure for the lidar, and the motion is slow. The IMU mainly adds a better rotation prediction between scans and gravity information. It also produced more nodes (1437 vs. 1125), because the motion filter sees the small rotations from body sway, which gives 15–16 submaps instead of 13.

**Fast rotations?** The rotations were moderate. The largest yaw rate was about 55°/s (99th percentile ≈ 45°/s), during the 180° turns at the corridor ends. That is only about 1.4° between two lidar scans (40 Hz), which the scan matcher handles easily. The turns show up as the tight U-shaped loops in all trajectories. The turns are also where the IMU-only trajectory picks up most of its heading error, and where Ceres-only matching failed in the tuning (16–17 m error with large submaps). With truly fast rotations, for example several hundred °/s:
- each scan would be distorted during its 25 ms sweep;
- consecutive scans would differ by many degrees, so Ceres (a local optimizer) would converge to a wrong minimum, and the rotation could fall outside the correlative search window (±20°);
- lidar-only SLAM would then break, with rotated corridors and doubled walls.

In that case IMU fusion becomes important. The gyro predicts the rotation between scans, which gives scan matching a good initial guess and keeps the trajectory consistent.
