# Converts <tag>_traj.bag (from cartographer_dev_pbstream_trajectories_to_rosbag) to <tag>_traj.csv: t,x,y,yaw
import rosbag, sys, math
for tag in sys.argv[1:]:
    b = rosbag.Bag(f"/results/{tag}_traj.bag")
    n = 0; seen = set()
    with open(f"/results/{tag}_traj.csv", "w") as f:
        f.write("t,x,y,yaw\n")
        for top, m, t in b.read_messages():
          for x in (m.transforms if hasattr(m, "transforms") else [m]):
            if not x.child_frame_id.startswith("trajectory_"): continue
            if x.header.stamp in seen: continue           # each pose is stored twice (tf + TransformStamped)
            seen.add(x.header.stamp)
            q = x.transform.rotation; p = x.transform.translation
            yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))
            f.write(f"{x.header.stamp.to_sec():.4f},{p.x:.4f},{p.y:.4f},{yaw:.5f}\n"); n += 1
    print(tag, top, x.header.frame_id, "->", x.child_frame_id, n, "poses")
