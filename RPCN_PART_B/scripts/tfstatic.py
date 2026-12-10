import rosbag, sys
b = rosbag.Bag(sys.argv[1])
for top, m, t in b.read_messages(topics=["/tf_static"]):
    for x in m.transforms:
        tr = x.transform.translation; r = x.transform.rotation
        print(x.header.frame_id, "->", x.child_frame_id, [round(v, 4) for v in (tr.x, tr.y, tr.z)], [round(v, 4) for v in (r.x, r.y, r.z, r.w)])
