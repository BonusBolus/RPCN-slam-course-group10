#!/bin/bash
# Runs inside the rpcnb container. Same Cartographer config/URDF/topics as rpcn_part_b.launch,
# but processed with cartographer_offline_node (as fast as possible, final optimization at the end).
# Usage: run_offline.sh <bag_name> <config.lua> <tag> [port]
# Output /results/<tag>*: .pbstream, map (.pgm/.yaml), _traj.bag, _submaps.txt, .log
BAG=$1; CFG=$2; TAG=$3; PORT=${4:-11311}
OUT=/results/$TAG
source /opt/ros/noetic/setup.bash
source /opt/cartographer_ros/setup.bash
source /home/rpcn/catkin_ws/devel/setup.bash
PKG=$(rospack find rpcn_part_b)
export ROS_MASTER_URI=http://localhost:$PORT ROS_LOG_DIR=/tmp/roslog_$TAG
rm -f $OUT.pbstream

rosmaster --core -p $PORT >/dev/null 2>&1 & MASTER=$!
until rostopic list >/dev/null 2>&1; do sleep 1; done
rosrun cartographer_ros cartographer_offline_node \
    -configuration_directory $PKG/configuration_files \
    -configuration_basenames $CFG \
    -urdf_filenames $PKG/urdf/calib.urdf \
    -use_bag_transforms=false \
    -bag_filenames $PKG/bagfiles/$BAG \
    -save_state_filename $OUT.pbstream \
    -keep_running=true \
    scan:=/scan0 imu:=/imu/data > $OUT.log 2>&1 & NODE=$!
until [ -s $OUT.pbstream ]; do sleep 2; kill -0 $NODE 2>/dev/null || break; done
sleep 2
timeout 20 rostopic echo -n 1 /submap_list > ${OUT}_submaps.txt
kill $NODE $MASTER 2>/dev/null; wait 2>/dev/null
cartographer_pbstream_to_ros_map -pbstream_filename $OUT.pbstream -map_filestem $OUT -resolution 0.05 >/dev/null 2>&1
cartographer_dev_pbstream_trajectories_to_rosbag -input $OUT.pbstream -output ${OUT}_traj.bag >/dev/null 2>&1
echo "$TAG: submaps=$(grep -c 'submap_index' ${OUT}_submaps.txt)"
