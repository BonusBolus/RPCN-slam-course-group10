#!/bin/bash
# Runs inside the rpcnb-mac container: RViz (course demo_2d.rviz) + Cartographer offline node on one bag.
# Usage: run_rviz_offline.sh <bag_name> <config.lua> <tag>   -> screenshot /results/<tag>_rviz.png
BAG=$1; CFG=$2; TAG=$3; RVIZ=${4:-demo_2d.rviz}
source /opt/ros/noetic/setup.bash; source /opt/cartographer_ros/setup.bash; source /home/rpcn/catkin_ws/devel/setup.bash
PKG=$(rospack find rpcn_part_b)
export DISPLAY=:1 DISABLE_ROS1_EOL_WARNINGS=1 ROS_LOG_DIR=/tmp/roslog_$TAG
pkill -f "[b]in/rviz"; pkill -f "[c]artographer_offline_node"; pkill -f "[r]osmaster"; sleep 1
rosmaster --core >/dev/null 2>&1 &
until rostopic list >/dev/null 2>&1; do sleep 1; done
rosparam set /use_sim_time true
rosparam set robot_description -t $PKG/urdf/calib.urdf
rosrun rviz rviz -d $PKG/configuration_files/$RVIZ >/dev/null 2>&1 &
sleep 15
rm -f /results/$TAG.pbstream
rosrun cartographer_ros cartographer_offline_node -configuration_directory $PKG/configuration_files \
  -configuration_basenames $CFG -urdf_filenames $PKG/urdf/calib.urdf -use_bag_transforms=false \
  -bag_filenames $PKG/bagfiles/$BAG -save_state_filename /results/$TAG.pbstream -keep_running=true \
  scan:=/scan0 imu:=/imu/data > /results/$TAG.log 2>&1 &
until [ -s /results/$TAG.pbstream ]; do sleep 2; done
sleep 20
bash /scripts/shot.sh ${TAG}_rviz
echo done
