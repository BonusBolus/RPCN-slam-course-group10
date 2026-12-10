#!/bin/bash
# Virtual screen (1600x900) + window manager + VNC server + browser viewer on port 6080.
Xvfb :1 -screen 0 1600x900x24 >/dev/null 2>&1 &
sleep 1
fluxbox >/dev/null 2>&1 &
x11vnc -display :1 -forever -shared -nopw -quiet >/dev/null 2>&1 &
websockify --web /usr/share/novnc 6080 localhost:5900 >/dev/null 2>&1 &
# a terminal on the virtual screen, already set up for ROS
xterm -geometry 120x30+0+0 -e bash -c 'source /opt/ros/noetic/setup.bash; source /opt/cartographer_ros/setup.bash; source /home/rpcn/catkin_ws/devel/setup.bash; cd /home/rpcn/catkin_ws; exec bash' &
sleep infinity
