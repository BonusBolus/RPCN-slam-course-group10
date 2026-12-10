#!/bin/bash
# Mac version of run_docker.sh for exercise B (RViz shown in the browser, no XQuartz needed).
# Open http://localhost:6080/vnc.html after starting.
cd "$(dirname "$0")"
docker rm -f assignment_part_b >/dev/null 2>&1
docker run -d --name assignment_part_b -p 6080:6080 \
  -v "$PWD/../bagfiles":/home/rpcn/catkin_ws/src/rpcn_part_b/bagfiles \
  -v "$PWD/rpcn_part_b/configuration_files":/home/rpcn/catkin_ws/src/rpcn_part_b/configuration_files \
  -v "$PWD/scripts":/scripts -v "$PWD/results":/results \
  rpcnb-mac
echo "Container started. Open http://localhost:6080/vnc.html and click Connect."
echo "Shell inside: docker exec -it assignment_part_b bash"
