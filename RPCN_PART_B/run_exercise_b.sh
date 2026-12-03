
#!/usr/bin/env bash
set -Eeuo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BAGFILE_DIR="$SCRIPT_DIR/../bagfiles"
BAGFILE_NAME="group10/_202611301541.02.bag"
RUN_ALL=false
OUTPUT_DIR="$SCRIPT_DIR/data"
PAUSE_RUN_FOR_SCREENSHOT=True
CONTAINER_NAME="rpcn-ros-container"
IMAGE_NAME="rpcnb"

BAGFILE_DIR="$(cd "$BAGFILE_DIR" && pwd)"
OUTPUT_DIR="$(mkdir -p "$OUTPUT_DIR" && cd "$OUTPUT_DIR" && pwd)"

log() {
  printf '[%s] [HOST] [setup] %s\n' "$(date '+%H:%M:%S')" "$*"
}

if [[ "${RUN_ALL,,}" != "true" && -z "$BAGFILE_NAME" ]]; then
  log "ERROR: Set BAGFILE_NAME or RUN_ALL=true."
  exit 2
fi

if [[ ! -d "$BAGFILE_DIR" ]]; then
  log "ERROR: Bag directory does not exist: $BAGFILE_DIR"
  exit 2
fi

if [[ -z "${DISPLAY:-}" ]]; then
  log "ERROR: DISPLAY is not set; RViz needs a display."
  exit 2
fi

if [[ "${RUN_ALL,,}" == "true" ]]; then
  RUN_ALL=true
else
  RUN_ALL=false
fi

if [[ "${PAUSE_RUN_FOR_SCREENSHOT,,}" == "true" ]]; then
  PAUSE_RUN_FOR_SCREENSHOT=true
else
  PAUSE_RUN_FOR_SCREENSHOT=false
fi

if [[ "$RUN_ALL" == "true" ]]; then
  mapfile -d '' BAGFILES < <(find "$BAGFILE_DIR" -type f -name '*.bag' -print0 | sort -z)
else
  SELECTED_BAG="$BAGFILE_DIR/$BAGFILE_NAME"
  if [[ ! -f "$SELECTED_BAG" ]]; then
    log "ERROR: Bag file does not exist: $SELECTED_BAG"
    exit 2
  fi
  BAGFILES=("$SELECTED_BAG")
fi

if [[ ${#BAGFILES[@]} -eq 0 ]]; then
  log "ERROR: No .bag files found under $BAGFILE_DIR"
  exit 2
fi

log "Selected ${#BAGFILES[@]} bag file(s)."
log "Screenshot pause: $PAUSE_RUN_FOR_SCREENSHOT"
log "Output directory: $OUTPUT_DIR"

EXISTING_CONTAINER="$(docker ps -aq --filter "name=^/${CONTAINER_NAME}$")"
if [[ -n "$EXISTING_CONTAINER" ]]; then
  log "Removing existing container: $CONTAINER_NAME"
  docker rm -f "$CONTAINER_NAME"
fi

log "BUILDING: Docker image $IMAGE_NAME..."
docker build "$SCRIPT_DIR" -t "$IMAGE_NAME"
log "BUILD_COMPLETED: Docker image $IMAGE_NAME is ready."

export BAGFILE_DIR OUTPUT_DIR RUN_ALL PAUSE_RUN_FOR_SCREENSHOT CONTAINER_NAME IMAGE_NAME
BAGFILE_LIST="$(printf '%s\n' "${BAGFILES[@]}")"
export BAGFILE_LIST

log "STARTING: Docker container $CONTAINER_NAME..."

docker run --name "$CONTAINER_NAME" --rm -i --privileged \
  -e DISPLAY="$DISPLAY" \
  -e WAYLAND_DISPLAY="${WAYLAND_DISPLAY:-}" \
  -e XDG_RUNTIME_DIR="${XDG_RUNTIME_DIR:-}" \
  -e BAGFILE_DIR="$BAGFILE_DIR" \
  -e OUTPUT_DIR="$OUTPUT_DIR" \
  -e BAGFILE_LIST="$BAGFILE_LIST" \
  -e PAUSE_RUN_FOR_SCREENSHOT="$PAUSE_RUN_FOR_SCREENSHOT" \
  -v /mnt/wslg:/mnt/wslg \
  -v /tmp/.X11-unix:/tmp/.X11-unix \
  -v "$BAGFILE_DIR:/bags:ro" \
  -v "$OUTPUT_DIR:/outputs:rw" \
  "$IMAGE_NAME" bash -s <<'CONTAINER_SCRIPT'

set -Eeuo pipefail

CURRENT_BAG="initialization"

log() {
  printf '[%s] [CONTAINER] [%s] %s\n' \
    "$(date '+%H:%M:%S')" "$CURRENT_BAG" "$*"
}

source "/opt/ros/${ROS_DISTRO}/setup.bash"
source /opt/cartographer_ros/setup.bash

cd /home/rpcn/catkin_ws
source devel/setup.bash

log "STARTING: ROS and Cartographer environments loaded."
log "STARTING: Catkin workspace loaded."

LUA_FILE=/home/rpcn/catkin_ws/src/rpcn_part_b/configuration_files/my_robot.lua

if grep -Eq 'use_imu_data[[:space:]]*=[[:space:]]*true' "$LUA_FILE"; then
  IMU_SUFFIX=_IMU
  log "CONFIGURATION: Cartographer IMU fusion is ENABLED."
else
  IMU_SUFFIX=
  log "CONFIGURATION: Cartographer IMU fusion is DISABLED."
fi

BAG_COUNT="$(printf '%s\n' "$BAGFILE_LIST" | grep -c . || true)"
BAG_INDEX=0

while IFS= read -r HOST_BAG; do
  [[ -n "$HOST_BAG" ]] || continue

  BAG_INDEX=$((BAG_INDEX + 1))
  RELATIVE_BAG="${HOST_BAG#"$BAGFILE_DIR"/}"
  CURRENT_BAG="$RELATIVE_BAG"

  BAG_IN_CONTAINER="/bags/$RELATIVE_BAG"
  RELATIVE_DIR="$(dirname "$RELATIVE_BAG")"
  BAG_STEM="$(basename "$RELATIVE_BAG" .bag)"

  DEST_DIR="/outputs"
  if [[ "$RELATIVE_DIR" != "." ]]; then
    DEST_DIR="$DEST_DIR/$RELATIVE_DIR"
  fi

  mkdir -p "$DEST_DIR"

  CSV_FILE="$DEST_DIR/${BAG_STEM}${IMU_SUFFIX}_trajectory.csv"
  PBSTREAM_FILE="$DEST_DIR/${BAG_STEM}${IMU_SUFFIX}.pbstream"
  LAUNCH_LOG="/tmp/${BAG_STEM}_cartographer.log"

  echo
  log "============================================================"
  log "STARTING_BAG: Processing bag $BAG_INDEX of $BAG_COUNT"
  log "BAG_FILE: $RELATIVE_BAG"
  log "OUTPUT_CSV: $CSV_FILE"
  log "OUTPUT_PBSTREAM: $PBSTREAM_FILE"
  log "============================================================"

  log "STARTING_CARTOGRAPHER: Launching ROS nodes..."
  roslaunch rpcn_part_b rpcn_part_b.launch \
    "bag_filename:=$BAG_IN_CONTAINER" >"$LAUNCH_LOG" 2>&1 &

  LAUNCH_PID=$!
  PLAYBAG_SEEN=false
  STARTUP_SECONDS=0

  log "WAITING_FOR_PLAYBACK: Waiting for /playbag node..."

  while kill -0 "$LAUNCH_PID" 2>/dev/null; do
    if rosnode list 2>/dev/null | grep -qx '/playbag'; then
      PLAYBAG_SEEN=true
      break
    fi

    if (( STARTUP_SECONDS >= 60 )); then
      break
    fi

    sleep 2
    STARTUP_SECONDS=$((STARTUP_SECONDS + 2))
  done

  if ! kill -0 "$LAUNCH_PID" 2>/dev/null; then
    wait "$LAUNCH_PID" || true
    log "ERROR: roslaunch exited before playback started."
    log "LAUNCH_LOG: $LAUNCH_LOG"
    cat "$LAUNCH_LOG"
    exit 1
  fi

  if [[ "$PLAYBAG_SEEN" != "true" ]]; then
    log "ERROR: /playbag node did not start within 60 seconds."
    log "LAUNCH_LOG: $LAUNCH_LOG"
    cat "$LAUNCH_LOG"
    kill "$LAUNCH_PID" 2>/dev/null || true
    wait "$LAUNCH_PID" || true
    exit 1
  fi

  log "PLAYBACK_STARTED: /playbag node detected."
  log "PROCESSING: Cartographer is processing $RELATIVE_BAG."

  # Wait for playback to finish.
  while kill -0 "$LAUNCH_PID" 2>/dev/null; do
    if ! rosnode list 2>/dev/null | grep -qx '/playbag'; then
      break
    fi
    sleep 2
  done

  log "PLAYBACK_FINISHED: Bag playback node has exited."

  log "FINALIZING: Waiting for queued sensor messages to drain..."
  sleep 3

  log "FINISHING_TRAJECTORY: Calling /finish_trajectory..."
  rosservice call /finish_trajectory "trajectory_id: 0" >/dev/null

  log "SAVING_STATE: Writing Cartographer pbstream..."
  rosservice call /write_state \
    "{filename: '$PBSTREAM_FILE', include_unfinished_submaps: true}" >/dev/null

  log "EXPORTING_TRAJECTORY: Querying Cartographer trajectory..."

  python3 - "$CSV_FILE" <<'PYTHON'
import csv
import sys
import rospy
from cartographer_ros_msgs.srv import TrajectoryQuery

output_path = sys.argv[1]

rospy.init_node(
    "rpcn_trajectory_export",
    anonymous=True,
    disable_signals=True,
)

rospy.wait_for_service("/trajectory_query", timeout=30)

query = rospy.ServiceProxy("/trajectory_query", TrajectoryQuery)
response = query(0)

if response.status.code != 0:
    raise RuntimeError(response.status.message)

with open(output_path, "w", newline="") as output_file:
    writer = csv.writer(output_file)
    writer.writerow([
        "stamp_sec", "x", "y", "z",
        "qx", "qy", "qz", "qw",
    ])

    for pose in response.trajectory:
        position = pose.pose.position
        orientation = pose.pose.orientation
        stamp = pose.header.stamp

        writer.writerow([
            stamp.to_sec(),
            position.x,
            position.y,
            position.z,
            orientation.x,
            orientation.y,
            orientation.z,
            orientation.w,
        ])
PYTHON

  log "EXPORT_COMPLETED: Trajectory CSV saved."
  log "STATE_SAVED: Cartographer pbstream saved."
  log "CSV_FILE: $CSV_FILE"
  log "PBSTREAM_FILE: $PBSTREAM_FILE"

  if [[ "$PAUSE_RUN_FOR_SCREENSHOT" == "true" ]]; then
    echo
    echo "============================================================"
    echo " WAITING_FOR_SCREENSHOT"
    echo "============================================================"
    echo "Bag: $RELATIVE_BAG"
    echo "Processing and trajectory export are complete."
    echo
    echo "Take your RViz screenshot now."
    echo "Press ENTER to continue with the next bag."
    echo "============================================================"

    read -r -p "> " _
    log "SCREENSHOT_PAUSE_COMPLETED: Continuing processing."
  fi

  log "CLEANUP: Stopping Cartographer launch..."

  kill "$LAUNCH_PID" 2>/dev/null || true
  wait "$LAUNCH_PID" || true

  log "COMPLETED: Successfully processed $RELATIVE_BAG."
  echo

done <<< "$BAGFILE_LIST"

CURRENT_BAG="all bags"
log "ALL_PROCESSING_COMPLETED: Processed $BAG_INDEX bag file(s)."
log "OUTPUT_DIRECTORY: /outputs"

CONTAINER_SCRIPT

log "COMPLETED: Docker processing finished."
log "OUTPUT_DIRECTORY: $OUTPUT_DIR"
log "All selected bag files have been processed."
