#!/usr/bin/env bash
set -Eeuo pipefail

BAG_ROOT="${1:-/home/rpcn/backpack/bagfiles}"
DATA_ROOT="${2:-/home/rpcn/backpack/data}"
IMU_TOPIC="${IMU_TOPIC:-/imu/data}"
listener_pid=
player_pid=
temp_output=
temp_log=
temp_player_log=

cleanup() {
  if [[ -n "$listener_pid" ]]; then
    kill -INT "$listener_pid" 2>/dev/null || true
    wait "$listener_pid" 2>/dev/null || true
  fi
  if [[ -n "$player_pid" ]]; then
    kill -INT "$player_pid" 2>/dev/null || true
    wait "$player_pid" 2>/dev/null || true
  fi
  [[ -z "$temp_output" ]] || rm -f -- "$temp_output"
  [[ -z "$temp_log" ]] || rm -f -- "$temp_log"
  [[ -z "$temp_player_log" ]] || rm -f -- "$temp_player_log"
}
trap cleanup EXIT

if [[ -f /opt/ros/noetic/setup.bash ]]; then
  export ROS_MASTER_URI="${ROS_MASTER_URI:-http://localhost:11311}"
  source /opt/ros/noetic/setup.bash
fi

for command in rosbag rostopic rosparam; do
  if ! command -v "$command" >/dev/null 2>&1; then
    printf 'Required ROS command not found: %s\n' "$command" >&2
    exit 127
  fi
done

if [[ ! -d "$BAG_ROOT" ]]; then
  printf 'Bag directory not found: %s\n' "$BAG_ROOT" >&2
  exit 1
fi

if ! rosparam list >/dev/null 2>&1; then
  printf 'ROS master is not running. Start roscore in another container terminal first.\n' >&2
  exit 1
fi

BAG_ROOT="$(cd -- "$BAG_ROOT" && pwd)"
mkdir -p "$DATA_ROOT"
DATA_ROOT="$(cd -- "$DATA_ROOT" && pwd)"

mapfile -d '' -t bags < <(find "$BAG_ROOT" -type f -name '*.bag' -print0 | sort -z)
if (( ${#bags[@]} == 0 )); then
  printf 'No .bag files found under %s\n' "$BAG_ROOT" >&2
  exit 1
fi

for bag in "${bags[@]}"; do
  relative_bag="${bag#"$BAG_ROOT"/}"
  output="$DATA_ROOT/${relative_bag%.bag}.csv"
  mkdir -p "$(dirname -- "$output")"
  temp_output="$(mktemp "${output}.tmp.XXXXXX")"
  temp_log="$(mktemp)"
  temp_player_log="$(mktemp)"
  node_name="a2_imu_extract_$$"

  printf 'Playing %s and recording %s to %s\n' "$relative_bag" "$IMU_TOPIC" "$output"
  rosbag play --clock --delay=1 "$bag" >"$temp_player_log" 2>&1 &
  player_pid=$!

  PYTHONUNBUFFERED=1 rostopic echo -p "$IMU_TOPIC" "__name:=$node_name" \
    >"$temp_output" 2>"$temp_log" &
  listener_pid=$!

  subscribed=false
  for _ in {1..100}; do
    if ! kill -0 "$player_pid" 2>/dev/null; then
      wait "$player_pid" || true
      player_pid=
      printf 'Bag playback ended before a subscriber connected to %s\n' "$IMU_TOPIC" >&2
      cat "$temp_player_log" >&2
      exit 1
    fi
    if ! kill -0 "$listener_pid" 2>/dev/null; then
      printf 'IMU topic listener exited before subscribing to %s\n' "$IMU_TOPIC" >&2
      cat "$temp_log" >&2
      exit 1
    fi
    if rostopic info "$IMU_TOPIC" 2>/dev/null | grep -Fq "/$node_name"; then
      subscribed=true
      break
    fi
    sleep 0.1
  done
  if [[ "$subscribed" != true ]]; then
    printf 'Timed out waiting for a subscriber to %s\n' "$IMU_TOPIC" >&2
    cat "$temp_log" >&2
    cat "$temp_player_log" >&2
    exit 1
  fi

  if ! wait "$player_pid"; then
    player_pid=
    printf 'Failed to play bag: %s\n' "$relative_bag" >&2
    cat "$temp_player_log" >&2
    exit 1
  fi
  player_pid=

  kill -INT "$listener_pid" 2>/dev/null || true
  wait "$listener_pid" 2>/dev/null || true
  listener_pid=

  if ! awk -F, 'NR > 1 && NF > 1 { found = 1 } END { exit !found }' "$temp_output"; then
    printf 'No IMU messages were recorded from %s in %s\n' "$IMU_TOPIC" "$relative_bag" >&2
    cat "$temp_log" >&2
    exit 1
  fi

  mv -- "$temp_output" "$output"
  temp_output=
  rm -f -- "$temp_log"
  temp_log=
  rm -f -- "$temp_player_log"
  temp_player_log=
done

printf 'Finished extracting %d bag(s) to %s\n' "${#bags[@]}" "$DATA_ROOT"
