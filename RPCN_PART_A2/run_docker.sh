#!/usr/bin/env bash

xhost +"local:docker@"

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
BAG_DIR="$(cd -- "$SCRIPT_DIR/../bagfiles" && pwd)"
DATA_DIR="$SCRIPT_DIR/data"
XSOCK=/tmp/.X11-unix
XAUTH="${XAUTHORITY:-$HOME/.Xauthority}"
mkdir -p "$DATA_DIR"

docker run \
  --name assignment_part_a \
  --rm \
  -it \
  --net=host \
  --privileged \
  -e "DISPLAY=$DISPLAY" \
  -v "$XSOCK:/tmp/.X11-unix" \
  -v "$XAUTH:/root/.Xauthority:rw" \
  -v "$BAG_DIR:/home/rpcn/backpack/bagfiles" \
  -v "$DATA_DIR:/home/rpcn/backpack/data" \
  -v "$SCRIPT_DIR/src/extract_imu_data.sh:/usr/local/bin/extract_imu_data.sh:ro" \
  rpcna bash
