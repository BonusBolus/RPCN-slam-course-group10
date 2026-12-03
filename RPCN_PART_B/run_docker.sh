
#!/usr/bin/env bash
set -Eeuo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"

BAG_DIR="$(cd -- "$SCRIPT_DIR/../bagfiles" && pwd)"
DATA_DIR="$SCRIPT_DIR/data"

CONTAINER_NAME="assignment_part_b"
IMAGE_NAME="rpcnb"

XSOCK=/tmp/.X11-unix
XAUTH="${XAUTHORITY:-$HOME/.Xauthority}"

mkdir -p "$DATA_DIR"

if [[ -z "${DISPLAY:-}" ]]; then
    echo "DISPLAY is not set. Check WSLg configuration." >&2
    exit 1
fi

if [[ ! -f "$XAUTH" ]]; then
    echo "Xauthority file does not exist or is not a regular file: $XAUTH" >&2
    exit 1
fi

if [[ ! -d "$BAG_DIR" ]]; then
    echo "Bagfile directory does not exist: $BAG_DIR" >&2
    exit 1
fi

if [[ ! -d "$XSOCK" ]]; then
    echo "X11 socket directory not found: $XSOCK" >&2
    exit 1
fi

# Allow Docker containers to access the X server.
xhost +local:docker

trap 'xhost -local:docker >/dev/null 2>&1 || true' EXIT

docker run \
    --name "$CONTAINER_NAME" \
    --rm \
    -it \
    --net=host \
    --privileged \
    -e "DISPLAY=$DISPLAY" \
    -v "$XSOCK:/tmp/.X11-unix" \
    -v "$XAUTH:/root/.Xauthority:rw" \
    -v "$BAG_DIR:/bags" \
    -v "$DATA_DIR:/outputs" \
    "$IMAGE_NAME" bash
