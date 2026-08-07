#!/usr/bin/env bash
# View REAL-1's cameras from this laptop.
#
# Copies camera_stream_server.py to REAL-1, starts it there, and forwards its
# port back over SSH so the streams open in a local browser. The laptop never
# joins the robot's DDS graph -- that does not work from here (see CLAUDE.md).
#
#   ./view_real1_cameras.sh                        # auto-detect
#   ./view_real1_cameras.sh --list                 # show what it would serve
#   ./view_real1_cameras.sh --include-depth
#   ./view_real1_cameras.sh --mode device          # only if ROS is NOT running
#   ./view_real1_cameras.sh --domain 42            # override the ROS domain
#
# Ctrl-C stops the remote server and tears down the tunnel.

set -euo pipefail

HOST="${REAL1_HOST:-kinova@10.12.140.145}"
PORT=8420
# The bringup launch on REAL-1 does not export ROS_DOMAIN_ID, so its cameras
# publish on domain 0 -- not the 42 used elsewhere in this project. Deliberately
# NOT inherited from this shell's ROS_DOMAIN_ID, which is 42 here and would
# silently find an empty graph.
DOMAIN="${REAL1_ROS_DOMAIN_ID:-0}"
REMOTE_PATH="/tmp/camera_stream_server.py"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
LOCAL_SERVER="$SCRIPT_DIR/camera_stream_server.py"

# Anything we do not consume ourselves is forwarded to the remote server.
REMOTE_ARGS=()
while [[ $# -gt 0 ]]; do
  case "$1" in
    --port) PORT="$2"; shift 2 ;;
    --host) HOST="$2"; shift 2 ;;
    --domain) DOMAIN="$2"; shift 2 ;;
    -h|--help) sed -n '2,15p' "${BASH_SOURCE[0]}" | sed 's/^# \?//'; exit 0 ;;
    *) REMOTE_ARGS+=("$1"); shift ;;
  esac
done

[[ -f "$LOCAL_SERVER" ]] || { echo "missing $LOCAL_SERVER" >&2; exit 1; }

echo "==> copying server to $HOST"
scp -q "$LOCAL_SERVER" "$HOST:$REMOTE_PATH"

REMOTE_CMD="source /opt/ros/humble/setup.bash
            source /home/kinova/ros2_kortex_ws/install/setup.bash 2>/dev/null || true
            export ROS_DOMAIN_ID=$DOMAIN
            python3 $REMOTE_PATH --port $PORT ${REMOTE_ARGS[*]:-}"

# --list is a one-shot query: run it and exit, no tunnel or browser.
if [[ " ${REMOTE_ARGS[*]:-} " == *" --list "* ]]; then
  ssh "$HOST" "$REMOTE_CMD"
  exit 0
fi

CLEANED=0
cleanup() {
  # Both INT and EXIT fire on Ctrl-C; without this the teardown runs twice.
  [[ $CLEANED -eq 1 ]] && return
  CLEANED=1
  echo
  echo "==> stopping remote server"
  # The bracket stops the pattern matching this very SSH command line, which
  # would otherwise make pkill kill its own shell. Escalate to KILL: the
  # server has been observed to survive a plain TERM.
  ssh -o BatchMode=yes "$HOST" \
    "pkill -f '[c]amera_stream_server.py'; sleep 2; pkill -9 -f '[c]amera_stream_server.py'; true" \
    2>/dev/null || true
  [[ -n "${SSH_PID:-}" ]] && kill "$SSH_PID" 2>/dev/null || true
}
trap cleanup EXIT INT TERM

echo "==> starting server on REAL-1 (ROS_DOMAIN_ID=$DOMAIN), forwarding localhost:$PORT"
# -tt so Ctrl-C reaches the remote process. The server binds to loopback on
# REAL-1, so it is reachable only through this tunnel.
ssh -tt -L "${PORT}:localhost:${PORT}" "$HOST" "$REMOTE_CMD" &
SSH_PID=$!

URL="http://localhost:${PORT}/"
echo "==> waiting for the stream server..."
# ROS discovery needs a few seconds to settle before the server binds; polling
# immediately just fills the screen with ssh "connect failed" channel errors.
sleep 6
for _ in $(seq 1 60); do
  if curl -sf -o /dev/null --max-time 1 "$URL"; then
    echo "==> up: $URL"
    (xdg-open "$URL" >/dev/null 2>&1 &) || true
    break
  fi
  sleep 0.5
done

echo "==> Ctrl-C to stop"
wait "$SSH_PID"
