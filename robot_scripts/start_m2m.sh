#!/usr/bin/env bash
#
# Linux port of start_m2m.ps1 for this project.
#
# Orchestrates the M2M handoff: starts the GFS-X ROS stack + camera on the
# GFS-X Pi, starts the rover's "ros" docker container, waits for Unity
# (running locally on this machine) to report ready, opens a reverse SSH
# tunnel so the rover container can reach Unity's M2M HTTP API, runs
# preflight checks, and finally triggers the rover's photo -> Yandex AI ->
# JSON -> Unity -> GFS-X handoff.
#
# Differences from the Windows version:
# - Uses the system `ssh` instead of ssh.exe; no base64/quoting workaround
#   is needed since the Windows OpenSSH quote-eating bug does not apply here.
# - The reverse tunnel is backgrounded with `ssh -f -N` instead of opening a
#   separate PowerShell window; ExitOnForwardFailure=yes makes `set -e` catch
#   a failed tunnel the same way the PS1 script's `throw` did.
# - `~/anyman` (the PS1 default) was replaced with `~/team2`, which is this
#   project's actual deploy path on the GFS-X Pi (see gfsx-started/start_robot_team2.sh
#   and guide/.../ROBOT_CONNECTION.md).
# - Unity health JSON is parsed with `jq` instead of Invoke-RestMethod.

set -euo pipefail

GFSX_IP="192.168.2.156"
GFSX_USER="pi"
GFSX_TEAM="team2"
ROVER_IP="192.168.2.17"
ROVER_USER="robomarvel"
TUNNEL_PORT="18089"
UNITY_WAIT_SECONDS="300"

usage() {
    cat <<USAGE
Usage: $(basename "$0") [options]

  --gfsx-ip IP           GFS-X Raspberry Pi address (default: $GFSX_IP)
  --gfsx-team NAME        Team folder/script suffix on the Pi (default: $GFSX_TEAM)
  --rover-ip IP          RoboMarvel rover address (default: $ROVER_IP)
  --tunnel-port PORT     Reverse tunnel port on the rover's docker gateway (default: $TUNNEL_PORT)
  --unity-wait SECONDS   How long to wait for Unity to become ready (default: $UNITY_WAIT_SECONDS)
  -h, --help             Show this help
USAGE
}

while [[ $# -gt 0 ]]; do
    case "$1" in
        --gfsx-ip) GFSX_IP="$2"; shift 2 ;;
        --gfsx-team) GFSX_TEAM="$2"; shift 2 ;;
        --rover-ip) ROVER_IP="$2"; shift 2 ;;
        --tunnel-port) TUNNEL_PORT="$2"; shift 2 ;;
        --unity-wait) UNITY_WAIT_SECONDS="$2"; shift 2 ;;
        -h|--help) usage; exit 0 ;;
        *) echo "Unknown option: $1" >&2; usage >&2; exit 1 ;;
    esac
done

GFSX_TARGET="${GFSX_USER}@${GFSX_IP}"
ROVER_TARGET="${ROVER_USER}@${ROVER_IP}"
UNITY_HEALTH_URL="http://127.0.0.1:8088/api/m2m/health"

for tool in ssh curl jq; do
    command -v "$tool" >/dev/null 2>&1 || {
        echo "Required tool '$tool' was not found in PATH." >&2
        exit 1
    }
done

step() {
    echo
    echo "=================================================="
    echo "$1"
    echo "=================================================="
}

# ssh options shared by every remote call; ConnectTimeout fails fast on a
# wrong/offline IP instead of hanging, ServerAlive* detects a dead session.
SSH_OPTS=(-o ConnectTimeout=10 -o ServerAliveInterval=15 -o ServerAliveCountMax=4)

run_remote() {
    local target="$1" script="$2"
    ssh "${SSH_OPTS[@]}" "$target" bash -s <<<"$script"
}

capture_remote() {
    local target="$1" script="$2"
    ssh "${SSH_OPTS[@]}" "$target" bash -s <<<"$script" 2>&1
}

tcp_port_open() {
    local host="$1" port="$2"
    timeout 2 bash -c "exec 3<>/dev/tcp/$host/$port" 2>/dev/null
}

wait_tcp_port() {
    local host="$1" port="$2" timeout_seconds="${3:-40}"
    local deadline=$((SECONDS + timeout_seconds))
    while (( SECONDS < deadline )); do
        tcp_port_open "$host" "$port" && return 0
        sleep 2
    done
    echo "Port ${host}:${port} did not become available." >&2
    return 1
}

unity_health_json() {
    curl -fsS --max-time 4 "$UNITY_HEALTH_URL" 2>/dev/null || true
}

wait_unity() {
    local timeout_seconds="$1"
    local deadline=$((SECONDS + timeout_seconds))
    while (( SECONDS < deadline )); do
        local health
        health="$(unity_health_json)"
        if [[ -n "$health" ]]; then
            local ok ros_connected sensors_fresh emergency_stop
            ok="$(jq -r '.ok // false' <<<"$health" 2>/dev/null || echo false)"
            ros_connected="$(jq -r '.ros_connected // false' <<<"$health" 2>/dev/null || echo false)"
            sensors_fresh="$(jq -r '.sensors_fresh // false' <<<"$health" 2>/dev/null || echo false)"
            emergency_stop="$(jq -r '.emergency_stop // true' <<<"$health" 2>/dev/null || echo true)"
            if [[ "$ok" == "true" && "$ros_connected" == "true" &&
                  "$sensors_fresh" == "true" && "$emergency_stop" == "false" ]]; then
                echo "Unity and GFS-X are ready."
                return 0
            fi
        fi
        echo "Waiting for Unity Play and fresh GFS-X sensors..."
        sleep 3
    done
    echo "Unity did not become ready in ${timeout_seconds} seconds." >&2
    return 1
}

close_stale_tunnel() {
    local forward_spec="$1" target="$2"
    local pids
    pids="$(pgrep -f -- "-R ${forward_spec} .*${target}" 2>/dev/null || true)"
    for pid in $pids; do
        echo "Stopping old tunnel PID=$pid"
        kill "$pid" 2>/dev/null || true
    done
}

step "1. Start GFS-X ROS server"

GFSX_STARTUP_SCRIPT="$(cat <<EOF
set -e

cd ~/${GFSX_TEAM}
./start_robot_${GFSX_TEAM}.sh

echo
echo "Checking ROS topics..."

docker exec xiao_ros_brain bash -lc \\
  'source /opt/ros/noetic/setup.bash &&
   rostopic list'

docker exec xiao_ros_brain bash -lc \\
  'source /opt/ros/noetic/setup.bash &&
   timeout 12 rostopic echo -n 1 /sensor/data'

ss -ltn | grep ':10000'
EOF
)"

run_remote "$GFSX_TARGET" "$GFSX_STARTUP_SCRIPT"
echo "GFS-X ROS server is running."

step "2. Start or reuse GFS-X camera"

if tcp_port_open "$GFSX_IP" 8080; then
    echo "GFS-X camera already listens on ${GFSX_IP}:8080."
else
    CAMERA_STARTUP_SCRIPT="$(cat <<EOF
set -e

cd ~/${GFSX_TEAM}

pkill -f '[c]amera_stream_${GFSX_TEAM}.py' 2>/dev/null || true

nohup ./camera_stream_${GFSX_TEAM}.sh \\
  >/tmp/camera_stream_${GFSX_TEAM}.log \\
  2>&1 \\
  </dev/null &

echo "Camera process started."
EOF
)"

    run_remote "$GFSX_TARGET" "$CAMERA_STARTUP_SCRIPT"

    if ! wait_tcp_port "$GFSX_IP" 8080 40; then
        run_remote "$GFSX_TARGET" "cat /tmp/camera_stream_${GFSX_TEAM}.log 2>/dev/null || true"
        exit 1
    fi

    echo "GFS-X camera is running."
fi

step "3. Start rover Docker container and clean stale tunnel"

ROVER_PREPARATION_SCRIPT="$(cat <<EOF
set -e

if docker inspect ros >/dev/null 2>&1; then
    docker start ros >/dev/null 2>&1 || true
else
    cd /home/robomarvel/robomarvel
    docker compose up -d
fi

gateway=\$(docker inspect ros \\
  --format '{{range .NetworkSettings.Networks}}{{.Gateway}}{{end}}')

if [ -z "\$gateway" ]; then
    echo "Docker gateway was not found." >&2
    exit 1
fi

if ss -ltn | grep -q ':${TUNNEL_PORT}'; then
    sudo fuser -k ${TUNNEL_PORT}/tcp || true
fi

echo "__DOCKER_GATEWAY__=\$gateway"
EOF
)"

ROVER_OUTPUT="$(capture_remote "$ROVER_TARGET" "$ROVER_PREPARATION_SCRIPT")"
echo "$ROVER_OUTPUT"

DOCKER_GATEWAY="$(grep -oP '(?<=__DOCKER_GATEWAY__=)(\d{1,3}\.){3}\d{1,3}' <<<"$ROVER_OUTPUT" | tail -n 1)"

if [[ -z "$DOCKER_GATEWAY" ]]; then
    echo "Docker gateway was not found in rover output." >&2
    exit 1
fi

echo "Rover Docker gateway: $DOCKER_GATEWAY"

step "4. Wait for Unity and YOLO"

echo "Start these manually now:"
echo "1. robot_scripts/yolo_vision_node.py"
echo "2. Unity scene RealRobotInference"
echo "3. Press Play in Unity"
echo
echo "This script does not launch Unity or YOLO."

wait_unity "$UNITY_WAIT_SECONDS"

step "5. Open reverse SSH tunnel"

FORWARD_SPEC="${DOCKER_GATEWAY}:${TUNNEL_PORT}:127.0.0.1:8088"

close_stale_tunnel "$FORWARD_SPEC" "$ROVER_TARGET"

echo "Opening SSH reverse tunnel: $FORWARD_SPEC -> $ROVER_TARGET"
ssh -f -N \
    -o ServerAliveInterval=15 \
    -o ServerAliveCountMax=4 \
    -o TCPKeepAlive=yes \
    -o ExitOnForwardFailure=yes \
    -R "$FORWARD_SPEC" \
    "$ROVER_TARGET"
echo "SSH tunnel established in background."

step "6. Verify tunnel, rover camera and configuration"

EXPECTED_UNITY_API_URL="http://${DOCKER_GATEWAY}:${TUNNEL_PORT}/api/m2m"

PREFLIGHT_TEMPLATE="$(cat <<'EOF'
set -e

expected_url='__EXPECTED_URL__'

actual_url=$(docker exec ros bash -lc \
  "sed -n 's/^UNITY_API_URL=//p' \
   /src/rover_m2m/yandex-cloud.env | tail -n 1 | tr -d '\r'")

actual_url=${actual_url%/}

if [ "$actual_url" != "$expected_url" ]; then
    echo "Wrong UNITY_API_URL." >&2
    echo "Expected: $expected_url" >&2
    echo "Actual:   $actual_url" >&2
    exit 1
fi

docker exec ros curl \
  --fail \
  --max-time 5 \
  "__HEALTH_URL__"

echo

docker exec ros curl \
  --fail \
  --max-time 20 \
  --output /tmp/m2m-rover-camera.jpg \
  http://127.0.0.1:8091/api/camera/snapshot.jpg

docker exec ros python3 -c '
path = "/tmp/m2m-rover-camera.jpg"
size = __import__("os").path.getsize(path)
header = open(path, "rb").read(3)
if header != b"\xff\xd8\xff":
    raise SystemExit("Not a valid JPEG (bad header): " + repr(header))
print(f"{path}: JPEG image, {size} bytes")
'

docker exec ros python3 \
  /src/rover_m2m/rover_dispatcher.py \
  --help >/dev/null

echo "Preflight completed."
EOF
)"

PREFLIGHT_SCRIPT="${PREFLIGHT_TEMPLATE//__EXPECTED_URL__/$EXPECTED_UNITY_API_URL}"
PREFLIGHT_SCRIPT="${PREFLIGHT_SCRIPT//__HEALTH_URL__/$EXPECTED_UNITY_API_URL/health}"

run_remote "$ROVER_TARGET" "$PREFLIGHT_SCRIPT"

step "7. Confirm M2M handoff"

echo "Before continuing, verify:"
echo "- RoboMarvel is stopped near the ball."
echo "- The ball is visible in the rover camera."
echo "- Unity is in Play mode."
echo "- YOLO is running."
echo "- GFS-X is initially raised above the floor."
echo "- Emergency stop is available."

read -r -p "Type SEND to continue: " CONFIRMATION

if [[ "$CONFIRMATION" != "SEND" ]]; then
    echo "Cancelled."
    exit 0
fi

step "8. Rover photo -> Yandex AI -> JSON -> Unity -> GFS-X"

HANDOFF_SCRIPT="$(cat <<'EOF'
set -e

docker exec ros bash -lc \
  'source /opt/ros/jazzy/setup.bash &&
   source /src/install/setup.bash &&
   python3 /src/rover_m2m/search_and_handoff.py \
     --env-file /src/rover_m2m/yandex-cloud.env'
EOF
)"

run_remote "$ROVER_TARGET" "$HANDOFF_SCRIPT"

echo
echo "M2M chain completed successfully."
echo "The reverse SSH tunnel keeps running in the background (ssh -f -N -R ${FORWARD_SPEC} ${ROVER_TARGET})."
echo "To stop it later: pkill -f -- \"-R ${FORWARD_SPEC}.*${ROVER_TARGET}\""
