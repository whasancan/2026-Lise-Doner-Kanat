#!/usr/bin/env bash
# ==============================================================================
# Liseler Arasi Doner Kanat - Gazebo Harmonic + ArduCopter SITL + ros_gz_bridge
# Kullanim:
#   bash scripts/start_sim.sh              (GUI acik)
#   bash scripts/start_sim.sh --headless   (GUI kapali, test/CI icin)
# ==============================================================================
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/env.sh"

HEADLESS=0
if [ "${1:-}" = "--headless" ]; then
    HEADLESS=1
fi

# Onceki takili kalmis malatya/arducopter sureclerini temizle (iki gz server cakismasin)
pkill -TERM -f "[m]alatya_field.sdf|[g]z sim server|[g]z sim gui|[a]rducopter" 2>/dev/null || true
sleep 0.5

WORLD_FILE="$LISE_WS/src/lise_sim/worlds/malatya_field.sdf"
PARM_DEFAULT="$ARDUPILOT_DIR/Tools/autotest/default_params/copter.parm"
PARM_IRIS="$ARDUPILOT_DIR/Tools/autotest/default_params/gazebo-iris.parm"
PARM_LISE="$LISE_WS/src/lise_sim/config/lise_copter.parm"
PARM_SITL="$LISE_WS/src/lise_sim/config/sitl_overrides.parm"

GZ_ARGS=(-r "$WORLD_FILE")
if [ "$HEADLESS" -eq 1 ]; then
    GZ_ARGS=(-s -r "$WORLD_FILE")
fi

PIDS=()
_CLEANED=0
cleanup() {
    if [ "$_CLEANED" -eq 1 ]; then return; fi
    _CLEANED=1
    for pid in "${PIDS[@]}"; do
        pkill -TERM -P "$pid" 2>/dev/null || true
        kill -TERM "$pid" 2>/dev/null || true
    done
    pkill -TERM -f "[g]z sim server|[g]z sim gui|[a]rducopter" 2>/dev/null || true
    sleep 0.5
    for pid in "${PIDS[@]}"; do
        pkill -KILL -P "$pid" 2>/dev/null || true
        kill -KILL "$pid" 2>/dev/null || true
    done
    pkill -KILL -f "[g]z sim server|[g]z sim gui|[a]rducopter" 2>/dev/null || true
}
trap cleanup EXIT INT TERM

echo "[start_sim] Launching Gazebo Harmonic (malatya_field.sdf)..."
gz sim "${GZ_ARGS[@]}" &
PIDS+=($!)
sleep 3

echo "[start_sim] Launching ArduCopter 4.5 SITL (Malatya GPS, JSON backend)..."
"$ARDUCOPTER_BIN" \
    --model JSON \
    --speedup 1 \
    --home 38.3552,38.2156,862,90 \
    --defaults "$PARM_DEFAULT,$PARM_IRIS,$PARM_LISE,$PARM_SITL" \
    --serial0 tcp:0 \
    --wipe &
PIDS+=($!)

echo "[start_sim] Launching ros_gz_bridge (camera + 2 payload detach + 2 payload odom)..."
ros2 run ros_gz_bridge parameter_bridge \
    /lise/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image \
    /lise/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo \
    /lise/payload_red/detach@std_msgs/msg/Empty]gz.msgs.Empty \
    /lise/payload_blue/detach@std_msgs/msg/Empty]gz.msgs.Empty \
    /lise/payload_red/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry \
    /lise/payload_blue/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry &
PIDS+=($!)

wait
