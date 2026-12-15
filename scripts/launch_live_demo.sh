#!/usr/bin/env bash
# ==============================================================================
# Tek komutla canli gorsel demo:
#   Gazebo Harmonic (GUI) + ArduCopter 4.5 SITL + ros_gz_bridge
#   + mavlink_bridge_node + vision_node + mission_fsm_node + PyQt5 GCS
# Ctrl+C veya YKI penceresini kapatinca TUM surecler temizce sonlanir.
# ==============================================================================
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/env.sh"

# Onceki takili surecleri temizle
pkill -TERM -f "[g]z sim server|[g]z sim gui|[a]rducopter|[m]avlink_bridge_node|[v]ision_node|[m]ission_fsm_node|[g]cs_node|[p]arameter_bridge" 2>/dev/null || true
sleep 0.5

PIDS=()
_CLEANED=0
cleanup() {
    if [ "$_CLEANED" -eq 1 ]; then return; fi
    _CLEANED=1
    echo ""
    echo "[demo] Tum sim ve ROS 2 surecleri kapatiliyor..."
    for pid in "${PIDS[@]}"; do
        pkill -TERM -P "$pid" 2>/dev/null || true
        kill -TERM "$pid" 2>/dev/null || true
    done
    pkill -TERM -f "[g]z sim server|[g]z sim gui|[a]rducopter|[m]avlink_bridge_node|[v]ision_node|[m]ission_fsm_node|[p]arameter_bridge" 2>/dev/null || true
    sleep 0.6
    for pid in "${PIDS[@]}"; do
        pkill -KILL -P "$pid" 2>/dev/null || true
        kill -KILL "$pid" 2>/dev/null || true
    done
    pkill -KILL -f "[g]z sim server|[g]z sim gui|[a]rducopter" 2>/dev/null || true
    echo "[demo] Temizlendi."
}
trap cleanup EXIT INT TERM

echo "[demo] 1/5 Sim (Gazebo Harmonic + ArduCopter SITL + ros_gz_bridge) baslatiliyor..."
bash "$SCRIPT_DIR/start_sim.sh" &
PIDS+=($!)
sleep 6

echo "[demo] 2/5 mavlink_bridge_node baslatiliyor..."
ros2 run lise_flight_bridge mavlink_bridge_node --ros-args -p sim_mode:=true &
PIDS+=($!)
sleep 2

echo "[demo] 3/5 vision_node baslatiliyor..."
ros2 run lise_vision vision_node &
PIDS+=($!)

echo "[demo] 4/5 mission_fsm_node baslatiliyor..."
ros2 run lise_mission mission_fsm_node &
PIDS+=($!)
sleep 1

echo "[demo] 5/5 PyQt5 YKI (gcs_node) aciliyor... (Kapatmak icin YKI penceresini kapatin veya Ctrl+C)"
ros2 run lise_gcs gcs_node &
GCS_PID=$!
PIDS+=($GCS_PID)
wait "$GCS_PID" || true
