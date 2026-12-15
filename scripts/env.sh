#!/usr/bin/env bash
# ==============================================================================
# Liseler Arasi Doner Kanat - Izole ArduPilot + Gazebo Harmonic + ROS 2 Ortami
# Mevcut PX4-Autopilot, hvl_ws, detect_ws ve ~/.bashrc kurulumlarina DOKUNMAZ.
# Kullanim: source /home/hasancan/Desktop/lise/scripts/env.sh
# ==============================================================================

_LISE_SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export LISE_WS="$(cd "$_LISE_SCRIPT_DIR/.." && pwd)"

export ARDUPILOT_DIR="$LISE_WS/third_party/ardupilot"
export ARDUPILOT_GZ_DIR="$LISE_WS/third_party/ardupilot_gazebo"
export ARDUPILOT_VENV="$LISE_WS/third_party/.venv_ardupilot"
export ARDUPILOT_PYTHON="$ARDUPILOT_VENV/bin/python"
export ARDUCOPTER_BIN="$ARDUPILOT_DIR/build/sitl/bin/arducopter"

# 1. ROS 2 Humble (apt kurulumu) + Harmonic ros_gz_ws overlay
#    Not: .venv_ardupilot PATH'e eklenmez; boylece ROS 2 / cv_bridge sistem Python 3.10 ile calisir.
_LISE_HAD_NOUNSET=0
case $- in *u*) _LISE_HAD_NOUNSET=1; set +u ;; esac
if [ -f /opt/ros/humble/setup.bash ]; then
    source /opt/ros/humble/setup.bash
fi
if [ -f "$HOME/ros_gz_ws/install/setup.bash" ]; then
    source "$HOME/ros_gz_ws/install/setup.bash"
fi
if [ -f "$LISE_WS/install/setup.bash" ]; then
    source "$LISE_WS/install/setup.bash"
fi
if [ "$_LISE_HAD_NOUNSET" -eq 1 ]; then set -u; fi
unset _LISE_HAD_NOUNSET

# 2. Gazebo Harmonic (PX4 path'lerinden bagimsiz, yalnizca bu kabuk icin)
export GZ_VERSION=harmonic
export GZ_SIM_SYSTEM_PLUGIN_PATH="$ARDUPILOT_GZ_DIR/build${GZ_SIM_SYSTEM_PLUGIN_PATH:+:$GZ_SIM_SYSTEM_PLUGIN_PATH}"
export GZ_SIM_RESOURCE_PATH="$ARDUPILOT_GZ_DIR/models:$ARDUPILOT_GZ_DIR/worlds${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"

if [ -d "$LISE_WS/src/lise_sim/models" ]; then
    export GZ_SIM_RESOURCE_PATH="$LISE_WS/src/lise_sim/models:$LISE_WS/src/lise_sim/worlds:$GZ_SIM_RESOURCE_PATH"
fi

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-1}"

unset _LISE_SCRIPT_DIR
