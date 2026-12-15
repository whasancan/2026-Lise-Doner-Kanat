#!/usr/bin/env bash
# ==============================================================================
# Izole ArduCopter SITL baslatici (Gazebo Harmonic JSON backend)
# Sistem Python'unu degil, yalnizca third_party/.venv_ardupilot ortamini kullanir.
# ==============================================================================
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/env.sh"

if [ ! -x "$ARDUCOPTER_BIN" ]; then
    echo "HATA: ArduCopter SITL binary bulunamadi: $ARDUCOPTER_BIN" >&2
    exit 1
fi

export PATH="$ARDUPILOT_VENV/bin:$ARDUPILOT_DIR/Tools/autotest:$PATH"
cd "$ARDUPILOT_DIR/ArduCopter"

exec "$ARDUPILOT_PYTHON" "$ARDUPILOT_DIR/Tools/autotest/sim_vehicle.py" \
    -v ArduCopter \
    -f gazebo-iris \
    --model JSON \
    --no-rebuild \
    "$@"
