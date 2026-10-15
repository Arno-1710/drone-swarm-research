#!/usr/bin/env bash
# =============================================================================
# ArduPilot SITL launcher  (second sim option, alongside the PX4 stack)
#
# Runs ArduCopter SITL natively (it is already built in ~/ardupilot) and
# bridges MAVLink to UDP 127.0.0.1:14550 so QGroundControl auto-connects.
#
# The PX4 sim (docker/start_sim.sh) and this ArduPilot sim are ALTERNATIVES —
# do not run both at once (they both want UDP 14550 and the simulator ports).
#
# Usage:
#   ./run_ardu.sh              # ArduCopter + MAVProxy + QGC on 14550
#   ./run_ardu.sh --console    # also open MAVProxy map/console windows
# =============================================================================
set -eo pipefail

ARDUPILOT_DIR="${ARDUPILOT_DIR:-$HOME/ardupilot}"
VENV="$HOME/ardupilot-venv"
GCS_OUT="127.0.0.1:14550"   # QGroundControl's default UDP listen port

# --- Preconditions -----------------------------------------------------------
if [[ ! -x "$ARDUPILOT_DIR/build/sitl/bin/arducopter" ]]; then
    echo "ERROR: ArduCopter SITL not built at $ARDUPILOT_DIR/build/sitl/bin/arducopter"
    echo "       Build it:  cd $ARDUPILOT_DIR && python3 -m pymavlink.tools.mavgen || sim_vehicle.py will auto-build"
    exit 1
fi
if [[ ! -x "$VENV/bin/python" ]]; then
    echo "ERROR: ArduPilot venv missing at $VENV"
    echo "       Create it:  python3 -m venv $VENV && $VENV/bin/pip install pymavlink mavproxy pexpect"
    exit 1
fi

# Put the venv FIRST on PATH so sim_vehicle.py can find mavproxy.py
export PATH="$VENV/bin:$PATH"

echo "==> ArduPilot SITL (ArduCopter)"
echo "    repo:   $ARDUPILOT_DIR"
echo "    venv:   $VENV"
echo "    QGC out: $GCS_OUT  (start QGroundControl; it auto-connects)"
echo

# Extra flags
EXTRA=()
if [[ "${1:-}" == "--console" ]]; then
    EXTRA+=(--console --map)     # open MAVProxy console + map windows
fi

cd "$ARDUPILOT_DIR"
# --no-rebuild : SITL binary already built (skip the slow C++ build)
# -w           : wipe eeprom so each run starts clean
# -t 0         : home location = 0 (SITL default)
# --out        : forward MAVLink to QGC
# -m --daemon  : run MAVProxy as the MAVLink hub (no interactive prompt)
exec "$VENV/bin/python" Tools/autotest/sim_vehicle.py \
    -v ArduCopter \
    --no-rebuild \
    -w \
    -t 0 \
    --out "$GCS_OUT" \
    -m --daemon \
    "${EXTRA[@]}"
