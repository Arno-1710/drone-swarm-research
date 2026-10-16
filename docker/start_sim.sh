#!/usr/bin/env bash
# ---------------------------------------------------------------------------
# Start the full drone sim stack INSIDE the container.
#
# Runs, in order:
#   1. PX4 SITL + Gazebo (x500 quadcopter)   -> spawns drone in the 3D world
#   2. Micro XRCE-DDS Agent                  -> bridges PX4 <-> ROS 2
#   3. drone_control nodes                   -> drone_server (ROS 2 services)
#                                               + position_node + CLI client
#
# Usage (inside the container):
#   ./start_sim.sh              # full stack
#   ./start_sim.sh --no-nodes   # sim + bridge only, no your-nodes
# ---------------------------------------------------------------------------
set -eo pipefail
# Note: NOT using -u (nounset) here — ROS 2 setup.bash files reference
# unset variables (e.g. AMENT_TRACE_SETUP_FILES) and break under set -u.

PX4_DIR=/workspace/PX4-Autopilot
DRONE_WS=/workspace/drone-sim/ros2_ws
ROS_SETUP=/opt/ros/jazzy/setup.bash

source "$ROS_SETUP"

# Force Gazebo to use the stable Ogre 1.x render engine under software rendering
# (Ogre 2.x segfaults in EGL/driCreateNewScreen3 without a dedicated hardware GPU)
export PX4_GZ_SIM_RENDER_ENGINE=ogre
export GZ_SIM_RENDER_ENGINE=ogre

# --- Allow arming without a Ground Control Station ---------------------------
# The gz_x500 airframe defaults NAV_DLL_ACT to 2 (hold-on-data-link-loss),
# which as a side effect makes PX4 REQUIRE a GCS connection to arm
# ("Preflight Fail: No connection to the GCS"). There is no QGroundControl
# in this headless sim, so arm would always fail. Set it to 0 (disabled).
# Applied here (idempotently) because the PX4 clone is NOT tracked by git —
# this way every fresh clone gets the same behavior.
AIRFRAME="$PX4_DIR/ROMFS/px4fmu_common/init.d-posix/airframes/4001_gz_x500"
if [[ -f "$AIRFRAME" ]] && grep -q 'param set-default NAV_DLL_ACT 2' "$AIRFRAME"; then
    sed -i 's/param set-default NAV_DLL_ACT 2/param set-default NAV_DLL_ACT 0/' "$AIRFRAME"
    echo "==> Patched airframe: NAV_DLL_ACT 2 -> 0 (no GCS required to arm)"
fi

# --- Force PX4's XRCE-DDS client to DDS protocol v3 ---------------------------
# The agent is built from source at v3.0.2 (apt has no package), which speaks
# DDS v3. PX4's SITL default is the v2 client -> handshake would fail silently.
# Enabled in the board defconfig (also NOT git-tracked -> patch here).
PX4BOARD="$PX4_DIR/boards/px4/sitl/default.px4board"
if [[ -f "$PX4BOARD" ]] && ! grep -qx 'CONFIG_UXRCE_DDS_CLIENT_USE_DDS_V3=y' "$PX4BOARD"; then
    sed -i '/CONFIG_UXRCE_DDS_CLIENT_USE_DDS_V3/d' "$PX4BOARD"   # drop stale/"is not set"
    echo 'CONFIG_UXRCE_DDS_CLIENT_USE_DDS_V3=y' >> "$PX4BOARD"
    echo "==> Enabled PX4 v3 DDS client (matches XRCE agent v3.0.2)"
fi

echo "==> [1/3] Launching PX4 SITL + Gazebo (x500)..."
# PX4's own gz_x500 target spawns the drone AND the Gazebo GUI.
(cd "$PX4_DIR" && make px4_sitl gz_x500) >> /tmp/sim.log 2>&1 &
PX4_PID=$!

echo "==> [2/3] Starting Micro XRCE-DDS Agent (udp4 port 8888)..."
sleep 5   # give PX4 a moment to come up
# v3.0.2 installs the binary as MicroXRCEAgent (v2 called it micro-xrce-dds-agent)
if command -v MicroXRCEAgent >/dev/null 2>&1; then
    MicroXRCEAgent udp4 -p 8888 >> /tmp/sim.log 2>&1 &
elif command -v micro-xrce-dds-agent >/dev/null 2>&1; then
    micro-xrce-dds-agent udp4 -p 8888 >> /tmp/sim.log 2>&1 &
else
    echo "    ERROR: XRCE agent binary not found"; exit 1
fi
AGENT_PID=$!

# --- Your ROS 2 nodes --------------------------------------------------------
if [[ "${1:-}" != "--no-nodes" ]]; then
    echo "==> [3/3] Building + launching drone_control nodes..."
    # Build in a subshell, but source the result in the PARENT shell so
    # ros2 can find the drone_control package.
    (cd "$DRONE_WS" && colcon build) || \
        echo "    (colcon build failed — check your package)"
    # shellcheck disable=SC1091
    source "$DRONE_WS/install/setup.bash"
    sleep 2

    # position_node -> background (just listens to odometry)
    ros2 run drone_control position_node >> /tmp/sim.log 2>&1 &
    NODES_PID=$!

    # drone_server -> background (Milestone 2 service facade; the ONLY process
    # that talks to PX4 offboard topics). Must be up before the CLI.
    ros2 run drone_control drone_server >> /tmp/sim.log 2>&1 &
    SERVER_PID=$!
    until ros2 service list 2>/dev/null | grep -q '/drone_control_server/takeoff'; do
        sleep 0.5
    done
    echo "    drone_server up (services on /drone_control_server/*)."

    # command_node (thin CLI) -> FOREGROUND, so your keyboard reaches it.
    # Milestone 2: it calls drone_server's services (no px4_msgs in the CLI).
    # Type:  takeoff [alt] / x 1 / y 5 / z -2 / up 2 / land / hold / arm / pos
    echo "    Interactive CLI below — type commands, Ctrl-C to stop."
    echo ""
    ros2 run drone_control command_node
else
    echo "==> [3/3] Skipping nodes (--no-nodes)."
    trap 'echo "Shutting down..."; kill 0 2>/dev/null; wait 2>/dev/null' INT TERM
    wait
fi

echo ""
echo "=========================================================="
echo "  Sim stack is up."
echo "  - Gazebo 3D view should be open on your desktop."
echo "  - drone_server (services) + position_node + CLI are running."
echo "  - Fly from the CLI:  takeoff / x 1 / y 5 / up 2 / land"
echo "    or call services:  ros2 service call /drone_control_server/takeoff ..."
echo "  Press Ctrl-C to tear everything down."
echo "=========================================================="

trap 'echo "Shutting down..."; kill 0 2>/dev/null; wait 2>/dev/null' INT TERM
wait
