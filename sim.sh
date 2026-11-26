#!/usr/bin/env bash
# ---------------------------------------------------------------------------
# sim.sh — one-command launcher for the drone sim. Run from THIS machine's
# terminal (not inside Docker). Handles the container + Gazebo GUI wiring.
#
#   ./sim.sh single     one PX4 drone + interactive CLI (takeoff/x/y/z/land)
#   ./sim.sh swarm      two PX4 drones + swarm coordinator (leader-follower)
#   ./sim.sh ardupilot  ArduPilot SITL + QGroundControl (native, no Docker)
#   ./sim.sh down       tear down any running sim containers
#   ./sim.sh shell      open a shell in a running sim container
#
# First run of a Docker mode builds the image (slow, one-time).
# ---------------------------------------------------------------------------
set -euo pipefail

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PX4_DIR="${PX4_DIR:-$HOME/PX4-Autopilot}"
IMAGE="drone-sim:jazzy"
NAME="drone-sim"          # container name (single & swarm reuse it)

usage() {
    cat <<'EOF'
sim.sh — one-command launcher for the drone sim. Run from THIS machine's
terminal (not inside Docker). Handles the container + Gazebo GUI wiring.

  ./sim.sh single     one PX4 drone + interactive CLI (takeoff/x/y/z/land)
  ./sim.sh swarm      two PX4 drones + swarm coordinator (leader-follower)
  ./sim.sh trigger    start the swarm mission (run after ./sim.sh swarm)
  ./sim.sh ardupilot  ArduPilot SITL + QGroundControl (native, no Docker)
  ./sim.sh down       tear down any running sim containers
  ./sim.sh logs       tail the sim's full debug log (XRCE/PX4/nodes)
  ./sim.sh shell      open a shell in a running sim container

First run of a Docker mode builds the image (slow, one-time).
EOF
}

# --- host prep: let the container draw Gazebo via XWayland -------------------
prep_gui() {
    xhost +local:docker >/dev/null 2>&1 \
        || echo "    (xhost failed — is Xwayland running? GUI may not show)"
}

# --- make sure the image exists ---------------------------------------------
ensure_image() {
    if ! docker image inspect "$IMAGE" >/dev/null 2>&1; then
        echo "==> Building $IMAGE (first run only, be patient)..."
        docker compose -f "$REPO_DIR/docker/docker-compose.yml" build
    fi
}

# --- common docker run flags (shared by single + swarm) ---------------------
# Detached, privileged, host networking, GUI sockets, repo + PX4 mounted.
run_container() {
    docker rm -f "$NAME" >/dev/null 2>&1 || true
    docker run -d --name "$NAME" \
        --network host --privileged \
        -e DISPLAY="${DISPLAY:-:0}" \
        -e XDG_RUNTIME_DIR="${XDG_RUNTIME_DIR:-/run/user/1000}" \
        -e QT_QPA_PLATFORM=xcb \
        -e LIBGL_ALWAYS_SOFTWARE=1 -e GALLIUM_DRIVER=llvmpipe \
        -e PX4_GZ_SIM_RENDER_ENGINE=ogre \
        -e GZ_SIM_RENDER_ENGINE=ogre \
        -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
        -v "${XDG_RUNTIME_DIR:-/run/user/1000}:/run/user/1000:rw" \
        -v "$REPO_DIR":/workspace/drone-sim \
        -v "$PX4_DIR":/workspace/PX4-Autopilot \
        -w /workspace/drone-sim/docker \
        "$IMAGE" bash -lc 'sleep infinity' >/dev/null
    echo "==> Container '$NAME' up."
}

# --- exec a launcher inside the container -----------------------------------
exec_in() {
    # XRCE-DDS + PX4 are extremely chatty (thousands of ProxyClient debug
    # lines). Send their stdout to a log inside the container so the terminal
    # stays readable; keep our own milestone echoes on the console.
    docker exec "$NAME" bash -lc \
        'source /opt/ros/jazzy/setup.bash && cd /workspace/drone-sim/docker && '"$1"' > /tmp/sim.log 2>&1'
}

case "${1:-}" in
    single)
        prep_gui; ensure_image; run_container
        echo "==> Launching single-drone sim + interactive CLI..."
        echo "    (type: takeoff / x 1 / y 5 / z -2 / land ; Ctrl-C to stop)"
        docker exec -it "$NAME" bash -lc \
            'source /opt/ros/jazzy/setup.bash && cd /workspace/drone-sim/docker && ./start_sim.sh'
        ;;
    swarm)
        prep_gui; ensure_image; run_container
        echo "==> Launching TWO-drone swarm (leader-follower)..."
        echo "    Gazebo window opens shortly."
        echo "    When ready, trigger the mission from a SECOND terminal:"
        echo "      ./sim.sh trigger"
        docker exec "$NAME" bash -lc \
            'source /opt/ros/jazzy/setup.bash && cd /workspace/drone-sim/docker && ./start_sim_multi.sh --swarm'
        ;;
    trigger)
        # Publish the mission-start message to the running swarm coordinator.
        echo "==> Triggering swarm mission..."
        docker exec "$NAME" bash -lc \
            'source /opt/ros/jazzy/setup.bash && \
             ros2 topic pub --once /drone_coordinator/swarm_coordinator/start \
             std_msgs/msg/Empty "{}"'
        ;;
    ardupilot)
        echo "==> Launching ArduPilot SITL (native on host)..."
        "$HOME/drone-sim/ardupilot/run_ardu.sh"
        ;;
    down)
        echo "==> Tearing down sim container(s)..."
        docker rm -f "$NAME" m4e m4c m4d >/dev/null 2>&1 || true
        # Stop any host-side ArduPilot leftovers (bracket trick avoids self-kill).
        pkill -f "[a]rducopter" 2>/dev/null || true
        pkill -f "[m]avproxy" 2>/dev/null || true
        echo "    done."
        ;;
    logs)
        # Tail the sim's full output (XRCE/PX4 debug + node logs).
        docker exec "$NAME" bash -lc 'tail -f /tmp/sim.log'
        ;;
    shell)
        prep_gui
        docker exec -it "$NAME" bash -lc \
            'source /opt/ros/jazzy/setup.bash && \
             source /workspace/drone-sim/ros2_ws/install/setup.bash 2>/dev/null; \
             exec bash'
        ;;
    ""|-h|--help|help)
        usage
        ;;
    *)
        echo "Unknown command: $1"; echo; usage; exit 1
        ;;
esac
