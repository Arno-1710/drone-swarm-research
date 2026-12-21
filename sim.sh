#!/usr/bin/env bash
# ---------------------------------------------------------------------------
# sim.sh — one-command launcher & controller for the drone sim.
# Run from THIS machine's terminal (not inside Docker).
# ---------------------------------------------------------------------------
set -euo pipefail

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PX4_DIR="${PX4_DIR:-$HOME/PX4-Autopilot}"
WORLDS_DIR="$PX4_DIR/Tools/simulation/gz/worlds"
CUSTOM_WORLDS_DIR="$REPO_DIR/worlds"
GZ_FUEL_DIR="${GZ_FUEL_DIR:-$HOME/.gz/fuel}"
IMAGE="drone-sim:jazzy"
NAME="drone-sim"

usage() {
    cat <<'EOF'
sim.sh — one-command launcher & controller for the drone sim.

Launch modes (pass any built-in world name, see './sim.sh worlds'):
  ./sim.sh worlds                       list all built-in Gazebo backgrounds/worlds
  ./sim.sh single [world]               1 PX4 drone + interactive CLI (default: default)
  ./sim.sh swarm  [world]               2 PX4 drones + leader-follower (default: default)
  ./sim.sh research [world] [n_uav]     N-UAV research stack + /map + network monitor
                                        (default: walls, 3 UAVs)
  ./sim.sh ardupilot                    ArduPilot SITL + QGroundControl (native)

Swarm control commands (while './sim.sh research' is running):
  ./sim.sh takeoff [alt_m] [drone_id]   arm & takeoff (default: 2.0m, 0=all UAVs)
  ./sim.sh goto <id> <n> <e> <d> [frm]  fly UAV <id> to NED (default frame: world_ned)
  ./sim.sh hold [drone_id]              hold position (default: 0=all UAVs)
  ./sim.sh rtl  [alt_m] [drone_id]      return to local home (default: 2.0m, 0=all)
  ./sim.sh land [drone_id]              land (default: 0=all UAVs)
  ./sim.sh status                       live snapshot of UAVs, coverage & network
  ./sim.sh trigger                      start the 2-drone './sim.sh swarm' mission

Utilities:
  ./sim.sh down                         tear down running sim container(s)
  ./sim.sh logs                         tail the sim's full debug log
  ./sim.sh shell                        open a ROS 2 shell inside the running container

Environment overrides:
  HEADLESS=1            run Gazebo without GUI window (faster, CI/testing)
  SW_RENDER=1           force CPU software rendering (llvmpipe + ogre) if GPU fails
  N_UAV=3               number of UAVs for research mode
  PX4_GZ_WORLD=urban_blocks  Gazebo world/background (see './sim.sh worlds')
  LEADER_MODEL=gz_hex_x leader airframe (inst 0; default: gz_hex_x)
  FOLLOWER_MODEL=gz_x500 follower airframe (inst >=1; default: gz_x500)
  PX4_SIM_MODEL=...     override all UAVs to one model (gz_x500, gz_x500_lidar_2d, gz_hex_x)
EOF
}

# --- sync project custom SDF worlds into PX4's gz/worlds directory -----------
sync_custom_worlds() {
    if [[ -d "$CUSTOM_WORLDS_DIR" && -d "$WORLDS_DIR" ]]; then
        cp -u "$CUSTOM_WORLDS_DIR"/*.sdf "$WORLDS_DIR"/ 2>/dev/null || true
    fi
}

# --- world discovery & validation -------------------------------------------
list_worlds() {
    sync_custom_worlds
    if [[ ! -d "$WORLDS_DIR" ]]; then
        echo "ERROR: PX4 worlds directory not found: $WORLDS_DIR" >&2
        exit 1
    fi
    echo "Gazebo worlds ($WORLDS_DIR + $CUSTOM_WORLDS_DIR):"
    local w desc
    while IFS= read -r w; do
        case "$w" in
            urban_blocks)        desc="[PROJECT] city blocks & street canyons (NLOS RF shadowing)" ;;
            disaster_sar)        desc="[PROJECT] collapsed ruins & debris (search-and-rescue)" ;;
            warehouse_corridors) desc="[PROJECT] enclosed warehouse aisles (tight corridors & relay)" ;;
            comm_relay_canyon)   desc="[PROJECT] dual-chamber RF canyon (multi-hop relay benchmark)" ;;
            open_field_obstacles) desc="[PROJECT] 40x40m field with scattered towers (baseline)" ;;
            default)             desc="open flat ground (baseline)" ;;
            walls)               desc="walled obstacle course (indoor/urban exploration)" ;;
            forest)              desc="dense tree canopy (cluttered outdoor exploration)" ;;
            baylands)            desc="large outdoor park terrain (long-range / comm testing)" ;;
            lawn)                desc="grassy outdoor field" ;;
            windy)               desc="open terrain with wind disturbance" ;;
            ridge)               desc="hilly ridge terrain (elevation / line-of-sight)" ;;
            aruco)               desc="ArUco marker landing pad" ;;
            moving_platform)     desc="dynamic moving landing platform" ;;
            rover)               desc="ground rover environment" ;;
            kthspacelab)         desc="indoor space lab arena" ;;
            kth_marinarium)      desc="aquatic / basin environment" ;;
            underwater)          desc="underwater environment" ;;
            frictionless)        desc="frictionless surface testbed" ;;
            *)                   desc="Gazebo world" ;;
        esac
        printf "  %-22s %s\n" "$w" "$desc"
    done < <(ls -1 "$WORLDS_DIR"/*.sdf 2>/dev/null | xargs -n1 basename | sed 's/\.sdf$//' | sort)
    echo ""
    echo "Examples:"
    echo "  ./sim.sh research urban_blocks 3       # 3 UAVs in urban RF shadowing map"
    echo "  ./sim.sh research comm_relay_canyon 3  # 3 UAVs in dual-chamber relay map"
    echo "  ./sim.sh research baylands 3           # 3 UAVs in baylands (cached Fuel)"
    echo "  HEADLESS=1 ./sim.sh research walls     # 3 UAVs in walls (headless)"
}

validate_world() {
    sync_custom_worlds
    local world="$1"
    if [[ ! -f "$WORLDS_DIR/${world}.sdf" ]]; then
        echo "ERROR: Unknown Gazebo world '$world'." >&2
        echo "" >&2
        list_worlds >&2
        exit 1
    fi
}

# --- host prep: let the container draw Gazebo via XWayland -------------------
prep_gui() {
    if [[ "${HEADLESS:-0}" == "1" ]]; then
        return 0
    fi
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

# --- common docker run flags ------------------------------------------------
run_container() {
    docker rm -f "$NAME" >/dev/null 2>&1 || true
    mkdir -p "$GZ_FUEL_DIR"
    local -a gpu_flags=()
    if [[ "${SW_RENDER:-0}" == "1" ]] || [[ ! -d /dev/dri ]]; then
        gpu_flags+=(
            -e LIBGL_ALWAYS_SOFTWARE=1
            -e GALLIUM_DRIVER=llvmpipe
            -e PX4_GZ_SIM_RENDER_ENGINE="${PX4_GZ_SIM_RENDER_ENGINE:-ogre}"
            -e GZ_SIM_RENDER_ENGINE="${GZ_SIM_RENDER_ENGINE:-ogre}"
        )
        echo "==> Graphics: software rendering (llvmpipe + ogre)"
    else
        gpu_flags+=(
            --device /dev/dri:/dev/dri
            -e PX4_GZ_SIM_RENDER_ENGINE="${PX4_GZ_SIM_RENDER_ENGINE:-ogre2}"
            -e GZ_SIM_RENDER_ENGINE="${GZ_SIM_RENDER_ENGINE:-ogre2}"
        )
        echo "==> Graphics: hardware GPU acceleration (/dev/dri + ${PX4_GZ_SIM_RENDER_ENGINE:-ogre2})"
    fi

    docker run -d --name "$NAME" \
        --network host --privileged \
        "${gpu_flags[@]}" \
        -e DISPLAY="${DISPLAY:-:0}" \
        -e XDG_RUNTIME_DIR=/tmp/runtime-root \
        -e QT_QPA_PLATFORM=xcb \
        -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
        -v "$GZ_FUEL_DIR:/root/.gz/fuel:rw" \
        -v "$REPO_DIR":/workspace/drone-sim \
        -v "$PX4_DIR":/workspace/PX4-Autopilot \
        -w /workspace/drone-sim/docker \
        "$IMAGE" bash -lc 'mkdir -p /tmp/runtime-root && chmod 700 /tmp/runtime-root && exec sleep infinity' >/dev/null
    echo "==> Container '$NAME' up (Fuel cache: $GZ_FUEL_DIR)."
}

# --- helper: ensure container is running ------------------------------------
require_running() {
    if ! docker ps --format '{{.Names}}' | grep -qx "$NAME"; then
        echo "ERROR: Container '$NAME' is not running. Start it first with './sim.sh research'." >&2
        exit 1
    fi
}

# --- helper: publish JSON command to /swarm_manager/command -----------------
pub_swarm_cmd() {
    local json_payload="$1"
    require_running
    docker exec "$NAME" bash -lc "
        source /opt/ros/jazzy/setup.bash
        source /workspace/drone-sim/ros2_ws/install/setup.bash 2>/dev/null || true
        ros2 topic pub --once /swarm_manager/command std_msgs/msg/String '{data: \"$json_payload\"}' >/dev/null
    "
}

case "${1:-}" in
    worlds)
        list_worlds
        ;;
    single)
        WORLD="${2:-${PX4_GZ_WORLD:-default}}"
        MODEL_VAL="${PX4_SIM_MODEL:-gz_x500}"
        validate_world "$WORLD"
        prep_gui; ensure_image; run_container
        echo "==> Launching single-drone sim (model=$MODEL_VAL, world=$WORLD, headless=${HEADLESS:-0})..."
        echo "    (type: takeoff / x 1 / y 5 / z -2 / land ; Ctrl-C to stop)"
        docker exec -it "$NAME" bash -lc \
            "source /opt/ros/jazzy/setup.bash && cd /workspace/drone-sim/docker && PX4_SIM_MODEL='$MODEL_VAL' PX4_GZ_WORLD='$WORLD' HEADLESS='${HEADLESS:-}' ./start_sim.sh"
        ;;
    swarm)
        WORLD="${2:-${PX4_GZ_WORLD:-default}}"
        LEADER_VAL="${LEADER_MODEL:-${PX4_SIM_MODEL:-gz_hex_x}}"
        FOLLOWER_VAL="${FOLLOWER_MODEL:-${PX4_SIM_MODEL:-gz_x500}}"
        validate_world "$WORLD"
        prep_gui; ensure_image; run_container
        echo "==> Launching TWO-drone swarm (world=$WORLD, leader=$LEADER_VAL, follower=$FOLLOWER_VAL, headless=${HEADLESS:-0})..."
        echo "    When ready, trigger the mission from a SECOND terminal: ./sim.sh trigger"
        docker exec "$NAME" bash -lc \
            "source /opt/ros/jazzy/setup.bash && cd /workspace/drone-sim/docker && PX4_GZ_WORLD='$WORLD' LEADER_MODEL='$LEADER_VAL' FOLLOWER_MODEL='$FOLLOWER_VAL' HEADLESS='${HEADLESS:-}' ./start_sim_multi.sh --swarm"
        ;;
    research)
        WORLD="${2:-${PX4_GZ_WORLD:-walls}}"
        N_UAV_VAL="${3:-${N_UAV:-3}}"
        LEADER_VAL="${LEADER_MODEL:-${PX4_SIM_MODEL:-gz_hex_x}}"
        FOLLOWER_VAL="${FOLLOWER_MODEL:-${PX4_SIM_MODEL:-gz_x500}}"
        validate_world "$WORLD"
        prep_gui; ensure_image; run_container
        echo "==> Launching Multi-UAV Research Stack (N_UAV=$N_UAV_VAL, world=$WORLD, leader=$LEADER_VAL, followers=$FOLLOWER_VAL, headless=${HEADLESS:-0})..."
        echo "    Control from another terminal: ./sim.sh takeoff | status | goto | rtl | land"
        docker exec "$NAME" bash -lc \
            "source /opt/ros/jazzy/setup.bash && cd /workspace/drone-sim/docker && HEADLESS='${HEADLESS:-}' N_UAV='$N_UAV_VAL' PX4_GZ_WORLD='$WORLD' LEADER_MODEL='$LEADER_VAL' FOLLOWER_MODEL='$FOLLOWER_VAL' ENABLE_POLICY='${ENABLE_POLICY:-false}' POLICY_TYPE='${POLICY_TYPE:-mappo}' POLICY_AUTO_START='${POLICY_AUTO_START:-false}' ./start_sim_multi.sh --research"
        ;;
    takeoff)
        ALT="${2:-2.0}"
        DID="${3:-0}"
        echo "==> Takeoff (drone_id=$DID, altitude=${ALT}m)..."
        pub_swarm_cmd "{\\\"action\\\":\\\"takeoff\\\",\\\"drone_id\\\":$DID,\\\"altitude_m\\\":$ALT}"
        ;;
    land)
        DID="${2:-0}"
        echo "==> Land (drone_id=$DID)..."
        pub_swarm_cmd "{\\\"action\\\":\\\"land\\\",\\\"drone_id\\\":$DID}"
        ;;
    hold)
        DID="${2:-0}"
        echo "==> Hold (drone_id=$DID)..."
        pub_swarm_cmd "{\\\"action\\\":\\\"hold\\\",\\\"drone_id\\\":$DID}"
        ;;
    rtl)
        ALT="${2:-2.0}"
        DID="${3:-0}"
        echo "==> Return Home (drone_id=$DID, altitude=${ALT}m)..."
        pub_swarm_cmd "{\\\"action\\\":\\\"rtl\\\",\\\"drone_id\\\":$DID,\\\"altitude_m\\\":$ALT}"
        ;;
    goto)
        if [[ $# -lt 5 ]]; then
            echo "Usage: ./sim.sh goto <drone_id> <north> <east> <down> [frame_id=world_ned]" >&2
            exit 1
        fi
        DID="$2"; N="$3"; E="$4"; D="$5"; FRM="${6:-world_ned}"
        echo "==> GoTo (drone_id=$DID, target=[$N, $E, $D], frame=$FRM)..."
        pub_swarm_cmd "{\\\"action\\\":\\\"goto\\\",\\\"drone_id\\\":$DID,\\\"target_ned\\\":[$N,$E,$D],\\\"frame_id\\\":\\\"$FRM\\\"}"
        ;;
    status)
        require_running
        docker exec "$NAME" bash -lc '
            source /opt/ros/jazzy/setup.bash
            source /workspace/drone-sim/ros2_ws/install/setup.bash 2>/dev/null || true
            python3 - << "PYEOF"
import json, time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32, String
from drone_control_interfaces.msg import DroneState

QOS = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                 reliability=ReliabilityPolicy.BEST_EFFORT,
                 durability=DurabilityPolicy.VOLATILE)

class StatusReader(Node):
    def __init__(self):
        super().__init__("sim_status_reader")
        self.pos, self.st, self.net, self.cov = {}, {}, None, None
        for i in range(1, 10):
            self.create_subscription(Odometry, f"/uav_{i}/position", self._mp(i), QOS)
            self.create_subscription(DroneState, f"/uav_{i}/status", self._ms(i), QOS)
        self.create_subscription(String, "/swarm/network_state", self._on_net, 10)
        self.create_subscription(Float32, "/swarm/coverage", self._on_cov, 10)
    def _mp(self, i):
        return lambda m: self.pos.__setitem__(i, (m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z))
    def _ms(self, i):
        return lambda m: self.st.__setitem__(i, m)
    def _on_net(self, m):
        self.net = json.loads(m.data)
    def _on_cov(self, m):
        self.cov = float(m.data)

rclpy.init()
n = StatusReader()
t0 = time.monotonic()
while time.monotonic() - t0 < 2.5:
    rclpy.spin_once(n, timeout_sec=0.1)
ids = sorted(set(n.pos) | set(n.st))
if not ids:
    print("No UAV telemetry received yet (is ./sim.sh research finished booting?).")
else:
    print(f"Active UAVs ({len(ids)}):")
    for i in ids:
        p = n.pos.get(i)
        s = n.st.get(i)
        pstr = f"({p[0]:6.2f}, {p[1]:6.2f}, {p[2]:6.2f})" if p else "(n/a)"
        sstr = f"armed={s.armed} offboard={s.offboard} batt={s.battery_pct:.0f}%" if s else "status=n/a"
        print(f"  uav_{i}: world_ned={pstr} | {sstr}")
if n.cov is not None:
    print(f"Coverage: {n.cov:.2f}%")
if n.net is not None:
    fc = n.net.get("fully_connected")
    gcs = n.net.get("gcs_reachable")
    print(f"Network:  fully_connected={fc} gcs_reachable={gcs}")
n.destroy_node()
rclpy.shutdown()
PYEOF
        '
        ;;
    trigger)
        require_running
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
        pkill -f "[a]rducopter" 2>/dev/null || true
        pkill -f "[m]avproxy" 2>/dev/null || true
        echo "    done."
        ;;
    logs)
        require_running
        docker exec "$NAME" bash -lc 'tail -f /tmp/sim.log'
        ;;
    shell)
        require_running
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
