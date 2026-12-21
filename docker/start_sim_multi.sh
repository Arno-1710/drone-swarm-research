#!/usr/bin/env bash
# ---------------------------------------------------------------------------
# Start a TWO-DRONE PX4 simulation in ONE shared Gazebo world (Milestone 3).
#
# Uses PX4's official multi-instance mechanism (see
# Tools/simulation/sitl_multiple_run.sh and docs/sim_gazebo_gz/multi_vehicle):
#   * Instance 0 (no PX4_GZ_STANDALONE) starts the Gazebo world + spawns x500_0
#   * Instance 1 (PX4_GZ_STANDALONE=1, its own PX4_GZ_MODEL_POSE) joins the
#     same world and spawns x500_1
#   * ONE MicroXRCEAgent on udp 8888 bridges BOTH instances (namespaces differ)
#   * Two drone_server nodes, each in its own ROS namespace, each pointed at
#     its PX4 instance's DDS namespace + MAV_SYS_ID
#
# Per-instance resource model (verified in rcS / px4-rc.mavlink):
#   inst 0: MAV_SYS_ID=1, DDS ns=/fmu,            GCS 18570, sim 4560
#   inst 1: MAV_SYS_ID=2, DDS ns=/uav_1/fmu,      GCS 18571, sim 4561
#
# Usage (inside the container):
#   ./start_sim_multi.sh               # 2 drones + servers (Ctrl-C tears down)
#   ./start_sim_multi.sh --no-nodes    # sim + bridge only
#   ./start_sim_multi.sh --swarm       # 2 drones + swarm_coordinator (Milestone 4)
#
# --swarm runs the leader-follower coordinator in the foreground instead of the
# interactive CLI. The leader (drone1) flies a waypoint square; the follower
# (drone2) holds a 2 m spacing offset. The mission does NOT auto-start: trigger
# it from a second shell once both are airborne-ready, OR pass SWARM_AUTOSTART=1.
# ---------------------------------------------------------------------------
set -eo pipefail
# NOT using -u (nounset): ROS 2 setup.bash references unset vars.

PX4_DIR=/workspace/PX4-Autopilot
DRONE_WS=/workspace/drone-sim/ros2_ws
ROS_SETUP=/opt/ros/jazzy/setup.bash
BUILD=$PX4_DIR/build/px4_sitl_default
PX4_BIN=$BUILD/bin/px4

source "$ROS_SETUP"

export PX4_GZ_SIM_RENDER_ENGINE="${PX4_GZ_SIM_RENDER_ENGINE:-ogre2}"
export GZ_SIM_RENDER_ENGINE="${GZ_SIM_RENDER_ENGINE:-ogre2}"

# Sync project custom SDF worlds into PX4's gz/worlds directory
if [[ -d /workspace/drone-sim/worlds && -d "$PX4_DIR/Tools/simulation/gz/worlds" ]]; then
    cp -u /workspace/drone-sim/worlds/*.sdf "$PX4_DIR/Tools/simulation/gz/worlds/" 2>/dev/null || true
fi
# Sync updated airframe & gzsim launch scripts into PX4 build etc (runs as root)
if [[ -d "$BUILD/etc/init.d-posix/airframes" ]]; then
    cp -u "$PX4_DIR/ROMFS/px4fmu_common/init.d-posix/airframes/4022_gz_hex_x" \
        "$BUILD/etc/init.d-posix/airframes/4022_gz_hex_x" 2>/dev/null || true
    cp -u "$PX4_DIR/ROMFS/px4fmu_common/init.d-posix/px4-rc.gzsim" \
        "$BUILD/etc/init.d-posix/px4-rc.gzsim" 2>/dev/null || true
fi

# --- Flags & Research Config --------------------------------------------------
SWARM=0
RESEARCH=0
NO_NODES=0
for arg in "$@"; do
    case "$arg" in
        --swarm)     SWARM=1 ;;
        --research)  RESEARCH=1 ;;
        --no-nodes)  NO_NODES=1 ;;
        *)           ;;
    esac
done

if [[ $RESEARCH -eq 1 ]]; then
    N_UAV="${N_UAV:-3}"
    PX4_GZ_WORLD="${PX4_GZ_WORLD:-walls}"
else
    N_UAV="${N_UAV:-2}"
    PX4_GZ_WORLD="${PX4_GZ_WORLD:-default}"
fi
autostart_for_model() {
    case "$1" in
        gz_x500_lidar_2d) echo 4013 ;;
        gz_hex_x)         echo 4022 ;;
        *)                echo 4001 ;;
    esac
}

# Per-role airframe models:
#   - Default: leader (inst 0) = gz_hex_x (hexacopter), followers (inst >=1) = gz_x500 (quadcopter)
#   - If PX4_SIM_MODEL is explicitly set, it acts as the default for both unless LEADER_MODEL / FOLLOWER_MODEL is set.
if [[ -n "${PX4_SIM_MODEL:-}" ]]; then
    LEADER_MODEL="${LEADER_MODEL:-$PX4_SIM_MODEL}"
    FOLLOWER_MODEL="${FOLLOWER_MODEL:-$PX4_SIM_MODEL}"
else
    LEADER_MODEL="${LEADER_MODEL:-gz_hex_x}"
    FOLLOWER_MODEL="${FOLLOWER_MODEL:-gz_x500}"
fi

# --- Same idempotent patches as start_sim.sh ---------------------------------
# NAV_DLL_ACT: allow arming without a GCS (headless sim).
for AIRFRAME in \
    "$PX4_DIR/ROMFS/px4fmu_common/init.d-posix/airframes/4001_gz_x500" \
    "$PX4_DIR/ROMFS/px4fmu_common/init.d-posix/airframes/4013_gz_x500_lidar_2d" \
    "$PX4_DIR/ROMFS/px4fmu_common/init.d-posix/airframes/4022_gz_hex_x"; do
    if [[ -f "$AIRFRAME" ]] && grep -q 'param set-default NAV_DLL_ACT 2' "$AIRFRAME"; then
        sed -i 's/param set-default NAV_DLL_ACT 2/param set-default NAV_DLL_ACT 0/' "$AIRFRAME"
        echo "==> Patched airframe $(basename "$AIRFRAME"): NAV_DLL_ACT 2 -> 0"
    fi
done
# Ensure XRCE-DDS client uses protocol v2 (matches agent v2.4.3 on ROS 2 Jazzy)
PX4BOARD="$PX4_DIR/boards/px4/sitl/default.px4board"
if [[ -f "$PX4BOARD" ]] && grep -q 'CONFIG_UXRCE_DDS_CLIENT_USE_DDS_V3' "$PX4BOARD"; then
    sed -i '/CONFIG_UXRCE_DDS_CLIENT_USE_DDS_V3/d' "$PX4BOARD"
    echo "==> Removed CONFIG_UXRCE_DDS_CLIENT_USE_DDS_V3 (matches XRCE agent v2.4.3 on ROS 2 Jazzy)"
fi

if [[ ! -x "$PX4_BIN" ]]; then
    echo "ERROR: $PX4_BIN not found. Build first: (cd $PX4_DIR && make px4_sitl gz_x500)"
    exit 1
fi

cleanup() {
    trap - INT TERM
    echo ""
    echo "Shutting down all drones..."
    kill 0 2>/dev/null || true
    wait 2>/dev/null || true
}
trap cleanup INT TERM

# --- Launch N PX4 instances into one world -----------------------------------
# Instance 0 starts the world; instance >=1 joins with PX4_GZ_STANDALONE=1 and
# a unique spawn pose (metres) matching swarm_control.frames.default_spawn_poses_enu.
pose_for_instance() {
    local idx=$1
    local col=$(( (idx / 2) * 2 ))
    local row=$(( (idx % 2) * 2 ))
    echo "${col},${row}"
}

launch_instance() {
    local i=$1
    local wdir="$BUILD/instance_$i"
    mkdir -p "$wdir"
    local pose model autostart
    pose="$(pose_for_instance "$i")"
    if [[ $i -eq 0 ]]; then
        model="$LEADER_MODEL"
    else
        model="$FOLLOWER_MODEL"
    fi
    autostart="${PX4_SYS_AUTOSTART:-$(autostart_for_model "$model")}"

    # Clear cached PX4 EEPROM params if this instance switched airframe models
    # or if the airframe definition file was updated.
    local af_sig="$model"
    local af_file="$BUILD/etc/init.d-posix/airframes/${autostart}_${model}"
    if [[ -f "$af_file" ]]; then
        af_sig="${model}:$(md5sum "$af_file" | awk '{print $1}')"
    fi
    if [[ ! -f "$wdir/.last_model" ]] || [[ "$(cat "$wdir/.last_model" 2>/dev/null)" != "$af_sig" ]]; then
        rm -rf "$wdir/eeprom"
        echo "$af_sig" > "$wdir/.last_model"
    fi

    local -a env=(
        "PX4_SIM_MODEL=$model"
        "PX4_SYS_AUTOSTART=$autostart"
        "PX4_GZ_WORLD=$PX4_GZ_WORLD"
        # CRITICAL: pin gz-transport discovery to loopback.
        "GZ_IP=127.0.0.1"
        "PX4_GZ_MODEL_POSE=${pose}"
    )
    if [[ -n "${HEADLESS:-}" ]]; then
        env+=("HEADLESS=$HEADLESS")
    fi
    # Instance 0 starts the world; the rest attach to it.
    if [[ $i -gt 0 ]]; then
        env+=("PX4_GZ_STANDALONE=1")
    fi

    local role="follower"
    [[ $i -eq 0 ]] && role="leader"
    echo "==> PX4 instance $i [$role] (model=$model, autostart=$autostart, world=$PX4_GZ_WORLD, pose ${pose}, MAV_SYS_ID $((i+1)))"
    ( cd "$wdir" && env "${env[@]}" "$PX4_BIN" -i "$i" -d "$BUILD/etc" \
        >"$wdir/out.log" 2>"$wdir/err.log" ) &
}

echo "==> [1/4] Launching $N_UAV PX4 instances into Gazebo world '$PX4_GZ_WORLD' (render=${PX4_GZ_SIM_RENDER_ENGINE})..."
launch_instance 0
# Wait dynamically until Gazebo world is actually advertising /scene/info
# (fast local worlds ready in ~3-5s; first-time Fuel downloads handled gracefully).
echo "    Waiting for Gazebo world '$PX4_GZ_WORLD' to initialize..."
GZ_WAIT=0
while (( GZ_WAIT < 90 )); do
    if GZ_IP=127.0.0.1 gz service -i --service "/world/${PX4_GZ_WORLD}/scene/info" 2>/dev/null | grep -q "Service providers"; then
        echo "    Gazebo world '$PX4_GZ_WORLD' ready (${GZ_WAIT}s)."
        break
    fi
    sleep 1
    GZ_WAIT=$((GZ_WAIT + 1))
done
# Give instance 0 a brief moment to spawn the leader model before attaching followers.
sleep 3
for (( i=1; i<N_UAV; i++ )); do
    launch_instance "$i"
    sleep 2
done

# Point Gazebo GUI camera back to the leader drone (spawning followers steals /gui/track).
if [[ "${HEADLESS:-0}" != "1" ]]; then
    LEADER_GZ_NAME="${LEADER_MODEL#gz_}_0"
    (
        sleep 3
        GZ_IP=127.0.0.1 gz topic -t /gui/track -m gz.msgs.CameraTrack \
            -p "track_mode: FOLLOW, follow_target: {name: \"${LEADER_GZ_NAME}\"}, follow_offset: {x: 0.0, y: -3.5, z: 1.8}, follow_pgain: 1.0" >/dev/null 2>&1 || true
    ) &
fi

echo "==> [2/4] Starting ONE Micro XRCE-DDS Agent (udp 8888) for both drones..."
sleep 3
if command -v MicroXRCEAgent >/dev/null 2>&1; then
    MicroXRCEAgent udp4 -p 8888 >> /tmp/sim.log 2>&1 &
elif command -v micro-xrce-dds-agent >/dev/null 2>&1; then
    micro-xrce-dds-agent udp4 -p 8888 >> /tmp/sim.log 2>&1 &
else
    echo "    ERROR: XRCE agent binary not found"; exit 1
fi

# --- ROS 2 nodes --------------------------------------------------------------
if [[ $NO_NODES -eq 0 ]]; then
    echo "==> [3/4] Building ROS 2 workspace..."
    (cd "$DRONE_WS" && colcon build) || echo "    (colcon build failed)"
    # shellcheck disable=SC1091
    source "$DRONE_WS/install/setup.bash"
    sleep 2

    if [[ $RESEARCH -eq 1 ]]; then
        WORLD_SDF="$PX4_DIR/Tools/simulation/gz/worlds/${PX4_GZ_WORLD}.sdf"
        echo "==> [4/4] Launching swarm_control ($N_UAV UAVs, map='$WORLD_SDF')..."
        ros2 launch swarm_control swarm.launch.py \
            "n_uav:=$N_UAV" "sdf_world:=$WORLD_SDF" \
            "enable_policy:=${ENABLE_POLICY:-false}" \
            "policy_type:=${POLICY_TYPE:-mappo}" \
            "policy_auto_start:=${POLICY_AUTO_START:-false}" || true
        wait 2>/dev/null || true
        cleanup
        exit 0
    fi

    # Drone 1 -> PX4 instance 0 (DDS ns /fmu,            MAV_SYS_ID 1)
    ros2 run drone_control drone_server --ros-args -r __ns:=/drone1 \
        -p drone_id:=1 -p target_system:=1 -p spawn_pose_enu:="[0.0, 0.0, 0.0]" >> /tmp/sim.log 2>&1 &
    # Drone 2 -> PX4 instance 1 (DDS ns /uav_1/fmu,      MAV_SYS_ID 2)
    ros2 run drone_control drone_server --ros-args -r __ns:=/drone2 \
        -p namespace:=uav_1 -p drone_id:=2 -p target_system:=2 -p spawn_pose_enu:="[0.0, 2.0, 0.0]" >> /tmp/sim.log 2>&1 &

    # Wait for BOTH servers' takeoff services to advertise.
    until ros2 service list 2>/dev/null | grep -q '/drone1/drone_control_server/takeoff' \
       && ros2 service list 2>/dev/null | grep -q '/drone2/drone_control_server/takeoff'; do
        sleep 0.5
    done
    echo "    Both drone_servers up:"
    echo "      drone1 -> /drone1/drone_control_server/*  (PX4 inst 0)"
    echo "      drone2 -> /drone2/drone_control_server/*  (PX4 inst 1)"

    if [[ $SWARM -eq 1 ]]; then
        echo ""
        echo "==> [4/4] Swarm coordinator (leader-follower, Milestone 4):"
        echo "      leader=drone1 flies waypoints; follower=drone2 holds spacing 2m"
        echo "    Trigger the mission from ANOTHER shell:"
        echo "      ros2 topic pub --once /drone_coordinator/swarm_coordinator/start \\"
        echo "        std_msgs/msg/Empty '{}'"
        echo "    Ctrl-C to tear everything down."
        echo ""
        # Spawn in the background so autostart (optional) can publish a trigger
        # after the node has come up; then wait in the foreground.
        if [[ "${SWARM_AUTOSTART:-0}" == "1" ]]; then
            ros2 run drone_control swarm_coordinator --ros-args \
                -r __ns:=/drone_coordinator -p auto_start:=true &
        else
            ros2 run drone_control swarm_coordinator --ros-args \
                -r __ns:=/drone_coordinator &
        fi
        wait
    else
        echo ""
        echo "==> [4/4] Interactive CLI. Pick a drone by passing its namespace:"
        echo "      ros2 run drone_control command_node drone1"
        echo "      ros2 run drone_control command_node drone2"
        echo "    Ctrl-C to tear everything down."
        echo ""
        # Foreground CLI targeting drone1 by default; Ctrl-C stops the stack.
        ros2 run drone_control command_node drone1
    fi
else
    echo "==> [3/4] Skipping nodes (--no-nodes)."
    wait
fi
