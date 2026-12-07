#!/usr/bin/env bash
# ---------------------------------------------------------------------------
# desktop_launcher.sh — One-click GUI launcher helpers for /home/os/Desktop.
# ---------------------------------------------------------------------------
set -euo pipefail

REPO_DIR="/home/os/drone-sim"
RESULTS_DIR="$REPO_DIR/results"
mkdir -p "$RESULTS_DIR"

launch_gazebo() {
    local mode world n_uav
    mode=$(zenity --list --radiolist \
        --title="Gazebo Drone Simulation" \
        --text="Choose simulation mode (Leader = Hexacopter X, Followers = Quadcopter x500):" \
        --width=520 --height=260 \
        --column="Pick" --column="Mode" --column="Description" \
        TRUE  "research" "Multi-UAV Research Stack (N UAVs + /map + Network Monitor)" \
        FALSE "swarm"    "2-UAV Leader-Follower Swarm (Hex Leader + Quad Follower)" \
        FALSE "single"   "Single PX4 Drone + Interactive CLI" \
        FALSE "ardupilot" "ArduPilot SITL (Native Host)" 2>/dev/null) || exit 0

    if [[ "$mode" == "ardupilot" ]]; then
        exec ptyxis --new-window -d "$REPO_DIR" -- bash -lc "./sim.sh ardupilot; exec bash"
    fi

    world=$(zenity --list \
        --title="Select Gazebo World (Project Research Maps + Built-In Worlds)" \
        --text="Pick a Gazebo Harmonic world/environment (Hardware GPU + Ogre2):" \
        --width=600 --height=560 \
        --column="World" --column="Environment" \
        "urban_blocks"         "[PROJECT] Urban city blocks & street canyons (NLOS RF shadowing)" \
        "comm_relay_canyon"    "[PROJECT] Dual-chamber RF canyon (multi-hop relay benchmark)" \
        "disaster_sar"         "[PROJECT] Collapsed ruins & debris (search-and-rescue)" \
        "warehouse_corridors"  "[PROJECT] Enclosed warehouse aisles (tight corridors)" \
        "open_field_obstacles" "[PROJECT] 40x40m open field with scattered towers (baseline)" \
        "walls"                "Walled obstacle course (indoor/urban exploration)" \
        "baylands"             "Large outdoor park terrain (long-range comm testing)" \
        "forest"               "Dense tree canopy (cluttered outdoor exploration)" \
        "default"              "Open flat ground (baseline)" \
        "ridge"                "Hilly ridge terrain (elevation / line-of-sight)" \
        "windy"                "Open terrain with wind disturbance" \
        "lawn"                 "Grassy outdoor field" \
        "kthspacelab"          "Indoor space lab arena" \
        "aruco"                "ArUco marker landing pad" \
        "moving_platform"      "Dynamic moving landing platform" \
        "rover"                "Ground rover environment" \
        "kth_marinarium"       "Aquatic / basin environment" \
        "underwater"           "Underwater environment" \
        "frictionless"         "Frictionless surface testbed" 2>/dev/null) || exit 0

    if [[ "$mode" == "research" ]]; then
        n_uav=$(zenity --scale \
            --title="Number of UAVs" \
            --text="Select total UAVs (1 Hexacopter Leader + N-1 Quadcopter Followers):" \
            --min-value=2 --max-value=6 --value=3 --step=1 2>/dev/null) || exit 0
        exec ptyxis --new-window -d "$REPO_DIR" -- bash -lc "./sim.sh research '$world' '$n_uav'; exec bash"
    else
        exec ptyxis --new-window -d "$REPO_DIR" -- bash -lc "./sim.sh '$mode' '$world'; exec bash"
    fi
}

launch_control() {
    while true; do
        local action
        action=$(zenity --list \
            --title="Swarm Flight Deck" \
            --text="Send a command to the running Gazebo simulation:" \
            --width=480 --height=420 \
            --column="Action" --column="Description" \
            "status"  "Show live UAV positions, coverage % & network state" \
            "takeoff" "Arm & Takeoff all UAVs (2.0 m)" \
            "goto"    "Fly a specific UAV to a NED waypoint" \
            "hold"    "Hold position (all UAVs)" \
            "rtl"     "Return all UAVs to local home" \
            "land"    "Land all UAVs" \
            "trigger" "Trigger 2-drone leader-follower swarm mission" \
            "logs"    "Open live simulation logs" \
            "shell"   "Open ROS 2 shell inside container" \
            "down"    "Stop & tear down simulation" 2>/dev/null) || exit 0

        case "$action" in
            status)
                local out
                out=$("$REPO_DIR/sim.sh" status 2>&1 || true)
                zenity --info --title="Swarm Status" --width=540 --text="$out" 2>/dev/null || true
                ;;
            takeoff)
                "$REPO_DIR/sim.sh" takeoff 2.0 2>&1 | zenity --text-info --title="Takeoff" --width=420 --height=180 --auto-scroll 2>/dev/null || true
                ;;
            goto)
                local vals
                vals=$(zenity --forms --title="GoTo Waypoint (world_ned)" \
                    --text="Enter target UAV ID and North/East/Down (m, Down is negative for altitude):" \
                    --add-entry="UAV ID (1, 2, 3...)" \
                    --add-entry="North (m)" \
                    --add-entry="East (m)" \
                    --add-entry="Down (m, e.g. -2)" 2>/dev/null) || continue
                IFS='|' read -r uid n e d <<< "$vals"
                if [[ -n "$uid" && -n "$n" && -n "$e" && -n "$d" ]]; then
                    "$REPO_DIR/sim.sh" goto "$uid" "$n" "$e" "$d" world_ned 2>&1 \
                        | zenity --text-info --title="GoTo" --width=420 --height=180 --auto-scroll 2>/dev/null || true
                fi
                ;;
            hold|rtl|land|trigger|down)
                "$REPO_DIR/sim.sh" "$action" 2>&1 \
                    | zenity --text-info --title="Swarm: $action" --width=420 --height=180 --auto-scroll 2>/dev/null || true
                ;;
            logs)
                ptyxis --new-window -d "$REPO_DIR" -- bash -lc "./sim.sh logs; exec bash" &
                ;;
            shell)
                ptyxis --new-window -d "$REPO_DIR" -- bash -lc "./sim.sh shell; exec bash" &
                ;;
        esac
    done
}

launch_results() {
    local action
    action=$(zenity --list \
        --title="MARL Results & Benchmarks" \
        --text="Choose an action:" \
        --width=540 --height=290 \
        --column="Action" --column="Description" \
        "benchmark" "Run MARL unit tests + 5-world benchmark (Baselines + MAPPO)" \
        "train"     "Train Naive vs. Comm-Aware CTDE MAPPO & generate plots" \
        "folder"    "Open results/ folder (saved CSVs, plots & checkpoints)" \
        "handoff"   "View project progress & benchmark log (HANDOFF.md)" 2>/dev/null) || exit 0

    local py="python3"
    if [[ -x "$REPO_DIR/.venv/bin/python" ]]; then
        py="$REPO_DIR/.venv/bin/python"
    fi

    case "$action" in
        benchmark)
            exec ptyxis --new-window -d "$REPO_DIR" -- bash -lc "
                echo '=== [1/2] Running MARL Unit Tests ==='
                PYTHONPATH=. '$py' -m pytest -v tests/test_marl_env.py tests/test_mappo.py
                echo ''
                echo '=== [2/2] Running 5-World MARL Benchmark ==='
                '$py' scripts/run_benchmark.py
                echo ''
                read -rp 'Press Enter to close...' _
            "
            ;;
        train)
            exec ptyxis --new-window -d "$REPO_DIR" -- bash -lc "
                echo '=== Training Naive vs. Comm-Aware CTDE MAPPO across 5 Research Worlds ==='
                '$py' scripts/train_mappo.py --mode both --updates 80
                echo ''
                read -rp 'Press Enter to close...' _
            "
            ;;
        folder)
            exec xdg-open "$RESULTS_DIR"
            ;;
        handoff)
            exec ptyxis --new-window -d "$REPO_DIR" -- bash -lc "less +G .ai-collab/HANDOFF.md"
            ;;
    esac
}

case "${1:-}" in
    gazebo)  launch_gazebo ;;
    control) launch_control ;;
    results) launch_results ;;
    stop)
        "$REPO_DIR/sim.sh" down
        notify-send "Drone Sim" "All Gazebo / PX4 / ArduPilot simulations stopped." 2>/dev/null || true
        ;;
    *)
        echo "Usage: $0 {gazebo|control|results|stop}" >&2
        exit 1
        ;;
esac
