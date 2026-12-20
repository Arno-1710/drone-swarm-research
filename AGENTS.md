# Project Rules — WTA-LAB (`drone-swarm-research`)

These rules apply automatically in both **OpenCode** and **Antigravity** whenever working inside this repository (on Ubuntu or Windows).

## 1. Read Context First

- Read `PORTABLE_CONTEXT.md` and `docs/guides/PX4_Gazebo_HexX_Step1-3_Results.md` before changing simulation code, airframes, or ROS 2 nodes.

## 2. Source-Only Git Policy (Uncompiled Only)

- **Commit only source and configuration files:**
  - `ros2_ws/src/` (`swarm_control`, `drone_control`, `drone_control_interfaces` — Python/C++ source, `.msg`/`.srv`, `package.xml`, `CMakeLists.txt`, `setup.py`, `launch/`).
  - `simulation/` (`sim.sh`, `setup.sh`, `docker/`, `fleet.conf`, `visualizer.html`, and only custom/modified PX4 airframes/models such as `4022_gz_hex_x`, `4001_gz_x500`, `hex_x/`).
  - `docs/`, `PORTABLE_CONTEXT.md`, `README.md`, `AGENTS.md`, `opencode.json`.
- **Never commit compiled outputs, logs, or full upstream dependencies:**
  - Keep `build/`, `install/`, `log/`, `runs/`, `logs/`, `*.ulg`, `*.bag`, `*.db3`, `*.AppImage`, `PX4-Autopilot/`, and `ros2_ws/src/px4_msgs/` out of Git (enforced in `.gitignore`).
  - Record any new external dependency, version, or commit SHA in `README.md` under **Prerequisites & External Dependencies**.

## 3. Portability & Code Conventions

- Use **LF** line endings (`.gitattributes`), forward slashes, relative paths, and `$HOME` instead of hardcoded `/home/os` or `E:\` paths in scripts and configs.
- Use `python3` in scripts and start bash scripts with `#!/usr/bin/env bash`.
- Verify version-specific PX4/Gazebo/ROS 2 enums, topic names, and ports against the live build; never guess or fabricate values.

## 4. Simulation & PX4 Engineering Constraints

- **ROS 2 QoS:** PX4 `/fmu/out/*` topics publish with `BEST_EFFORT` reliability; subscribers must match `BEST_EFFORT`.
- **MAVLink Takeoff:** `MAV_CMD_NAV_TAKEOFF` uses `param7 = NaN` (uses `MIS_TAKEOFF_ALT`), `target_component = 1`, and arm-first ordering.
- **GPS-Denied Path Memory:** PX4 Return mode requires a valid position estimate. Treat path memory as a custom autonomy layer and measure/report EKF2 dead-reckoning drift honestly without overclaiming accuracy.
- **No silent resets:** Never discard uncommitted work in `/home/os/drone-sim` or `/home/os/PX4-Autopilot`.

## 5. Safety

- All failure injection (GNSS denial, C2 link drop, video cut) is **simulation-only**. Never suggest, script, or perform GNSS/RF interference on real aircraft or radio spectrum without authorization.
