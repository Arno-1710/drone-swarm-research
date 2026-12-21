# Multi-UAV Cooperative Exploration Research — Shared Agent Guide

This workspace (`/home/os/drone-sim`) is shared by **Antigravity (`agy`)** and **OpenCode (`opencode`)**. Both agents read this file and collaborate on the same codebase.

## Research Objective
- **Title:** *Communication-Aware Cooperative Exploration in Multi-UAV Swarms Using Reinforcement Learning*
- **Constraint:** Simulation-only (no physical UAV hardware). Validate algorithms in fast headless RL environments (`marl_env/`) and transfer/evaluate in **ROS 2 Jazzy + PX4 SITL + Gazebo Harmonic** (and optional ArduPilot SITL + QGroundControl).

## 1. Source-Only Git Policy (Uncompiled Only)
- **Commit only uncompiled source, configs, worlds, scripts, and docs:**
  - `ros2_ws/src/` (`drone_control`, `drone_control_interfaces`, `swarm_control` — Python/C++ source, `.msg`/`.srv`, `package.xml`, `CMakeLists.txt`, `setup.py`, `launch/`).
  - `marl_env/`, `scripts/`, `tests/`, `worlds/`, `docker/`, `ardupilot/`, `sim.sh`, `setup.sh`, `pyproject.toml`, `visualizer.html`.
  - `docs/`, `DEPENDENCIES.md`, `PORTABLE_CONTEXT.md`, `README.md`, `AGENTS.md`, `opencode.json`.
- **Never commit compiled outputs, logs, checkpoints, or full upstream dependencies:**
  - Keep `build/`, `install/`, `log/`, `.venv/`, `__pycache__/`, `.pytest_cache/`, `runs/`, `logs/`, `*.ulg`, `*.bag`, `*.db3`, `*.AppImage`, `*.pt`, `results/checkpoints/`, `PX4-Autopilot/`, and `ros2_ws/src/px4_msgs/` out of Git (enforced in `.gitignore`).
  - Record any new external dependency, version, or commit SHA in [`DEPENDENCIES.md`](DEPENDENCIES.md) and [`README.md`](README.md).

## 2. Repository & Runtime Map
- Launcher: `./sim.sh` (`single`, `swarm`, `research`, `trigger`, `ardupilot`, `down`, `logs`, `shell`) using Docker image `drone-sim:jazzy` and `~/PX4-Autopilot`.
- Architecture docs: `docs/ARCHITECTURE.md`, `docs/CODEMAP.md`, `docs/DIAGRAMS.md`, `docs/TOPOLOGY.md`.
- ROS 2 packages (`ros2_ws/src/`):
  - `drone_control_interfaces`: stable `.msg`/`.srv` contract (`DroneState`, `Mission`, `Arm`, `Takeoff`, `GoTo`, `Move`, `Hold`, `Land`).
  - `drone_control`: `drone_server`, `drone_interface.py` (ABC), `px4_interface.py` (sole `px4_msgs` adapter), `swarm_coordinator.py`, `command_node.py`.
  - `swarm_control`: multi-UAV `/uav_N/*` layout (`swarm_manager.py`, `network_monitor.py`, `experiment_logger.py`, `exploration_map.py`, `frames.py`, `launch/swarm.launch.py`).
- MARL environment: `marl_env/` (`env.py`, `comm.py`, `grid_map.py`, `mappo.py`, `baselines.py`, `config.py`), `scripts/train_mappo.py`, `scripts/run_benchmark.py`.
- Visualization: `visualizer.html`.

## 3. Engineering Invariants & Portability
1. **Preserve the autopilot seam:** High-level swarm/RL/exploration nodes must talk only via `drone_control_interfaces` services and `/uav_N/*` topics. Never import `px4_msgs` outside `px4_interface.py`.
2. **ROS 2 QoS:** PX4 `/fmu/out/*` and `/uav_N/{position,status}` use `ReliabilityPolicy.BEST_EFFORT` (`VOLATILE`). Subscribers must match `BEST_EFFORT`.
3. **Coordinate frames:** `drone_control` uses local **NED** `(North, East, -Up)`. Gazebo spawns use **ENU** `(East, North, Up)`. Always convert `gz_pose_to_ned(gx, gy, gz) = (gy, gx, -gz)` and apply per-UAV `frame_offset` when coordinating multiple PX4 instances.
4. **GPU rendering in Docker:** `sim.sh` passes `/dev/dri` for Intel hardware GPU acceleration with `ogre2` (and persists `~/.gz/fuel`); pass `SW_RENDER=1` to fall back to `llvmpipe` + `ogre`. Keep headless RL training separate from Gazebo, then evaluate trained policies in Gazebo.
5. **Portability:** Use **LF** line endings (`.gitattributes`), forward slashes, relative paths, and `$HOME` instead of hardcoded `/home/os` or `E:\` paths in scripts and configs.
6. **No silent resets:** Never discard uncommitted work in `/home/os/drone-sim` or `/home/os/PX4-Autopilot`.

## 4. Dual-Agent Cooperation Protocol (`agy` <-> `opencode`)
- **Before starting major work:** Read `.ai-collab/HANDOFF.md` and `PORTABLE_CONTEXT.md`, and (when continuing from the other tool) check the other agent's recent session via MCP (`opencode-bridge` in Antigravity, `antigravity-bridge` in OpenCode).
- **After finishing a milestone:** Update `.ai-collab/HANDOFF.md` with what changed, verification commands run, and the next step.

## 5. Safety
- All failure injection (GNSS denial, C2 link drop, video cut) is **simulation-only**. Never suggest, script, or perform GNSS/RF interference on real aircraft or radio spectrum without authorization.
