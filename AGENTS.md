# Multi-UAV Cooperative Exploration Research — Shared Agent Guide

This workspace (`/home/os/drone-sim`) is shared by **Antigravity (`agy`)** and **OpenCode (`opencode`)**. Both agents read this file and collaborate on the same codebase.

## Research Objective
- **Title:** *Communication-Aware Cooperative Exploration in Multi-UAV Swarms Using Reinforcement Learning*
- **Constraint:** Simulation-only (no physical UAV hardware). Validate algorithms in fast headless RL environments and transfer/evaluate in **ROS 2 Jazzy + PX4 SITL + Gazebo Harmonic** (and optional ArduPilot SITL + QGroundControl).

## Repository & Runtime Map
- Launcher: `./sim.sh` (`single`, `swarm`, `trigger`, `ardupilot`, `down`, `logs`, `shell`) using Docker image `drone-sim:jazzy` and `~/PX4-Autopilot`.
- Architecture docs: `docs/ARCHITECTURE.md`, `docs/CODEMAP.md`, `docs/DIAGRAMS.md`, `docs/TOPOLOGY.md`.
- ROS 2 packages (`ros2_ws/src/`):
  - `drone_control_interfaces`: stable `.msg`/`.srv` contract (`DroneState`, `Mission`, `Arm`, `Takeoff`, `GoTo`, `Move`, `Hold`, `Land`).
  - `drone_control`: `drone_server`, `drone_interface.py` (ABC), `px4_interface.py` (sole `px4_msgs` adapter), `swarm_coordinator.py`, `command_node.py`.
  - `swarm_control`: multi-UAV `/uav_N/*` layout (`swarm_manager.py`, `network_monitor.py`, `experiment_logger.py`, `launch/swarm.launch.py`).
- Visualization: `visualizer.html`.

## Engineering Invariants
1. **Preserve the autopilot seam:** High-level swarm/RL/exploration nodes must talk only via `drone_control_interfaces` services and `/uav_N/*` topics. Never import `px4_msgs` outside `px4_interface.py`.
2. **ROS 2 QoS:** PX4 `/fmu/out/*` and `/uav_N/{position,status}` use `ReliabilityPolicy.BEST_EFFORT` (`VOLATILE`). Subscribers must match `BEST_EFFORT`.
3. **Coordinate frames:** `drone_control` uses local **NED** `(North, East, -Up)`. Gazebo spawns use **ENU** `(East, North, Up)`. Always convert `gz_pose_to_ned(gx, gy, gz) = (gy, gx, -gz)` and apply per-UAV `frame_offset` when coordinating multiple PX4 instances.
4. **GPU rendering in Docker:** `sim.sh` passes `/dev/dri` for Intel hardware GPU acceleration with `ogre2` (and persists `~/.gz/fuel`); pass `SW_RENDER=1` to fall back to `llvmpipe` + `ogre`. Keep headless RL training separate from Gazebo, then evaluate trained policies in Gazebo.

## Dual-Agent Cooperation Protocol (`agy` <-> `opencode`)
- **Before starting major work:** Read `.ai-collab/HANDOFF.md` and (when continuing from the other tool) check the other agent's recent session via MCP (`opencode-bridge` in Antigravity, `antigravity-bridge` in OpenCode).
- **After finishing a milestone:** Update `.ai-collab/HANDOFF.md` with what changed, verification commands run, and the next step.
- **Avoid stepping on each other:** Inspect `git status` before editing; preserve in-progress work from the other agent unless explicitly asked to replace it.
