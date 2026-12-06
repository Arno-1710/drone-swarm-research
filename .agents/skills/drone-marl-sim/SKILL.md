---
name: drone-marl-sim
description: >-
  Workflow and architecture guide for the drone-sim research project
  ("Communication-Aware Cooperative Exploration in Multi-UAV Swarms Using
  Reinforcement Learning"). Use when working on ROS 2 swarm nodes, PX4/Gazebo
  simulation, communication models, MARL training, or experiment logging in
  /home/os/drone-sim.
---

# Drone MARL Simulation Skill

## Key Constraints
- **Simulation-only research:** No physical UAV hardware. Keep fast training in a headless Python MARL environment and validate trained policies in ROS 2 Jazzy + PX4 SITL + Gazebo Harmonic (`./sim.sh`).
- **Autopilot seam:** Only `ros2_ws/src/drone_control/drone_control/px4_interface.py` may import `px4_msgs`. All swarm, communication, and RL nodes must use `drone_control_interfaces` services and `/uav_N/*` topics.
- **QoS & Frames:** Use `ReliabilityPolicy.BEST_EFFORT` for `/fmu/out/*` and `/uav_N/{position,status}`. Convert Gazebo ENU `(x, y, z)` to local NED `(y, x, -z)` and account for per-UAV spawn `frame_offset`.

## Collaboration Check
1. Read `.ai-collab/HANDOFF.md` before designing or editing new modules.
2. Check `git status` so you build cleanly on existing uncommitted work (`swarm_control`, `Mission.msg`, `visualizer.html`).
3. Keep `colcon build` inside the `drone-sim:jazzy` container (or CI workflow) green after ROS 2 edits, and update `.ai-collab/HANDOFF.md` when handing off.
