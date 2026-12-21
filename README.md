# WTA-LAB — Drone Swarm Simulation & Resilient Navigation

Portfolio and research lab for swarm-drone simulation, communication-aware multi-UAV cooperative exploration (MARL), and GPS-denied resilient navigation.

**Owner:** Somnang (`Arno-1710`) — Telecom Networking & Engineering  
**Stack:** ROS 2 Jazzy · PX4 SITL · Gazebo Harmonic · Micro XRCE-DDS · PyTorch MARL · QGroundControl / ArduPilot SITL  
**Scope:** 2–5+ simulated drones (`uav_1..uav_N`) with headless MARL training (`marl_env/`) and ROS 2 + PX4 + Gazebo evaluation.

---

## System Architecture

```text
Gazebo Harmonic  ──sensors/actuators──►  PX4 SITL  ──uXRCE-DDS──►  Micro XRCE-DDS Agent
(physics, sensors)                      (flight stack)                     │
                                                                           ▼
                                         QGroundControl ◄──MAVLink──  ROS 2 Jazzy
                                          (operator)                 (ros2_ws/src)
```

---

## Repository Layout (Uncompiled Source Only)

- `sim.sh`, `setup.sh` — one-command Docker/Gazebo/ROS 2 launcher and environment bootstrap
- `ros2_ws/src/` — uncompiled ROS 2 packages:
  - `drone_control_interfaces/` — autopilot-agnostic `.msg` / `.srv` definitions
  - `drone_control/` — `drone_server`, `drone_interface.py`, `px4_interface.py`, `swarm_coordinator.py`, `command_node.py`
  - `swarm_control/` — namespaced `/uav_N/*` swarm manager, network monitor, exploration map, experiment logger
- `marl_env/`, `scripts/`, `tests/` — headless communication-aware MARL environment, CTDE MAPPO training, and benchmarks
- `worlds/` — Gazebo Harmonic `.sdf` research worlds
- `docker/`, `ardupilot/` — container setup (`drone-sim:jazzy`) and optional native ArduPilot SITL launcher
- `visualizer.html` — web-based visualizer
- `docs/` — architecture, topology, diagrams, research survey, guides, and slides

---

## Quick Start

```bash
# Allow Docker container to display Gazebo GUI
xhost +local:docker

# Single drone + interactive CLI
./sim.sh single

# Two-drone leader-follower swarm
./sim.sh swarm
./sim.sh trigger

# N-UAV research stack
./sim.sh research

# Optional: native ArduPilot SITL + QGroundControl
./sim.sh ardupilot

# Housekeeping
./sim.sh down
./sim.sh logs
./sim.sh shell
```

---

## Prerequisites & External Dependencies

Compiled binaries, build trees (`ros2_ws/build/`, `ros2_ws/install/`, `ros2_ws/log/`), virtual environments (`.venv/`), flight logs, trained checkpoints (`results/checkpoints/*.pt`), and upstream repositories are **not** stored in this Git repository.

See **[DEPENDENCIES.md](DEPENDENCIES.md)** for the full list of external dependencies, versions, and sources.

| Dependency | Version / Commit | Role |
|---|---|---|
| Ubuntu | `24.04` (container) / `26.04.1 LTS` (host) | OS / runtime |
| Docker & Compose | `osrf/ros:jazzy-desktop` base | Containerized ROS 2 + Gazebo runtime (`drone-sim:jazzy`) |
| ROS 2 Jazzy | `ros-jazzy-desktop`, `ros-jazzy-ros-gz` | Autonomy middleware (`colcon` workspace) |
| Gazebo Harmonic | `gz-harmonic` (`gz sim 8.15.0`) | 3D physics and sensor simulation |
| PX4-Autopilot | `https://github.com/PX4/PX4-Autopilot.git` (`49b856b5`) | Flight stack (`~/PX4-Autopilot`, `px4_sitl_default`) |
| `px4_msgs` | `https://github.com/PX4/px4_msgs.git` (`8fb8277`) | ROS 2 ↔ PX4 uXRCE-DDS message definitions |
| Micro XRCE-DDS Agent | `v2.4.3` | Bridges PX4 SITL to ROS 2 `/uav_N/fmu/{in,out}` |
| Python MARL stack | `numpy>=1.24`, `gymnasium>=0.29`, `pettingzoo>=1.24`, `torch>=2.3`, `matplotlib>=3.8`, `pytest>=7.0` | Headless MARL env & MAPPO training ([`pyproject.toml`](pyproject.toml)) |
| ArduPilot & QGroundControl *(optional)* | `ArduPilot/ardupilot` (`e8de77a805`), QGC `5.1.5` | Optional native SITL + ground control station |

---

## Documents & Research Included

| Category | File | Description |
|---|---|---|
| Dependencies | [DEPENDENCIES.md](DEPENDENCIES.md) | Complete list of external system, ROS 2, PX4, and Python dependencies |
| Context | [PORTABLE_CONTEXT.md](PORTABLE_CONTEXT.md) | Project overview, environment notes, and conventions |
| Architecture | [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) | How to run and extend the simulation stack |
| Codemap & Topology | [docs/CODEMAP.md](docs/CODEMAP.md), [docs/TOPOLOGY.md](docs/TOPOLOGY.md) | Program inventory, ports, DDS namespaces |
| Research | [Swarm_Drones_Research.md](docs/research/Swarm_Drones_Research.md) | Literature survey, swarm architectures, GPS-denied nav, PX4 failsafes |
| Slides | [Drone_Simulation_Deck_v2.pptx](docs/research/Drone_Simulation_Deck_v2.pptx) | Overview deck (*Drone Technology × Integrated Simulation*) |
| Reference Paper | [Decentralized Control Design for UAV Swarms Communication.pdf](docs/research/Decentralized%20Control%20Design%20for%20UAV%20Swarms%20Communication.pdf) | Decentralized UAV swarm communication paper |
| Progress Log | [PX4_Gazebo_HexX_Step1-3_Results.md](docs/guides/PX4_Gazebo_HexX_Step1-3_Results.md) | Verified Step 1–3 setup, ROS 2 `swarm_control`, and `gz_hex_x` results |
| Simulation Guides | [Swarm_Simulation_Management.md](docs/guides/Swarm_Simulation_Management.md), [QGroundControl_Gazebo_Guide.md](docs/guides/QGroundControl_Gazebo_Guide.md) | Fleet launch, QGC setup, worlds, SDF obstacles, airframes |
| Migration | [Ubuntu_Migration_Guide.md](docs/guides/Ubuntu_Migration_Guide.md) | Syncing workspace & context between Windows and Ubuntu |

---

## Safety Note

All failure injection (GNSS denial, C2 link drop, video cut) is performed **in simulation only**. Never replicate these drills on real aircraft or radio spectrum without authorization.
