# WTA-LAB — Drone Swarm Simulation & Resilient Navigation

Portfolio and research lab for swarm-drone simulation and GPS-denied resilient navigation.

**Owner:** Somnang (`Arno-1710`) — Telecom Networking & Engineering  
**Stack:** PX4 SITL · Gazebo Harmonic · QGroundControl · ROS 2 Jazzy / MAVSDK  
**Scope (v1):** 2–5 simulated drones (1 leader + followers). The leader maintains formation under normal conditions and autonomously returns home along a remembered path after loss of GNSS, C2 telemetry, and video downlink.

---

## System Architecture

```text
Gazebo Harmonic  ──sensors/actuators──►  PX4 SITL  ──MAVLink/UDP──►  QGroundControl
(physics, sensors)                      (flight stack)              (operator)
                                                ▲
                                                └── ROS 2 Jazzy / MAVSDK (formation + path memory)
```

---

## Documents & Research Included

| Category | File | Description |
|---|---|---|
| Context | [PORTABLE_CONTEXT.md](PORTABLE_CONTEXT.md) | Project overview, environment notes, and conventions |
| Research | [Swarm_Drones_Research.md](docs/research/Swarm_Drones_Research.md) | Literature survey, swarm architectures, GPS-denied nav, PX4 failsafes, platform comparison |
| Slides | [Drone_Simulation_Deck_v2.pptx](docs/research/Drone_Simulation_Deck_v2.pptx) | 11-slide overview deck (*Drone Technology × Integrated Simulation*) |
| Reference Paper | [Decentralized Control Design for UAV Swarms Communication.pdf](docs/research/Decentralized%20Control%20Design%20for%20UAV%20Swarms%20Communication.pdf) | Decentralized UAV swarm communication paper |
| Progress Log | [PX4_Gazebo_HexX_Step1-3_Results.md](docs/guides/PX4_Gazebo_HexX_Step1-3_Results.md) | Verified Step 1–3 setup, ROS 2 `swarm_control`, and `gz_hex_x` results & caveats |
| Simulation Guide | [Swarm_Simulation_Management.md](docs/guides/Swarm_Simulation_Management.md) | Fleet launch, QGC multi-vehicle setup, formation, blackout drills, metrics |
| QGC + Gazebo | [QGroundControl_Gazebo_Guide.md](docs/guides/QGroundControl_Gazebo_Guide.md) | Three-tier walkthrough, QGC UI, worlds, SDF obstacles, airframes |
| Migration | [Ubuntu_Migration_Guide.md](docs/guides/Ubuntu_Migration_Guide.md) | Syncing workspace & context between Windows and Ubuntu |

---

## Current Progress

### Completed
1. **Research & Architecture Design** — Completed literature review, failure taxonomy, formation & path-memory architecture, and simulation management guides.
2. **Step 1 — Single-Drone Stack Verified (Ubuntu host `/home/os/drone-sim`):**
   - Verified Docker (`drone-sim:jazzy`), Gazebo Harmonic (`gz sim 8.15.0`), PX4 SITL (`px4_sitl_default`), ROS 2 Jazzy (`px4_msgs`, `MicroXRCEAgent`), and QGroundControl 5.1.5 (UDP `14550`).
   - Verified MAVLink arm → ~5 m takeoff → land → auto-disarm (`MAV_CMD_NAV_TAKEOFF` with `param7 = NaN`, `NAV_DLL_ACT` 2→0 patch, `BEST_EFFORT` QoS on `/fmu/out`).
3. **Step 2 — Namespaced ROS 2 Swarm Package (`swarm_control`):**
   - Created and built (`colcon build`, 4 packages) `swarm_control` (`swarm_manager`, `network_monitor`, `experiment_logger`, `launch/swarm.launch.py`) under `/uav_N` namespaces and added `Mission.msg` to `drone_control_interfaces`.
4. **Step 3 — Custom Hexacopter Airframe (`4022_gz_hex_x` / `hex_x`):**
   - Created PX4 airframe `4022_gz_hex_x` and standalone Gazebo model `hex_x` (`gz sdf -k` valid); built cleanly and verified spawn, `MAV_TYPE 13`, arming, and takeoff/land command acks on `PX4_GZ_WORLD=default`.

### Open Issues & Next Steps
- **Sync Ubuntu code:** Push the runtime code from the Ubuntu host (`/home/os/drone-sim` and custom `PX4-Autopilot` `4022_gz_hex_x` / `hex_x` files) into `ros2_ws/` and `simulation/`.
- **Hexacopter tuning (`hex_x`):** Verify motor spin directions / `CA_ROTORx_KM` mapping with `actuator_test` (hover was unstable after ~0.74 m) and add PX4 sensor plugins / `server.config` for `baylands` world.
- **Swarm runtime test:** Verify `swarm_control` against 3 live PX4 instances and add a `/uav_N/position` (`nav_msgs/Odometry`) relay/adapter.
- **Resilience & Blackout Benchmark:** Implement the 5 Hz breadcrumb recorder, reverse-replay return logic, and run the 10-trial combined blackout drill.

---

## Prerequisites & External Dependencies

Compiled binaries, build trees, flight logs, and upstream repositories are **not** stored in this Git repository. Install/clone these dependencies locally on Ubuntu before building:

| Dependency | Verified Version / Commit | Role |
|---|---|---|
| Ubuntu | `26.04.1 LTS` (or `24.04 LTS` target) | Host OS |
| Docker | `29.1.3` (`osrf/ros:jazzy-desktop` base) | Containerized ROS 2 + Gazebo runtime (`drone-sim:jazzy`) |
| PX4-Autopilot | Commit `49b856b5` (`px4_sitl_default`) | Flight stack (`git clone https://github.com/PX4/PX4-Autopilot.git --recursive`) |
| Gazebo Harmonic | `gz-harmonic 1.0.0` / `gz-sim8 8.15.0` | 3D physics and sensor simulation |
| ROS 2 Jazzy | `ros-jazzy-ros-base 0.11.0`, Fast DDS | Autonomy middleware (`colcon` workspace) |
| `px4_msgs` | Matching PX4 commit `49b856b5` | ROS 2 ↔ PX4 uXRCE-DDS message definitions |
| Micro-XRCE-DDS Agent | `MicroXRCEAgent udp4 -p 8888` | Bridges PX4 SITL to ROS 2 `/uav_N/fmu/{in,out}` |
| QGroundControl | `5.1.5` AppImage (UDP `14550`) | Ground control station |

### Source-Only Git Policy

- **Commit:** uncompiled ROS 2 source packages (`ros2_ws/src/{swarm_control,drone_control,drone_control_interfaces}`), launch/Docker/sim scripts (`simulation/`), custom/modified airframes & Gazebo SDFs (`4022_gz_hex_x`, `hex_x/`), and documentation.
- **Ignore (via `.gitignore`):** `build/`, `install/`, `log/`, `runs/`, `logs/`, `*.ulg`, `*.bag`, `*.db3`, `*.AppImage`, `PX4-Autopilot/`, and `ros2_ws/src/px4_msgs/`.
- **Agent policies:** Both **OpenCode** and **Antigravity** automatically load [AGENTS.md](AGENTS.md) and [opencode.json](opencode.json) when working in this repository on Ubuntu or Windows.

---

## Milestones (v1)

| # | Milestone | Target Evidence | Status |
|---|---|---|---|
| 1 | Single-drone sim stable, QGC connected | Screenshot + `sim.sh single` works | Verified on Ubuntu host |
| 2 | 3-drone leader–follower formation | Video + formation-error plot | ROS 2 `swarm_control` built; live 3-UAV test pending |
| 3 | Path memory recorder (breadcrumbs at 5 Hz) | CSV/rosbag + replay plot | Pending |
| 4 | Blackout drill: GPS + link + video cut | 10-run success-rate table (≥ 8/10) | Pending |
| 5 | 5-drone scale test + report | RTF/CPU metrics, technical report | Pending |

---

## Safety Note

All failure injection (GNSS denial, C2 link drop, video cut) is performed **in simulation only**. Never replicate these drills on real aircraft or radio spectrum without authorization.
.
