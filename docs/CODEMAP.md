# Code Map

Every custom program in this repo, one line each. For the "how do I change it"
guide see [ARCHITECTURE.md](ARCHITECTURE.md); for ports/DDS/processes see
[TOPOLOGY.md](TOPOLOGY.md).

## ROS 2 nodes  (`ros2_ws/src/drone_control/drone_control/`)

| File | Kind | What it does |
|------|------|--------------|
| `swarm_coordinator.py` | node | Centralized leader–follower swarm. Leader flies waypoints; followers hold a spacing offset. Pure service-seam client (no PX4 imports). |
| `command_node.py` | node / CLI | Interactive commands (`takeoff`, `x 1`, `y 5`, `z -2`, `land`). Thin client over the services — pick a drone by namespace. |
| `drone_server.py` | node | Per-drone ROS façade: advertises the 6 services + `~/state` telemetry. Selects the backend via `~backend` param. |
| `position_node.py` | node | Simple odometry reader (prints live position). Handy for sanity checks. |

## The autopilot seam  (same package)

| File | Role |
|------|------|
| `drone_interface.py` | **The contract** — abstract base class (`arm`/`takeoff`/`goto`/`move`/`hold`/`land` + `state`). High-level code imports only this. |
| `px4_interface.py` | **The only PX4-specific file.** Implements the contract over PX4 offboard + `px4_msgs`. |

## The stable API  (`ros2_ws/src/drone_control_interfaces/`)

| Path | Contents |
|------|----------|
| `msg/DroneState.msg` | Telemetry: `armed`, `offboard`, `position_ned`, `target_ned`, `battery_pct`. |
| `srv/*.srv` | `Arm`, `Takeoff`, `GoTo`, `Move`, `Hold`, `Land`. |

## Launchers & glue

| File | What it runs |
|------|--------------|
| `sim.sh` | **Start here.** One-command host launcher: `single` / `swarm` / `trigger` / `ardupilot` / `down` / `logs` / `shell`. |
| `docker/start_sim.sh` | Inside container: one PX4 drone + server + interactive CLI. |
| `docker/start_sim_multi.sh` | Inside container: two PX4 drones in one world + two servers; `--swarm` runs the coordinator. |
| `ardupilot/run_ardu.sh` | Native ArduPilot SITL (+ QGroundControl) on the host. |
| `docker/run.sh` | Build/enter the Docker container directly (used by `sim.sh`). |
| `setup.sh` | One-time environment bootstrap (pins the heavy third-party stack). |
| `.github/` | CI: builds the ROS 2 package on every push. |

## Not in this repo

PX4-Autopilot, ROS 2, Gazebo, and the XRCE-DDS agent live **outside** git
(mounted in from `~/PX4-Autopilot` and the Docker image) — they're heavy and
provisioned by `setup.sh` / the Dockerfile.
