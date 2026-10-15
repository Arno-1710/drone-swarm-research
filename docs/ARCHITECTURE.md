# Architecture & Extension Guide

How the pieces fit together, and — the important part — **where to add new
features** without breaking what already works.

Read [TOPOLOGY.md](TOPOLOGY.md) for the low-level port/DDS/process map. This
file is the higher-level "how do I change things" view.

## The layered design

The whole point of the Milestone-2 seam is that **high-level flight logic
never touches PX4 directly.** Each layer only talks to the one below it:

```
  swarm_coordinator          ← orchestrates N drones (Milestone 4)
  command_node (CLI)         ← interactive commands (takeoff / x 1 / y 5)
        │  service calls + ~/state telemetry
        ▼
  drone_server               ← ROS 2 service façade; one per drone namespace
        │  DroneInterface (abstract)
        ▼
  drone_interface.py         ← the CONTRACT (ABC): arm/takeoff/goto/move/land
        ▲  implemented by
  px4_interface.py           ← the ONLY file that imports px4_msgs
        │  PX4 topics (/fmu/... or /uav_N/fmu/...)
        ▼
  PX4 + Gazebo  (in Docker)  ← the heavy stack, not in this repo
```

Rules that keep this clean:

- **`swarm_coordinator` and `command_node` must never import `px4_msgs`.**
  They see drones only through services + `DroneState`. That is what makes the
  swarm autopilot-agnostic.
- **`px4_interface.py` is the single PX4-specific file.** If you need to touch
  PX4 messages, it happens there and nowhere else.
- **`drone_server.py` is the ONE place that names concrete backends.** Backend
  selection is a single `if` keyed off the `~backend` parameter.

## The stable contract: `drone_control_interfaces`

Everything above the seam depends only on this package. Treat it as a public
API — change it carefully (it forces a rebuild of dependents).

```
drone_control_interfaces/
├── msg/DroneState.msg     # telemetry: armed, offboard, position_ned, ...
└── srv/
    ├── Arm.srv            # arm / disarm
    ├── Takeoff.srv        # climb to an altitude
    ├── GoTo.srv           # absolute local-NED position
    ├── Move.srv           # relative NED offset
    ├── Hold.srv           # hover in place
    └── Land.srv           # descend and land
```

Coordinates are **local NED** (metres, up is −z), matching PX4. Each drone has
its OWN local origin at its spawn point — see TOPOLOGY.md §6b.

## Recipes: where to add a feature

### A. Add a new flight command (e.g. "orbit", "set yaw")

1. Define the service in `drone_control_interfaces/srv/Orbit.srv`, add it to
   `CMakeLists.txt` (`rosidl_generate_interfaces` list) and `package.xml`.
2. Add the abstract method to `drone_interface.py` (`@abstractmethod orbit(...)`).
3. Implement it in `px4_interface.py` (send the PX4 command / setpoint).
4. Expose it as a service in `drone_server.py` (`create_service(Orbit, ...)`).
5. Optional: add a CLI verb in `command_node.py`.

> Step 2 makes it abstract, so any *future* backend must implement it too —
> that is intentional; it keeps backends honest.

### B. Add a new autopilot backend (e.g. ArduPilot)

1. Create `ardupilot_interface.py` implementing every `DroneInterface` method
   (over `ardupilot_interface` you'd use MAVSDK or pymavlink instead of
   `px4_msgs`).
2. Register it in the one selection block in `drone_server.py`:
   ```python
   elif backend == "ardupilot":
       self._drone = ArduPilotInterface(...)
   ```
3. Run a server with `-p backend:=ardupilot`. Nothing above the seam changes.

### C. Add a new swarm behaviour (e.g. formation, rendezvous)

Write a new node that, like `swarm_coordinator.py`, is a **pure client of the
service seam**. Copy its structure:

- read `drones`, `spawn_poses`, and your params;
- `create_client` per drone for takeoff/goto/land;
- subscribe to each drone's `~/state` for telemetry;
- convert frames using `frame_offset` (spawn pose → NED) before commanding a
  follower to a world position.

It will work with any backend and any drone count, because it never sees PX4.

### D. Add more drones to the swarm

`start_sim_multi.sh` launches 2. PX4 auto-offsets `MAV_SYS_ID`, the DDS
namespace, and the Gazebo model per instance (TOPOLOGY.md §6). To go to N:

- append a spawn pose to the `POSES` array and a `launch_instance` call;
- add a matching `drone_server` (`-r __ns:=/droneN -p namespace:=uav_<N-1>
  -p drone_id:=N -p target_system:=N`);
- list the new namespace in the swarm node's `drones` + `spawn_poses` params.

## Milestone roadmap

| # | Goal | State |
|---|------|-------|
| M1 | Single drone takes off / lands; ArduPilot + QGC option | done |
| M2 | Clean ROS 2 service interface; autopilot-agnostic seam | done |
| M3 | Two PX4 drones in one Gazebo world | done |
| M4 | Leader–follower swarm coordination | done |
| M5 | GPS-denied navigation (visual odometry / SLAM) | next |

## Debugging quick-reference

```bash
./sim.sh shell            # drop into the running container
ros2 node list            # are my nodes up?
ros2 service list | grep drone
ros2 topic echo /drone1/drone_control_server/state   # live telemetry
./sim.sh logs             # tail PX4 / XRCE / node output
```

Common gotchas (all hit during M1–M4, all documented in TOPOLOGY.md):
`/fmu/out/*` needs **BEST_EFFORT** QoS; `GZ_IP=127.0.0.1` is mandatory; the
offboard nav-state is **14** not 20.
