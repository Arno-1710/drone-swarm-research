# System Diagrams

How the two simulators, the container, ROS 2, and QGroundControl connect.
All ports/hosts verified against the launchers (`docker/start_sim*.sh`,
`ardupilot/run_ardu.sh`) — see [TOPOLOGY.md](TOPOLOGY.md) for the raw tables.

---

## 1. The big picture — two independent sim paths

There is **no shared code path between the two sims**. Both speak MAVLink to
the same QGroundControl, but nothing else is shared. They are **alternatives**:
never run both at once (both claim UDP 14550).

```
                            ┌─────────────────────────────┐
                            │        HOST (Ubuntu)        │
                            │   QGroundControl (native)   │
                            │   listens UDP 14550         │
                            └──────────▲──────────▲───────┘
                                       │MAVLink   │MAVLink
                          ┌────────────┴───┐   ┌──┴──────────────┐
                          │   PATH A       │   │    PATH B        │
                          │   PX4          │   │   ArduPilot      │
                          │   (in Docker)  │   │   (native)       │
                          │   ./sim.sh     │   │   ./sim.sh       │
                          │     single/swarm│  │     ardupilot    │
                          └────────────────┘   └─────────────────┘
                                 ▲                     ▲
                                 │                     │
                          ROS 2 control          (no ROS 2 bridge —
                          (drone_control)         MAVLink only, M2 note)
```

**Why one is in Docker and one isn't:** the host runs Ubuntu 26.04. ROS 2
Jazzy needs 24.04, so PX4+ROS 2+Gazebo run inside a `drone-sim:jazzy` container.
ArduPilot has no ROS 2 dependency, so it runs natively on the host.

---

## 2. Path A — PX4, single drone (`./sim.sh single`)

```
┌────────────────────────── HOST ───────────────────────────┐
│  QGroundControl (AppImage) ◄──── MAVLink UDP 18570 ───┐   │
│  terminal: ./sim.sh single                            │   │
│  xhost +local:docker  (lets container draw X11 GUI)   │   │
└───────────────────────────────────▲───────────────────┼───┘
                 X11 socket         │network_mode: host │
              /tmp/.X11-unix         │ (shares host net) │
┌───────────────────────────────────┴───────────────────┼───┐
│  CONTAINER  drone-sim:jazzy  (privileged, host net)   │   │
│                                                       │   │
│  ┌──────────┐  gz-transport  ┌───────────────────┐    │   │
│  │  Gazebo  │◄──────────────►│  PX4 SITL inst 0  │    │   │
│  │ (world + │  physics/state │  MAV_SYS_ID 1     │────┘   │
│  │  x500_0) │                │  DDS ns /fmu      │        │
│  └──────────┘                └─────────┬─────────┘        │
│        ▲                              │uXRCE-DDS          │
│        │spawn pose                    │UDP 8888           │
│  PX4_GZ_MODEL_POSE                    ▼                   │
│                        ┌──────────────────────────┐       │
│                        │   MicroXRCEAgent (v3)    │       │
│                        │   bridges uXRCE ↔ DDS    │       │
│                        └────────────┬─────────────┘       │
│                                     │ ROS 2 DDS (dom 0)   │
│  ┌──────────────────────────────────▼───────────────────┐ │
│  │  drone_server  (__ns:=/drone1)                       │ │
│  │   services: takeoff/goto/move/land/hold/arm          │ │
│  │   telemetry: ~/state  (10 Hz DroneState)             │ │
│  │        ▲                                             │ │
│  │        │ DroneInterface (abstract seam)              │ │
│  │   px4_interface.py  ← ONLY file importing px4_msgs   │ │
│  └──────────────────────────────────────────────────────┘ │
│  ┌──────────────────────────────────────────────────────┐ │
│  │  command_node (foreground CLI)                       │ │
│  │   type: takeoff / x 1 / y 5 / z -2 / land           │ │
│  │   → calls the services above                        │ │
│  └──────────────────────────────────────────────────────┘ │
└───────────────────────────────────────────────────────────┘
```

Launch flow: `./sim.sh single` → `docker/run.sh` (builds image if missing) →
`docker/start_sim.sh` → `make px4_sitl gz_x500` (spawns world + drone) →
agent → `drone_server` (background) → `command_node` (foreground).

> `make px4_sitl gz_x500` sets `GZ_IP=127.0.0.1` itself. That's why the single
> path needs no explicit GZ_IP but the multi path does (see §3).

---

## 3. Path A — PX4, two-drone swarm (`./sim.sh swarm`)

Same container, but **two PX4 instances in ONE Gazebo world**, one shared agent,
two servers, and a coordinator. This is Milestone 3 + 4.

```
┌──────────────────────── HOST ────────────────────────┐
│  QGroundControl ◄── 18570 ──┐            ┌─ 18571 ── │
└─────────────────────────────┼────────────┼───────────┘
                              │            │
┌─────────────────────────────┴────────────┴───────────────────┐
│  CONTAINER  drone-sim:jazzy   (./sim.sh swarm)               │
│                                                              │
│              ┌──────────────── Gazebo world ─────────────┐   │
│              │  x500_0                x500_1             │   │
│              │  spawn 0,0             spawn 0,2          │   │
│              └───▲────────▲───────────▲────────▲─────────┘   │
│   gz-transport   │        │           │        │             │
│                  │        │           │        │             │
│  ┌───────────────┴──┐  ┌──┴───────────┴──┐     │             │
│  │ PX4 SITL inst 0  │  │ PX4 SITL inst 1 │     │             │
│  │ MAV_SYS_ID 1     │  │ MAV_SYS_ID 2    │     │             │
│  │ DDS ns /fmu      │  │ DDS ns /uav_1/fmu│    │             │
│  │ tcp 4560, 18570  │  │ tcp 4561, 18571 │     │             │
│  └────────┬─────────┘  └────────┬────────┘     │             │
│           │ uXRCE-DDS           │              │             │
│           └─────────┬───────────┘              │             │
│                     ▼ UDP 8888  (ONE shared)   │             │
│          ┌─────────────────────────┐           │             │
│          │   MicroXRCEAgent (v3)   │           │             │
│          └───────────┬─────────────┘           │             │
│                      │ ROS 2 DDS (dom 0)       │             │
│   ┌──────────────────┴─────────────────────────┴──────────┐  │
│   │ drone_server /drone1         drone_server /drone2    │  │
│   │  (px4_interface)              (px4_interface)        │  │
│   └──────────────────▲─────────────────────▲─────────────┘  │
│                      │ service calls       │                │
│   ┌──────────────────┴─────────────────────┴─────────────┐  │
│   │        swarm_coordinator   (__ns:=/drone_coordinator)│  │
│   │   leader=drone1 flies waypoints                      │  │
│   │   follower=drone2 holds 2 m spacing (frame_offset)   │  │
│   │   IDLE → TAKEOFF → FOLLOW → HOLD → LAND → DONE       │  │
│   └──────────────────────────────────────────────────────┘  │
└─────────────────────────────────────────────────────────────┘
        start a mission: ./sim.sh trigger   (2nd terminal)
```

The coordinator is a **pure client of the M2 service seam** — it never imports
`px4_msgs`. That's what keeps it autopilot-agnostic.

---

## 4. The frame problem (why the swarm needs `frame_offset`)

Each PX4 instance has its **own local NED origin at its spawn point**, so the
two drones report positions in *different frames*:

```
   world / Gazebo frame (ENU)
   ─────────────────────────────────────────────
        E (x)
        ▲
        │      x500_1
        │      spawn(0,2)  ──► its own NED origin is +2 m NORTH
        │
        │   x500_0
        │   spawn(0,0)   ──► its own NED origin
        └──────────────────────────► N (y)

   drone1 pos (its frame):  (0, 0, -2)   = hovering over ITS spawn
   drone2 pos (its frame):  (0, 0, -2)   = hovering over ITS spawn
   ↳ but in the world they are 2 m apart!
```

So to hold the follower at a world position the coordinator converts:

```
   follower_target (follower frame) = leader_pos + spacing − frame_offset

   frame_offset (drone2) = (2, 0, 0)  ← derived from spawn poses, ENU→NED
```

If you change the spawn poses in `start_sim_multi.sh`, update the coordinator's
`spawn_poses` param to match — otherwise the drones hold the wrong separation.

---

## 5. The ROS 2 layer seam (Milestone 2)

The layering is what makes features portable. Arrows point the direction of
"depends on":

```
   swarm_coordinator ──┐
                       ├──►  drone_control_interfaces  (SERVICES + MSG)
   command_node ───────┘      Arm / Takeoff / GoTo / Move / Hold / Land
                                     ▲
                                     │ implements
                              DroneInterface (ABC)   drone_interface.py
                                     ▲
                                     │
   drone_server ──(picks backend)── px4_interface.py
                                     ▲
                                     │ px4_msgs
                              PX4 topics /fmu/...
```

**Rules that keep this clean:**
- Nodes above the seam **never** `import px4_msgs`.
- `px4_interface.py` is the **only** PX4-aware file.
- `drone_server.py` is the **only** place that names concrete backends
  (backend chosen by the `~backend` param).

---

## 6. Path B — ArduPilot (`./sim.sh ardupilot`)

No Docker, no ROS 2. Pure MAVLink on the host.

```
┌──────────────────────── HOST (native) ────────────────────┐
│                                                            │
│   arducopter SITL ──tcp 5760──► mavproxy ──udp 14550──► QGC│
│   (~/ardupilot)               (the MAVLink hub)  (AppImage)│
│        ▲                            ▲                     │
│        │sim backend                 │--out 127.0.0.1:14550│
│        └─── udp 5501 ───────────────┘                     │
│                                                            │
│   python tooling: ~/ardupilot-venv  (PEP-668 → venv req.)  │
│   launcher: ardupilot/run_ardu.sh  (sim_vehicle.py -w)     │
└────────────────────────────────────────────────────────────┘
```

> **No ROS 2 bridge exists for ArduPilot** — that was a deliberate Milestone 2
> decision. To control it from ROS 2 you'd add MAVROS or MAVSDK, implementing
> the same `DroneInterface` seam (recipe B in [ARCHITECTURE.md](ARCHITECTURE.md)).

---

## 7. Resource collision map (what must stay unique)

The reason the two sims can't coexist, and what auto-offsets per drone:

| Resource | PX4 path | ArduPilot path |
|---|---|---|
| QGC MAVLink | UDP **18570+N** (per instance) | UDP **14550** |
| Simulator link | TCP **4560+N** | UDP **5501** |
| ROS 2 DDS | domain **0** (shared) | — none — |
| XRCE agent | UDP **8888** (shared, all instances) | — none — |

Per-drone PX4 offsets are **automatic** (`rcS`: `MAV_SYS_ID = instance+1`,
DDS ns `uav_N`, model `x500_N`). Only the Gazebo spawn pose is set by hand.
