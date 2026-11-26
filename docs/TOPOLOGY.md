# Network & Resource Topology

> **Purpose:** Record every UDP port, ROS 2 topic, and DDS domain ID used by each
> process, so multi-drone work (Milestone 3+) can allocate resources without
> collisions. Captured during **Milestone 1**.
>
> **Rule of thumb:** `N` = PX4 instance number (0 = single-drone default).

---

## 1. Process map

```
┌───────────────────────── HOST (Ubuntu 26.04, x86_64, no GPU) ─────────────────────────┐
│                                                                                        │
│  ┌─── PX4 sim (Docker, network_mode: host) ───┐      ┌─── ArduPilot sim (native) ──┐  │
│  │  PX4 SITL  ──┐                             │      │  arducopter SITL            │  │
│  │  Gazebo     ──┤                            │      │  (build/sitl/bin/arducopter)│  │
│  │  XRCE Agent ──┘                            │      │  mavproxy.py                │  │
│  │  drone_control nodes (ROS 2 Jazzy)         │      └──────────┬───────────────────┘  │
│  └──────────────┬─────────────────────────────┘                 │                      │
│                 │  DDS / UDP 8888                               │  MAVLink              │
│                 ▼                                               ▼                      │
│        ┌────────────────┐                              ┌──────────────────┐            │
│        │  ROS 2 topics  │                              │ QGroundControl   │            │
│        │  /fmu/...      │                              │ (AppImage, host) │            │
│        └────────────────┘                              └──────────────────┘            │
└────────────────────────────────────────────────────────────────────────────────────────┘
```

**The two sims are ALTERNATIVES.** Both ultimately target UDP **14550** (QGC).
Do not run them at the same time without re-porting (see §5).

---

## 2. PX4 sim — ports

Per-instance offsets from `ROMFS/px4fmu_common/init.d-posix/px4-rc.mavlink` and
`px4-rc.mavlinksim`:

| Purpose | Local port | Remote port | Formula (instance N) |
|---|---|---|---|
| **XRCE-DDS client → agent** | — | **8888** (udp) | `PX4_UXRCE_DDS_PORT` (default 8888) |
| **Simulator link (Gazebo)** | tcp **4560+N** | — | `4560 + N` |
| **MAVLink GCS** | udp **18570+N** | — | `18570 + N` |
| **MAVLink offboard** | udp **14580+N** | 14540+N | `14580 + N` / `14540 + N` |
| **MAVLink onboard payload** | udp **14280+N** | 14030+N | `14280 + N` / `14030 + N` |
| **MAVLink gimbal** | udp **13030+N** | 13280+N | `13030 + N` / `13280 + N` |

> For `N > 9` the offboard remote port is clamped to `14549` to avoid overlap.

### Instance N=0 (current single-drone setup)
- Simulator TCP **4560**
- GCS MAVLink **18570**
- Offboard **14580** → **14540**
- XRCE-DDS **8888**
- DDS namespace: **`/fmu/...`** (no prefix for instance 0)

---

## 3. PX4 sim — DDS / ROS 2

### Domain ID
- PX4's `uxrce_dds_client` sets `UXRCE_DDS_DOM_ID` = `$ROS_DOMAIN_ID` **if that
  env var is set**; otherwise it uses its own default (**0**).
- `start_sim.sh` does **not** currently set `ROS_DOMAIN_ID` → everything runs on
  **domain 0**.
- Agent (`MicroXRCEAgent`) is started as `udp4 -p 8888` with default domain.

### DDS namespace per instance
From `rcS`:
- instance `0` → no namespace → topics are `/fmu/...`
- instance `N>0` → namespace `-n uav_N` → topics are `/uav_N/fmu/...`
- Override via `PX4_UXRCE_DDS_NS` (empty string = force no namespace).

### ROS 2 topics used by `drone_control`

| Node | Direction | Topic (`px4_msgs` type) |
|---|---|---|
| `command_node` | subscribe | `/fmu/out/vehicle_odometry` (`VehicleOdometry`) |
| `command_node` | publish | `/fmu/in/offboard_control_mode` (`OffboardControlMode`) |
| `command_node` | publish | `/fmu/in/trajectory_setpoint` (`TrajectorySetpoint`) |
| `command_node` | publish | `/fmu/in/vehicle_command` (`VehicleCommand`) |
| `position_node` | subscribe | `/fmu/out/vehicle_odometry` (`VehicleOdometry`) |

> **Multi-drone (M3):** each drone `N` mirrors the above under `/uav_N/fmu/...`
> and needs its own XRCE agent on port `8888 + N` (or a namespace prefix).

---

## 4. ArduPilot sim — ports

From `sim_vehicle.py` launch log (verified running):

| Purpose | Protocol/Port | Notes |
|---|---|---|
| **arducopter SITL → mavproxy** | tcp **5760** | mavproxy `--master tcp:127.0.0.1:5760` |
| **SITL sim backend** | udp **5501** | mavproxy `--sitl 127.0.0.1:5501` |
| **mavproxy → QGC** | udp **14550** | `--out 127.0.0.1:14550` |
| **arducopter xterm** | — | launched via `run_in_terminal_window.sh` |

**Verified:** 2631 MAVLink2 frames received on UDP 14550 during a 12 s listen →
QGC auto-connect path confirmed.

> ArduPilot has **no ROS 2 / DDS bridge** in this setup. To control it from ROS 2
> you would add MAVROS or MAVSDK (Milestone 2 decision).

---

## 5. QGroundControl

- Binary: `~/applications/QGroundControl.AppImage` (v5.1.5, x86_64)
- Runs **natively on the host** (needs `DISPLAY`, uses xcb/XWayland)
- Default listen: **UDP 14550** (auto-connect)
- Connects to whichever sim is running (PX4 mavlink-out or ArduPilot mavproxy-out)

---

## 6. Collision map (what must be unique per drone)

To run **two PX4 drones** (Milestone 3). Verified actual values:

| Resource | Drone 0 (inst 0) | Drone 1 (inst 1) | Mechanism |
|---|---|---|---|
| Simulator TCP | 4560 | 4561 | `px4_instance` (auto) |
| GCS MAVLink | 18570 | 18571 | `px4_instance` (auto) |
| Offboard ports | 14580/14540 | 14581/14541 | `px4_instance` (auto) |
| **MAV_SYS_ID** | 1 | 2 | `rcS:134` auto = `instance+1` |
| **XRCE-DDS agent** | udp 8888 (shared) | udp 8888 (shared) | ONE agent serves all |
| DDS namespace | `/fmu` | `/uav_1/fmu` | `rcS:299` auto = `uav_$instance` |
| Gazebo model | `x500_0` | `x500_1` | `${model}_${instance}` (auto) |
| Gazebo pose | `0,0` | `0,2` | `PX4_GZ_MODEL_POSE` (set per instance) |
| ROS 2 services | `/drone1/...` | `/drone2/...` | drone_server `__ns` (set) |

> **Facts confirmed by the working two-drone run (`start_sim_multi.sh`):**
> - `MAV_SYS_ID` **IS auto-offset** (`rcS:134` → `instance+1`). Earlier notes
>   claiming it must be set manually were **wrong**.
> - **ONE `MicroXRCEAgent` on udp 8888** bridges every instance (clients
>   connect out; namespaces keep topics separate). No per-instance agent port.
> - `px4_instance` auto-offsets MAVLink/sim ports, the DDS namespace, and the
>   Gazebo model name. Only `PX4_GZ_MODEL_POSE` (spawn offset) is set by hand.

> **Two non-obvious requirements (both cost real debugging time):**
> 1. **`GZ_IP=127.0.0.1` is mandatory** when launching px4 directly (not via
>    `make`). PX4's own `gz_x500` target sets it (gz_bridge `CMakeLists.txt:124`).
>    Without it, gz-transport discovery fails in a host-network container and
>    px4 logs "Waiting for Gazebo world..." until it exits.
> 2. **Subscribe to `/fmu/out/*` with BEST_EFFORT QoS.** PX4 publishes telemetry
>    as BEST_EFFORT; a default RELIABLE subscription is incompatible and
>    silently receives **zero** messages (look for "offering incompatible QoS").
>    See `PX4_TELEMETRY_QOS` in `px4_interface.py`.

---

## 6b. Swarm coordinator — per-drone local frames (Milestone 4)

`swarm_coordinator` runs the leader-follower behaviour through the M2 service
seam only (no `px4_msgs`, no `/fmu` topics → autopilot-agnostic). But the two
drones do **NOT share a coordinate frame**:

> **Each PX4 SITL instance has its own local NED origin at its Gazebo spawn
> point.** Drone 0 spawns at Gazebo `(0,0)`, drone 1 at `(0,2)`. Gazebo ENU
> `(x=E, y=N, z=Up)` → NED `(N,E,Down)`, so drone 1's origin sits **+2 m North**
> of drone 0's. Measured at-rest global position confirmed dlat ≈ 1.83e-5° ≈
> **2.03 m**, matching the spawn.

To command a follower to a *world* position, the coordinator converts:

```
follower_target (in follower frame) = leader_pos (in leader frame)
                                      + spacing − frame_offset
```

where `frame_offset` = follower origin relative to leader origin, in NED
`(2,0,0)` for the default spawn. The coordinator derives it from the
`spawn_poses` param (Gazebo ENU) via `gz_pose_to_ned()`. **If you change the
spawn poses in `start_sim_multi.sh`, update `spawn_poses` to match.**

Mission phases: `IDLE → TAKEOFF → FOLLOW → HOLD → LAND → DONE`.
`HOLD` (a fixed `hold_settle_sec` dwell after the leader reaches its final
waypoint) keeps the follower tracking so it settles on its offset **before**
`LAND` — without it the follower lands wherever it happened to be mid-chase.

Verified in a clean run: both climb to exactly −2.0 m, follower holds a stable
2.0 m offset through a 4-waypoint square (altitude delta 0.00–0.06 m), and both
land at their own origins. Run it with `./start_sim_multi.sh --swarm`.

---

## 7. Quick verification commands

```bash
# What's listening (host network — container shares this)
ss -ulnp | grep -E '8888|14550|14580'      # UDP listeners
ss -tlnp | grep -E '4560|5760'             # TCP listeners

# PX4 topics visible to ROS 2
ros2 topic list | grep fmu

# Is QGC getting MAVLink? (run while a sim is up)
python3 - <<'PY'
import socket,time
s=socket.socket(socket.AF_INET,socket.SOCK_DGRAM);s.bind(("0.0.0.0",14550));s.settimeout(8)
t=time.time();n=0
while time.time()-t<8:
    try:
        d,_=s.recvfrom(4096)
        if d[:1] in (b'\xfe',b'\xfd'): n+=1
    except socket.timeout: break
print(f"{n} MAVLink frames on 14550")
PY
```

---

## Change log

| Date | Milestone | Change |
|---|---|---|
| 2026-10-15 | M1 | Initial capture. PX4 arming fix (NAV_DLL_ACT=0), v3 DDS client, ArduPilot sim option, QGC installed. |
| 2026-10-15 | M3 | Two-drone model verified. Corrected: MAV_SYS_ID IS auto-offset (rcS:134); one shared XRCE agent on 8888; added GZ_IP=127.0.0.1 + BEST_EFFORT QoS requirements. |
| 2026-10-15 | M4 | Leader-follower swarm_coordinator (centralized, through the M2 service seam). Fixed offboard nav_state 20→14. Added HOLD settle phase + `--swarm` flag. Documented per-drone local frames + frame_offset. |
| 2026-11-26 | M4 | Pinned XRCE-DDS agent to **v2.4.3** (protocol v2, matching Fast DDS 2.14 on Jazzy) and removed the stale `UXRCE_DDS_CLIENT_USE_DDS_V3` board setting. Subscribed to the versioned `vehicle_status_v4` topic (PX4 publishes no unsuffixed status topic), so armed/offboard now update. `sim.sh trigger` publishes once instead of forever. Two-drone mission re-verified headless + GUI (TAKEOFF→FOLLOW→HOLD→LAND→DONE). |
| 2026-11-26 | M4 | `leader_speed` (default 1.0 m/s) slew-limits the leader setpoint; followers track the commanded position. Previously the leader sprinted to each waypoint while the follower chased its measured position and the two **collided mid-air** (0.08 m separation) in the default square. Re-run now keeps spacing in 1.85–2.10 m (avg 1.99 m). |
