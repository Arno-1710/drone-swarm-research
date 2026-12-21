# WTA-LAB — Swarm Simulation Management Guide

> Target stack: **PX4 SITL + Gazebo Harmonic + QGroundControl**, Linux host (your `/home/os/drone-sim` setup).
> Scope: 1 leader + 1–4 followers, formation flight, path-memory return-home, and **controlled blackout drills** (GNSS / C2 link / video).
> Verify version-specific values (ports, enum numbers) on your build before relying on them.

---

## 1. Process and port map

```
┌─────────────────────────────────────────────── Linux host ──────────────────────────────────────────────┐
│                                                                                                         │
│  gz sim (server + GUI)  ◄── poses/sensors ──►  px4 -i 0  (leader,  MAV_SYS_ID=1)  ──┐                  │
│         ▲                                      px4 -i 1  (follower, MAV_SYS_ID=2)  ──┤ MAVLink UDP      │
│         │                                      px4 -i 2  (follower, MAV_SYS_ID=3)  ──┤ (localhost)      │
│         └──── PX4 gz bridge ───────────────────────────────────────────────────────┘                  │
│                                                                                       ▼                 │
│                                                                          QGC listening on UDP 14550     │
│                                                                          (separates vehicles by sysid)  │
│                                                                                                         │
│  optional: uXRCE-DDS agent :8888  ──►  ROS 2 topics /px4_<id>/fmu/...                                   │
└─────────────────────────────────────────────────────────────────────────────────────────────────────────┘
```

| Component | Instance `i` | Typical port/value | Notes |
|---|---|---|---|
| PX4 SITL | 0..N-1 | TCP `4560+i` | Simulator protocol |
| PX4 SITL | 0..N-1 | UDP `14540+i` | Offboard (MAVSDK) |
| PX4 SITL | 0..N-1 | UDP `14580+i` | Onboard/companion link |
| PX4 SITL | 0..N-1 | `MAV_SYS_ID = i+1` | This is what QGC uses to tell vehicles apart |
| QGC | — | UDP `14550` | Listens; all instances may stream to it |
| Gazebo transport | — | `11345` | `gz` default; confirm with `gz topic -l` |
| uXRCE-DDS agent | — | `8888` | Only if using ROS 2 |

Check what is actually open at any time:

```bash
ss -ulnp | grep -E '145(40|50|80)|8888'
ss -tlnp | grep -E '456[0-9]|1134[0-9]'
```

---

## 2. Launching the fleet

### 2.1 Single drone (baseline)

```bash
cd ~/PX4-Autopilot
make px4_sitl gz_x500          # instance 0, Gazebo server starts automatically
```

### 2.2 Multiple drones (documented PX4 method)

Build once, then start each vehicle in its own terminal. Only the **first** instance may start the Gazebo server; the rest attach with `PX4_GZ_STANDALONE=1`.

```bash
cd ~/PX4-Autopilot

# Terminal 1 — leader, also starts Gazebo
PX4_SYS_AUTOSTART=4001 PX4_SIM_MODEL=gz_x500 \
  ./build/px4_sitl_default/bin/px4 -i 1

# Terminal 2 — follower, attaches to running server
PX4_GZ_STANDALONE=1 PX4_SYS_AUTOSTART=4001 PX4_SIM_MODEL=gz_x500 \
  PX4_GZ_MODEL_POSE="0,2" \
  ./build/px4_sitl_default/bin/px4 -i 2

# Terminal 3 — follower
PX4_GZ_STANDALONE=1 PX4_SYS_AUTOSTART=4001 PX4_SIM_MODEL=gz_x500 \
  PX4_GZ_MODEL_POSE="0,-2" \
  ./build/px4_sitl_default/bin/px4 -i 3
```

`PX4_GZ_MODEL_POSE` takes `"x,y"` spawn offsets so the models do not overlap at the origin. Instance numbers must be unique.

### 2.3 Wrapper pattern for `sim.sh`

Keep one declarative fleet file and one launcher. Example fleet definition:

```bash
# ~/drone-sim/fleet.conf
# role   instance  airframe  model     pose
leader    1         4001      gz_x500   0,0
follower  2         4001      gz_x500   0,2
follower  3         4001      gz_x500   0,-2
follower  4         4001      gz_x500   2,2
follower  5         4001      gz_x500   2,-2
```

Launcher skeleton (`sim.sh`):

```bash
#!/usr/bin/env bash
set -euo pipefail

PX4_DIR="${PX4_DIR:-$HOME/PX4-Autopilot}"
BUILD="$PX4_DIR/build/px4_sitl_default"
BIN="$BUILD/bin/px4"
FLEET="${FLEET:-$HOME/drone-sim/fleet.conf}"
LOGDIR="${LOGDIR:-$HOME/drone-sim/runs/$(date +%Y%m%d-%H%M%S)}"
mkdir -p "$LOGDIR"

first=1
while read -r role inst airframe model pose; do
  [ -z "${role:-}" ] && continue
  [[ "$role" == \#* ]] && continue

  envs=(
    "PX4_SYS_AUTOSTART=$airframe"
    "PX4_SIM_MODEL=$model"
    "PX4_GZ_MODEL_POSE=$pose"
  )
  # first vehicle owns the gz server; the rest attach
  if [ "$first" -eq 1 ]; then
    first=0
  else
    envs+=("PX4_GZ_STANDALONE=1")
  fi

  # one log file per vehicle, one process per terminal
  env "${envs[@]}" "$BIN" -i "$inst" \
      >"$LOGDIR/px4_${inst}_${role}.log" 2>&1 &

  sleep 2   # stagger startup; avoids gz spawn races
done < "$FLEET"

echo "Fleet up. Logs: $LOGDIR"
echo "QGC should list vehicles named by MAV_SYS_ID (leader=1)."
```

Design rules that save pain:

- **Stagger launches** (1–2 s). Parallel spawns race in Gazebo and can attach the wrong model.
- **One process per vehicle**, never multiplexed into one terminal.
- **One log file per vehicle**, timestamped run directory.
- Keep **instance → sysid → role** in a single table and generate params from it.

### 2.4 Shutdown and reset

```bash
# clean shutdown
pkill -f 'bin/px4' || true
pkill -f 'gz sim' || true
pkill -f QGroundControl || true

# verify nothing is left holding ports
ss -ulnp | grep -E '145(40|50|80)' || echo "ports clear"
```

Never start a second Gazebo server "just in case"; duplicate servers are the most common cause of "my drone spawned in the wrong world".

---

## 3. QGroundControl with several vehicles

1. Start QGC **before** or **after** the fleet — auto-connect on UDP 14550 works either way.
2. All instances stream into the same GCS port; QGC separates them by **MAV_SYS_ID**.
3. Use the **vehicle selector** (top-left of Fly view) to switch which vehicle is "current". The map shows all connected vehicles.
4. Set parameters **per vehicle** — QGC's parameter editor applies to the currently selected vehicle only. That is exactly what you want for failover/failsafe tuning.
5. Useful checks:
   - Application Settings → **MAVLink Inspector**: confirm heartbeats from each sysid.
   - Vehicle Setup → **Parameters**: `MAV_SYS_ID` should differ per drone.
   - If a vehicle does not appear, add a manual **UDP link** with the matching local port.

If you run QGC on a different machine, point the fleet's MAVLink GCS endpoint at that host instead of localhost; confirm with `mavlink status` in the PX4 console.

---

## 4. Fleet baseline parameters

Apply to **all** vehicles first, then leader-specific overrides. Use QGC (selected vehicle) or a MAVLink shell/`param set`.

```bash
# safety / failsafes (names; confirm enum values in QGC)
param set COM_DL_LOSS_T   10     # data-link loss timeout [s]
param set NAV_DLL_ACT     2      # 2 = Return (verify enum)
param set COM_RC_LOSS_T   0.5
param set NAV_RCL_ACT     2      # Return
param set COM_GNSSLOSS_ACT 1     # 1 = Return (verify enum)
param set EKF2_NOAID_TOUT 20     # coast time without aiding [s] – tune carefully
param set RTL_RETURN_ALT  20
param set RTL_LAND_DELAY  5

# identity / behaviour
param set MAV_SYS_ID      2      # must match instance+1
param set MPC_XY_VEL_MAX  5      # formation speed limit [m/s]
param set MPC_Z_VEL_MAX_UP 2
```

Leader-only:

```bash
param set COM_GNSSLOSS_ACT 1     # return rather than land
param set COM_POS_FS_ACT   0     # descend if position failsafe triggers
```

Followers: same failsafe policy, but formation logic should detect leader loss and hold (not scatter).

> **Remember:** PX4 Return needs a position estimate. Once GNSS is truly gone and EKF2 has coasted past `EKF2_NOAID_TOUT`, the autopilot cannot fly a global RTL. Your path-memory layer must take over *before* that point or accept a controlled descent.

---

## 5. Formation control (2–5 drones)

### 5.1 Geometry

```
V formation                     Line abreast                 Grid
      L                               F1  L  F2               F1  F2
    F1  F2                            (spacing d)             L
  F3      F4                                                   F3  F4
```

Slot for follower `i`: body-frame offset `(dx_i, dy_i)` rotated by the leader's yaw and added to the leader's local position.

### 5.2 Leader–follower loop (conceptual)

```python
# 10–20 Hz, on local NED setpoints (MAVSDK Offboard or ROS 2)
leader_p, leader_v, leader_yaw = get_leader_state()

for i, follower in enumerate(followers):
    off_n, off_e = rotate_body_offset(*offsets[i], leader_yaw)
    target = leader_p + (off_n, off_e, 0)
    # rate-limit + soft separation from other followers
    follower.set_position_ned(target, leader_v)
```

Rules that prevent oscillation:

- Rate-limit setpoints; never send raw 50 Hz jumps.
- Clamp follower speed to `MPC_XY_VEL_MAX`.
- Add a minimum-separation term (repulsion) so slots that collapse do not cause contact.
- Detect **leader loss** (heartbeat/leader-state timeout) and switch to `HOLD` + leader election before anything else.

### 5.3 Path memory (the WTA-LAB feature)

Recorder (while healthy):

```python
# 5–10 Hz
row = (t, x, y, z, yaw, gps_fix, link_ok)
breadcrumbs.append(row)      # ring buffer; also CSV/rosbag for analysis
```

Return logic (on blackout trigger):

1. Freeze the buffer; mark the last known-good home.
2. Switch to offboard velocity control (`SET_POSITION_TARGET_LOCAL_NED`, local frame).
3. Replay breadcrumbs in reverse at reduced speed; altitude held from barometer.
4. Confidence gate: if EKF2 innovation / battery / attitude error exceeds limits → hold and scan, then land.
5. Within ~2 m of home: precision land.

This is exactly the experiment to demo. Keep the recorder and the replayer as separate, testable modules.

---

## 6. Blackout drills (simulation only)

> All of the following is done on the simulated fleet. Do not attempt on real aircraft or spectrum without authorization.

### 6.1 C2 / telemetry link loss — deterministic method

In the target vehicle's PX4 console (the terminal running `px4 -i N`), use the MAVLink module:

```
px4> mavlink status
px4> mavlink stop-all        # stops MAVLink links for this instance only
```

PX4 then stops receiving the GCS heartbeat and triggers the data-link failsafe after `COM_DL_LOSS_T`. Recover with:

```
px4> mavlink start -x -u 14550 -r 4000000 -f   # or restart the instance
```

If your PX4 build lacks `stop-all`, run `mavlink help` and use the per-link stop command it lists.

### 6.2 Hard network partition (iptables) — affects the whole host

```bash
# add a labelled rule
sudo iptables -I INPUT -p udp --dport 14550 -m comment --comment wta-blackout -j DROP
# rollback
sudo iptables -D INPUT -p udp --dport 14550 -m comment --comment wta-blackout -j DROP
```

This cuts **all** vehicles' GCS traffic, so use it for "whole fleet loses the pilot" scenarios. For per-vehicle cuts, prefer `mavlink stop-all` (6.1) or run vehicles in separate network namespaces.

### 6.3 GNSS loss

Pick one, in order of reliability:

1. **No-GPS world/model variant** (most reliable): copy the model/world, remove the GPS sensor plugin, launch that variant for the drill. This guarantees no position aiding from the start.
2. **EKF ignores GPS** (runtime, EKF perspective):
   ```
   param set EKF2_GPS_CTRL 0     # do not fuse GPS
   ```
   Note: the GPS driver may still report a fix, so `COM_GNSSLOSS_ACT` might not fire. Use this to test your *navigation* layer, not PX4's GNSS detector.
3. **Disable the sensor entity at runtime** if your Gazebo version exposes it — discover first:
   ```bash
   gz service -l | grep -i -E 'disable|enable'
   ```
   Only script this if the service exists and the entity name is confirmed with `gz topic -l` / `gz model` listings.

Record which method you used in the run notes; results are not comparable across methods.

### 6.4 Video loss

- If video is bridged through `ros_gz_bridge`, kill that bridge process (or its ROS 2 node).
- If GStreamer is used, kill the sender pipeline.
- If QGC shows the feed directly from Gazebo topics, stop/pause the camera sensor in Gazebo.

Verify in QGC that the PIP/source goes black **while telemetry continues** — that separates "video loss" from "link loss" in your report.

### 6.5 Combined blackout (the WTA-LAB demo)

```bash
# suggested order, with timestamps written to the run log
# t+0    leader begins mission, recorder active
# t+20   disable GPS method (6.3)
# t+25   mavlink stop-all on leader (6.1)
# t+27   kill video bridge (6.4)
# t+28   leader's resilience layer must trigger return
```

Log the exact trigger time. Your headline metric — **detection latency** — is the gap between injected failure and the first return command.

---

## 7. Observability and data capture

| Source | What you get | Command / location |
|---|---|---|
| PX4 ULog | Full flight log per vehicle | `build/px4_sitl_default/rootfs/log/<date>/` |
| `pyulog` | Plot/analyze ULog | `pip install pyulog`; `ulog_info`, `ulog_messages` |
| QGC Analyze | Quick plots, MAVLink inspector | QGC → Analyze |
| ROS 2 | Live topics per namespace | `ros2 topic hz /px4_1/fmu/out/vehicle_local_position` |
| rosbag2 | Recorded multi-topic data | `ros2 bag record -a` (watch disk) |
| Gazebo | RTF, topic list, poses | `gz stats`, `gz topic -l` |
| Custom CSV | Breadcrumbs, events, link state | your recorder |

Recommended run CSV schema:

```csv
t,vehicle_id,role,x,y,z,yaw,mode,gps_fix,link_ok,camera_ok,event
```

Keep a `runs/<timestamp>/meta.json` with: git commit, world file, fleet.conf, PX4/Gazebo/QGC versions, GPU, and the exact fault-injection method.

---

## 8. Performance and scaling

- **Check real-time factor first:** `gz stats`. Below ~0.9, results are not time-accurate.
- **Headless runs** for repeatability: start Gazebo without the GUI (`HEADLESS=1` for PX4 wrappers, or `gz sim -s <world>` with a separate GUI only when needed).
- **Camera cost dominates.** Two 720p cameras at 30 Hz can cost more than five quadrotors. Lower resolution/framerate for fleet tests.
- **Render engine:** `PX4_GZ_SIM_RENDER_ENGINE=ogre2` with a real GPU; fall back to `ogre` + `LIBGL_ALWAYS_SOFTWARE=1` only for compatibility, not for performance.
- **Scale expectations:** 5 vehicles with one camera each is comfortable on a mid-range laptop with a discrete GPU; 10+ needs headless + reduced sensors; 20+ moves you toward lightweight simulators.
- Keep each PX4 instance on its own core where possible (`taskset -c` if needed).

---

## 9. Troubleshooting

| Symptom | Likely cause | Fix |
|---|---|---|
| Only one vehicle in QGC | Same `MAV_SYS_ID`, or only one instance launched | Check `param show MAV_SYS_ID` per vehicle; check `ss -ulnp` |
| Models spawn inside each other | Missing/duplicate `PX4_GZ_MODEL_POSE` | Unique `"x,y"` per instance |
| Second instance starts its own Gazebo | Forgot `PX4_GZ_STANDALONE=1` | Add it for every non-first instance |
| "Port already in use" | Orphaned PX4/Gazebo from a previous run | `pkill -f bin/px4; pkill -f 'gz sim'` |
| GPS never gets a fix | GPS sensor missing from model/world, or bridge not running | Check `gz topic -l | grep gps`; check PX4 `sensor_gps` |
| Data-link failsafe never fires | Failsafe disabled or timeout too long | `NAV_DLL_ACT`, `COM_DL_LOSS_T`; confirm with `mavlink status` |
| Return mode lands instead of returning | No valid position estimate (GNSS gone, EKF coast expired) | Expected — this is why the path-memory layer exists; check `EKF2_NOAID_TOUT` |
| Video black in QGC but telemetry fine | Camera bridge/GStreamer stopped | Check bridge process and gz camera topic |
| Simulation slower than real time | GPU/CPU saturation, too many cameras | Headless, lower resolution, fewer sensors |
| QGC very laggy with 5 vehicles | High telemetry rate on one host | Reduce stream rates; use MAVLink Inspector to confirm |

---

## 10. Run checklist

**Before a run**
- [ ] Git commit of world, fleet.conf, params, autonomy code
- [ ] `ss -ulnp` shows no orphan ports
- [ ] QGC sees all vehicles with distinct sysids
- [ ] Failsafe params confirmed on each vehicle
- [ ] Breadcrumb recorder writing to the run directory
- [ ] `gz stats` RTF ≥ 0.9

**During the run**
- [ ] Record injection timestamps
- [ ] Watch mode transitions (`vehicle_status` / QGC header)
- [ ] Confirm video state separately from link state

**After the run**
- [ ] ULogs copied into `runs/<timestamp>/`
- [ ] CSV/bag complete; no truncated files
- [ ] `meta.json` filled in
- [ ] One-line outcome logged (success / failure + reason)

---

## 11. Next steps

1. Wrap the launcher in `~/drone-sim/sim.sh` with `single | swarm | down | status` subcommands.
2. Add a `fleet.conf` and per-role parameter files.
3. Implement the breadcrumb recorder and reverse-replay node (MAVSDK or ROS 2).
4. Script the three loss methods and a combined `blackout` drill.
5. Run 10 trials, extract metrics, and publish the table in the README.
