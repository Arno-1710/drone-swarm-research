# PX4 + Gazebo Harmonic + ROS 2 — Step 1–3 Results & Design

Saved session details. **No existing uncommitted files were deleted/reset; nothing committed.**
Today's working date context: Ubuntu 26.04 host; PX4-Autopilot checkout; repo `/home/os/drone-sim`.

---

## Environment / inventory (verified)

| Component | State |
|---|---|
| OS | Ubuntu 26.04.1 LTS (Resolute Raccoon) |
| PX4 | SITL built; `/home/os/PX4-Autopilot`; `px4_sitl_default`; commit `49b856b5`; **`4001_gz_x500` has 1 pre-existing uncommitted change (preserved)** |
| Gazebo | **Harmonic** `gz-harmonic 1.0.0`, `gz-sim8 8.15.0`, **`gz sim` 8.15.0**; runs **inside Docker**, software rendering `ogre`+`llvmpipe`+`LIBGL_ALWAYS_SOFTWARE=1` |
| ROS 2 | **Jazzy** `ros-jazzy-ros-base 0.11.0`, Fast DDS, `ROS_DOMAIN_ID=0`, `px4_msgs`, inside Docker |
| Docker | 29.1.3; image `drone-sim:jazzy` (7.44 GB) + `osrf/ros:jazzy-desktop`; container `drone-sim`, `--network host --privileged`, `DISPLAY=:0`, X socket `/tmp/.X11-unix`, repo+PX4 mounted; `xhost +local:docker` |
| QGroundControl | **5.1.5** AppImage `/home/os/applications/QGroundControl.AppImage`, host, UDP 14550 |
| ArduPilot | SITL `ArduPilot-4.6.0-beta1-8902-ge8de77a805`, `/home/os/ardupilot` (separate; **not** used for this PX4 work) |
| Repo | `/home/os/drone-sim` `main…ahead 15`; `ros2_ws` (`drone_control`, `drone_control_interfaces`, `px4_msgs`, + added `swarm_control`); untracked `docs/QGROUNDCONTROL_GAZEBO_GUIDE.md`, `visualizer.html` |

**Naming / rcS facts (this PX4):**
- `ROMFS/px4fmu_common/init.d-posix/airframes/CMakeLists.txt` uses **`px4_add_romfs_files(...)`, `rg '^[0-9]+_gz'` returns nothing**; **`# [22000,22999] reserve`.**
- `PX4_SIMULATOR=gz`, `PX4_SIM_MODEL`, `PX4_SYS_AUTOSTART`, `PX4_GZ_WORLD`, `PX4_GZ_WORLDS`, `PX4_GZ_MODELS`.
- `rcS`: finds airframe by **filename `NNNN_${PX4_SIM_MODEL}`**; unknown model → `ERROR [init] Unknown model`.
- `px4-rc.gzsim`: **`MODEL_NAME=${PX4_SIM_MODEL#*gz_}`**; spawns `model://${PX4_GZ_MODELS}/${MODEL_NAME}/model.sdf`; `gz sim -r -s <world>.sdf`; `PX4_GZ_WORLD=…` → `${PX4_GZ_WORLDS}/${PX4_GZ_WORLD}.sdf`; **`gz sim` running already → `gazebo already running world`.**
- **`4001_gz_x500` `PX4_SIM_MODEL=x500`, NOT `gz_x500`.** make target `gz_x500`. `CA_ROTOR_COUNT 4`, `CA_AIRFRAME 0`, `SIM_GZ_EN 1`, `SIM_GZ_EC_FUNC1..4=101..104`, `NAV_DLL_ACT 0`, `MPC_THR_HOVER 0.6`, `EKF2_BCOEF_*`/`EKF2_MCOEF`. **`NAV_DLL_ACT 2→0` repo patch applied.**
- **`make px4_sitl gz_hex_x`** build+run; **`make px4_sitl_default`** build-only; **corrected target = `gz_hex_x`, not bare `make px4_sitl`.**
- Gazebo worlds `PX4-Autopilot/Tools/simulation/gz/worlds/`: `default.sdf`, **`baylands.sdf`**, `forest`, `lawn`, `ridge`, `aruco`, … ; `server.config` (PX4 sensor plugins; `use_units_gauss=false`). Models `…/gz/models/`: `x500`, `x500_base`, … ; **`model.name` ≠ PX4 model alias; `model://x500_base/meshes/…`.**
- **Stock `6001_hexa_x` `ROMFS/…/init.d/airframes/` (non-posix, NOT gz): `MAV_TYPE 13`, `CA_ROTOR_COUNT 6`; `CA_ROTORx_PX/PY` m0(0,.5) m1(0,-.5) m2(.43,-.25) m3(-.43,.25) m4(.43,.25) m5(-.43,-.25); KM only R0/R2/R5=-0.05, R1/R3/R4 unset→0.**
- `x500_base` `<sensor>` names `imu_sensor`/`air_pressure_sensor`/`magnetometer_sensor`/`navsat_sensor`, **inner `<imu>`,`<air_pressure>`,`<magnetometer>`, noise**, `update_rate`, `gz_frame_id`, body collisions. `x500` `<include model://x500_base>` + **`gz-sim-multicopter-motor-model-system`** + `MotorFailurePlugin`.
- Motor plugin params (x500): `motorNumber`, `turningDirection ccw/cw`, `jointName`, `linkName`, `momentConstant 0.016`, `motorConstant 8.54858e-06`, `maxRotVelocity 1000`, `rotorDragCoefficient 8.06428e-05`, `rollingMomentCoefficient 1e-06`, `rotorVelocitySlowdownSim 10`, `motorType velocity`, `commandSubTopic command/motor_speed`, `timeConstantUp/Down`.
- **KM↔spin:** `CA_ROTORx_KM +0.05↔ccw`, `-0.05↔cw`; **`SIM_GZ_EC_FUNCn=100+n+1`; `motorNumber=n`.**

---

## Step 1 — Connection understanding (verified)

```
Gazebo ↔ PX4   simulated physics: PX4 px4-gz_bridge; sensors→PX4, actuators→Gazebo
PX4 ↔ QGC      MAVLink/UDP; QGC 14550; telemetry + MAV_CMD_*
PX4 ↔ ROS 2    uXRCE-DDS; MicroXRCEAgent udp4 -p 8888; /fmu/{in,out} (px4_msgs); PX4 namespaced /uav_N/fmu/…
```

1. **Gazebo ↔ PX4** — `gz_x500`/`gz_hex_x`; `px4-gz_bridge`; `gz transport`; IMU/GPS/mag/baro↔motors. **`gz model -m <model>` z proof; `gz sdf -k`; sensor systems required.**
2. **PX4 ↔ QGC** — MAVLink; PX4 `mode Normal udp 18570→14550`, `Onboard 14580→14540`, `14280→14030`, `Gimbal 13030→13280`; QGC bound `0.0.0.0:14550`; `HEARTBEAT sys1 comp1 PX4 quad/hex`; `SYS_STATUS`,`GLOBAL_POSITION_INT`,`LOCAL_POSITION_NED`,`VFR_HUD`,`ATTITUDE`,`COMMAND_ACK`,`STATUSTEXT`; `MAV_CMD_COMPONENT_ARM_DISARM`,`MAV_CMD_NAV_TAKEOFF`,`MAV_CMD_NAV_LAND`,`MAV_CMD_DO_SET_MODE`,`MAV_CMD_DO_SET_PARAM`. **Verified arm→~5 m→land→auto-disarm** (+QGC ParamCache `1_1.v2`).
3. **PX4 ↔ ROS 2 uXRCE-DDS** — `px4_msgs`; `/fmu/out` `vehicle_attitude`,`vehicle_odometry`,`vehicle_local_position_v1`,`vehicle_global_position`,`vehicle_status_v4`,`battery_status_v1`,`sensor_combined`,`vehicle_land_detected`,`home_position_v2`,`failsafe_flags`,`vehicle_command_ack_v1`,… ; `/fmu/in` `vehicle_command`,`offboard_control_mode`,`trajectory_setpoint`,`vehicle_rates_setpoint`,`vehicle_attitude_setpoint_v1`,`vehicle_thrust_setpoint`,`vehicle_torque_setpoint`,`arming_check_reply_v1`,… ; `drone_control`; `ros2 topic echo --qos-reliability best_effort`.

**QoS gotcha:** PX4 `/fmu/out` = **`BEST_EFFORT`**; `RELIABLE` subscriber gets `incompatible QoS… RELIABILITY`, no data. `ros2` one-shot in fresh shell needs DDS discovery time. **`ros2 topic echo /fmu/out/vehicle_attitude` needs `--qos-reliability best_effort` + workspace sourced.**

**Honest:** `ros2 topic list` once flaky; `ros2 daemon`; **`drone-sim` container was observed recreated repeatedly (`df450→b3f6→6efe→…`) with sim not inside; cause unknown; repo untouched; sim restarted.** **Not pixel-verified Gazebo**; `/gui/screenshot` returned no file. My **`MAV_CMD_NAV_TAKEOFF`** lesson: **`param7 = NaN`** (not 0/5); arm-first; `commander takeoff` semantic = `NAV_TAKEOFF`(NaN)→arm; `MIS_TAKEOFF_ALT`; `COM_DISARM_PRFLT=0`; ignore own sysid-255 heartbeats; `target_component=1`; `COMMAND_ACK`; `PX4_ISFINITE`; `navigator` `rep->current.alt=cmd.param7`. **`MAV_CMD_NAV_LAND` ack + `Landing detected/Disarmed by landing`.**

---

## Step 2 — Namespaced swarm design + implementation

### Target tree
```
ROS 2 (ROS_DOMAIN_ID=0)
├── /uav_1  (drone_server; ns uav_1; PX4 sysid 1; XRCE ns uav_1)
│   ├── position   /uav_1/position   nav_msgs/Odometry
│   ├── status     /uav_1/status     drone_control_interfaces/DroneState
│   └── mission    /uav_1/mission    drone_control_interfaces/Mission
├── /uav_2 … /uav_3 …
├── /swarm_manager
├── /network_monitor
└── /experiment_logger
```

### PX4 per-UAV mapping
- `MAV_SYS_ID=1/2/3`, `PX4_GZ_MODEL_NAME`, `PX4_INSTANCE`, own SITL; `UXRCE_DDS_NS=uav_N` (`uxrce -n uav_N`; **name varies by PX4 version**) → `/uav_N/fmu/{in,out}`; one shared `MicroXRCEAgent`.
- Repo `drone_server` params **`namespace=uav_N`, `target_system=N`, `drone_id=N`**; `prefix=/uav_N/fmu`; **`drone_control_interfaces/DroneState` `/drone_control_server/state`→remap `/uav_N/status`.** repo `px4_interface` uses `PX4_TELEMETRY_QOS` best-effort; `/fmu/out/vehicle_status_v4`.
- PX4→ROS remap `/uav_N/fmu/out/vehicle_odometry→/uav_N/position`, `…vehicle_status_v4→/uav_N/status`, `…battery_status_v1→…`; ROS→PX4 `/uav_N/fmu/in/*`.
- **Repo has `start_sim_multi.sh`/`./sim.sh swarm` + `swarm_coordinator`.**

### Created package `swarm_control` (ament_python, **built 4 pkgs OK**)
- `/home/os/drone-sim/ros2_ws/src/swarm_control/`
- `swarm_manager` (`/swarm_manager`): subs `/uav_N/{position,status}`, pubs `/uav_N/mission`, `assign_mission()`, `n_uav=3`.
- `network_monitor` (`/network_monitor`): last-seen + `timeout_sec`, OK/STALE.
- `experiment_logger` (`/experiment_logger`): CSV `/uav_N/{position,status,mission}`; `log_file`; `ros2 bag record -a`.
- `launch/swarm.launch.py`: `PushRosNamespace`, `GroupAction`, per-UAV `drone_server` (`namespace`,`target_system`,`drone_id`,`state→status`), 3 globals. `ros2 launch swarm_control swarm.launch.py`. `n_uav` arg.
- `drone_control_interfaces` **`msg/Mission.msg`** (`drone_id`, `type` NONE/TAKEOFF/LAND/GOTO/HOLD/RETURN_HOME/CUSTOM, `target_ned`, `altitude_m`, `speed_mps`, `name`) + CMakeLists. `ros2 interface show …Mission`. 
- `ros2 pkg executables swarm_control`; `ros2 pkg list`; `colcon build`.
- **Preserved existing `drone_control`, `drone_control_interfaces`, `px4_msgs`, `4001_gz_x500`.**

### Honest caveats
- `/uav_N/position` `nav_msgs/Odometry` has **no producer in repo**; `drone_server` emits `DroneState` (`/uav_N/status`, `position_ned`); raw PX4 `VehicleOdometry` ≠ `nav_msgs/Odometry`. **`/uav_N/status` works; `/uav_N/position` needs a relay/adapter or remap.**
- **No 3-instance PX4 swarm runtime-verified.** `n_uav` not wired to `UAVS=[1,2,3]`; `mission` shown as topic (+ services `/uav_N/drone_control_server/{takeoff,land,arm,goto,move,hold}`). 

---

## Step 3 — `gz_hex_x` + `4022_gz_hex_x` (six-rotor X)

### Created
```
PX4-Autopilot/ROMFS/px4fmu_common/init.d-posix/airframes/4022_gz_hex_x
PX4-Autopilot/ROMFS/px4fmu_common/init.d-posix/airframes/CMakeLists.txt  (+4022_gz_hex_x)
PX4-Autopilot/Tools/simulation/gz/models/hex_x/model.config
PX4-Autopilot/Tools/simulation/gz/models/hex_x/model.sdf
```
- **ID 4022 verified unused.**
- `4022_gz_hex_x`: `. rc.mc_defaults`; `PX4_SIMULATOR=gz`; `PX4_GZ_WORLD=default`; `PX4_SIM_MODEL=hex_x`; `SIM_GZ_EN 1`; `CA_AIRFRAME 0`; **`MAV_TYPE 13` `CA_ROTOR_COUNT 6`**; `CA_ROTORx_PX/PY` (6001); `SIM_GZ_EC_FUNC1..6=101..106`; `MIN150/MAX1000`; `MPC_THR_HOVER 0.6`; `NAV_DLL_ACT 0`; `EKF2_*`.
- `hex_x`: **standalone** (not `<include x500_base>`, because x500_base has 4 quad rotors); **full `x500_base` body + sensors + collisions**; `model.name='hex_x'`; reuse `model://x500_base/meshes/…`; **6 rotors `rotor_0..5` + `rotor_i_joint`, pose=`(CA_ROTORx_PX,CA_ROTORx_PY,0.06)`; `motorNumber 0..5`; `turningDirection cw/ccw`; `momentConstant 0.016`, `motorConstant 8.54858e-06`, `maxRotVelocity 1000`, `rotorDragCoefficient 8.06428e-05`, `rollingMomentCoefficient 1e-06`, `rotorVelocitySlowdownSim 10`, `motorType velocity`, `commandSubTopic command/motor_speed`; +`MotorFailurePlugin`.** **Sensors need inner `<imu>`,`<air_pressure>`,`<magnetometer>`, noise + `update_rate`.**
- **Mapping table:** `m0→rotor_0_joint→0 … m5→rotor_5_joint→5`. KM↔spin ±0.05. **Explicit symmetric ±0.05 (differs from stock 6001 partial KM!).**
- `model.config sdf 1.9`.

### Build results
- `gz sdf -k hex_x/model.sdf` → **Valid**.
- **`make px4_sitl_default` → `px4` built, no errors.**
- `rg 4022 …CMakeLists.txt` → `4022_gz_hex_x`. 
- Corrected `PX4_SIM_MODEL=gz_hex_x` + `PX4_SYS_AUTOSTART=4022`. 

### Launch results — **honest; NOT fully a go**
```bash
# inside container; kill stray `gz sim` first
PX4_SYS_AUTOSTART=4022 PX4_SIM_MODEL=gz_hex_x PX4_GZ_WORLD=<world> \
PX4_GZ_SIM_RENDER_ENGINE=ogre GZ_SIM_RENDER_ENGINE=ogre \
LIBGL_ALWAYS_SOFTWARE=1 GALLIUM_DRIVER=llvmpipe \
make px4_sitl gz_hex_x
```
- **Worked:** `gz_bridge world … model hex_x_0`; camera follow `hex_x_0`; `hex_x_0` model; **`MAV_TYPE 13`**.
- **`PX4_GZ_WORLD=baylands` FAILS in this checkout.** `gz sim -s baylands.sdf`; `baylands.sdf` **no PX4 sensor systems / `use_units_gauss=false` / `server.config`** → `Gyro #0 STALE`, `BARO no barometer`, `MAG no magnetometer`, `Preflight Fail no valid barometer`; `gazebo already running world: baylands`. **Worked `PX4_GZ_WORLD=default`.** **For baylands:** add PX4 sensor plugins + `use_units_gauss=false` (+ `server.config`) and `pkill -f "gz sim"`. (User earlier asked baylands; not runnable as-is.)
- **On `default`:** **no STALE**, `home set`, no baro/mag errors; **`armed=true`, `MAV_CMD_NAV_TAKEOFF ack=0`, `throttle=100`.**
- **Flight NOT stable.** takeoff accepted but **altitude not sustained** (max ~0.74 m → tumbled/drifted `hex_x_0` to `(-10.6,18.0,0.06)`). **`MAV_CMD_NAV_LAND ack=0`.**
- **=> `4022` + `hex_x` builds + launches + telemetry + arm, but NOT confirmed flyable.**

### Verify before trusting flight
- `actuator_test` (PX4) / **QGC motor test**: each motor spins **correct direction** + **correct `motorNumber`.**
- **`CA_ROTORx_KM` vs Gazebo `turningDirection`; `CA_ROTORx_PX/PY` vs rotor pose; `SIM_GZ_EC_FUNCn`; `motorConstant`/`momentConstant`; total mass; `MPC_THR_HOVER`; `MAV_TYPE 13`; `CA_ROTOR_COUNT 6`.**
- **`commander takeoff` + stable hover** on `PX4_GZ_WORLD=default`; then retest `baylands`.
- Rotor ordering/spin/KM **not runtime-flight-verified**.

---

## Key fixes applied this session
- `CMakeLists` **`px4_add_romfs_files`** not `rg '^[0-9]+_gz'`; correct path **`ROMFS/…/init.d-posix/airframes/CMakeLists.txt`.**
- `PX4_SIM_MODEL=gz_hex_x`; `MODEL_NAME=${PX4_SIM_MODEL#*gz_}`→`hex_x`; `4022`; `make px4_sitl gz_hex_x`.
- `hex_x` **not** `<include x500_base>` (4 quad); `model.name='hex_x'`; **full sensors inner elements**; `gz sdf -k`.
- `PX4_GZ_WORLD` world + **PX4 sensor systems**; kill stale `gz sim`.
- **MAVLink:** `param7=NaN`; `COM_DISARM_PRFLT=0`; `MIS_TAKEOFF_ALT`; ignore own hb; `target_component=1`; `MAV_CMD_NAV_TAKEOFF`/`NAV_LAND`; `DO_SET_MODE`.
- **ROS 2 QoS best_effort**; `px4_msgs`; namespace `/uav_N`; `drone_server.namespace`; `state→status`; `Mission`; `swarm_control`.
- `NAV_DLL_ACT 0`; `ROS_DOMAIN_ID=0`; software rendering.

## What was NOT done / preserved
- **Nothing committed; no reset; no uncommitted repo files deleted.** `4001_gz_x500` unchanged. `NAV_DLL_ACT 2→0` repo-applied patch on `4001` (pre-existing patch logic). 
- **Step 3 user-paused**, then ran on explicit “Go”; **`baylands` + flight-stability issues reported honestly.**
- Sim **torn down / not currently running.** `drone-sim` container `drone-sim:jazzy`. 
- `COM_DISARM_PRFLT`/`MIS_TAKEOFF_ALT`/`COM_DISARM_LAND` runtime (not persisted). 
- Honest gaps listed above.

---

## Quick reference paths
- Repo `/home/os/drone-sim`; `ros2_ws/src/{drone_control,drone_control_interfaces,px4_msgs,swarm_control}`; `docker/`.
- PX4 `/home/os/PX4-Autopilot` (`Tools/simulation/gz/{models,worlds,server.config}`, `ROMFS/px4fmu_common/init.d-posix/airframes/{4001_gz_x500,4022_gz_hex_x,CMakeLists.txt}`, `ROMFS/…/init.d/airframes/6001_hexa_x`, `ROMFS/…/init.d-posix/{rcS,px4-rc.gzsim}`, `build/px4_sitl_default`).
- QGC `/home/os/applications/QGroundControl.AppImage`; `~/Documents/QGroundControl`; `~/.config/QGroundControl`.
- `sim.sh`, `setup.sh`, `docker/start_sim*.sh`, `./sim.sh single|swarm|ardupilot|down`.
- This guide saved to `/run/media/os/Shared1/Workspace/WTA-LAB/guides/`.
