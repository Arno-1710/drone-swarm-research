# Shared Collaboration Handoff (`agy` <-> `opencode`)

- **Research Title:** Communication-Aware Cooperative Exploration in Multi-UAV Swarms Using Reinforcement Learning
- **Mode:** Simulation-based (Ubuntu + Docker `drone-sim:jazzy` + ROS 2 Jazzy + PX4 SITL + Gazebo Harmonic)
- **Last Updated:** 2026-12-07

## Current Baseline State
- **Working Simulation Stack:**
  - `./sim.sh single` and `./sim.sh swarm` + `./sim.sh trigger` (2-UAV leader-follower over `drone_control`).
  - `ros2_ws/src/swarm_control` (`swarm_manager.py`, `network_monitor.py`, `experiment_logger.py`, `launch/swarm.launch.py`) and `drone_control_interfaces/msg/Mission.msg` exist as uncommitted/in-progress scaffolding for N-UAV `/uav_N/*` management and logging.
  - `visualizer.html` exists at repo root.
- **Dual-Agent Setup:**
  - Shared project rules in `AGENTS.md`.
  - Shared workspace skill in `.agents/skills/drone-marl-sim/SKILL.md`.
  - Global cooperation skill `dual-agent-collab` and bidirectional MCP bridges (`opencode-bridge` <-> `antigravity-bridge`).

## Recommended Research & Implementation Roadmap
1. **Communication & Exploration Simulation Model (Headless MARL Env):**
   - Build a fast Gymnasium/PettingZoo-compatible multi-UAV exploration environment with occupancy/frontier maps, limited sensing radius, and explicit wireless communication constraints (distance/obstacle path loss, packet loss, bandwidth/range, intermittent connectivity, relay incentives).
2. **Communication-Aware MARL Training & Baselines:**
   - Implement baselines (e.g., decentralized frontier exploration, naive MAPPO without comm awareness) vs. communication-aware MARL (e.g., CTDE MAPPO / attention or GNN message-passing / connectivity-constrained reward shaping).
   - Log reproducible metrics: coverage %, exploration time, connectivity ratio / disconnection duration, message overhead, collision count.
3. **ROS 2 + Gazebo/PX4 Policy Deployment & Validation:**
   - Wire `swarm_control` (`swarm_manager`, `network_monitor` with simulated RSSI/link-drop model, `experiment_logger`) and `sim.sh` to run trained policies over `drone_control_interfaces` for 3+ UAVs in Gazebo Harmonic.

## Active Log
- `2026-12-06` (`agy`): Upgraded OpenCode to `1.19.6`, configured bidirectional MCP bridges (`opencode-bridge` and `antigravity-bridge`), shared skills, `AGENTS.md`, and this handoff file.
- `2026-12-06` (`opencode`, continuing `agy` session `d01fb6bb`): agy hit quota mid-`colcon build`.
  - **Fixed `--research` fall-through** `docker/start_sim_multi.sh:168-182`: research branch now `ros2 launch … || true; wait; cleanup; exit 0`; `set -e`-safe; no spurious `/drone1`,`/drone2` + `until` after `wait`.
  - **Reconciled frames**: `~/position`=`world_ned`; `~/goto` + `GoTo` service=**local NED**; `Mission.TYPE_GOTO` frame-aware via `header.frame_id` (`world_ned`→subtract `_origin_ned`; `local_ned`/`""`→local); `TYPE_RETURN_HOME`=local home; `Mission.msg` comment corrected (field order preserved); `swarm_manager.assign_mission(...,frame_id)` + `/swarm_manager/command` `frame_id`.
  - **Clean rebuild**: `rm -rf build install log && colcon build` in `drone-sim` → 4 packages. (Symlink `px4_msgs` conflict clears only with a clean `install/`.)
  - **Verified `./sim.sh research`** (N_UAV=3, walls, `gz_x500`, `HEADLESS=1`): no fall-through; `/uav_1..3/{position,status,mission}`,`/map`,`/swarm/network_state`,`/swarm/coverage`; `network_monitor uav_N OK gcs_reachable=[1,2,3]`; `battery_pct≈100→80`; **e2e `swarm_manager {"action":"takeoff"...}` → `armed=true offboard=true` → `/swarm/coverage` 0→4.49**; `land` published; torn down.
  - **Notes**: `sim.sh research` `run_container` `docker rm -f` + recreate (host mount keeps `ros2_ws/install`); **does NOT forward `HEADLESS`**; `start_sim_multi.sh` runs `colcon build` internally; stale `ros2 daemon`/zombie `px4` cleared with `ros2 daemon stop` + `pkill`. `set -eo pipefail`. (Simulation torn down.)
- `2026-12-06` (`agy`, Phase 1 + Phase 2 execution):
  - **Phase 1 verified (11/11 PASS)** in headless 3-UAV Gazebo (`N_UAV=3`, `walls`, `gz_x500`, `HEADLESS=1`):
    - Confirmed `/uav_1..3/position` (`world_ned`) and `/uav_1..3/status` (`local_ned`) with origins `(0,0,0)`, `(2,0,0)`, `(0,2,0)`.
    - Verified `uav_2` takeoff (`armed=True, offboard=True`), `Mission.TYPE_GOTO` (`frame_id=world_ned` `(3,0,-2)` → local target `(1,0,-2)`), `Mission.TYPE_GOTO` (`frame_id=local_ned` `(0,1,-2)` → local target `(0,1,-2)`), `GoTo` service `/uav_2/drone_server/goto` (`(1,1,-2)` → local target `(1,1,-2)`), `TYPE_RETURN_HOME` (→ local `(0,0,-2)`), `TYPE_LAND`, and `/swarm/network_state` (`fully_connected=True`, `gcs_reachable=[1,2,3]`). Torn down cleanly via `./sim.sh down`.
  - **Phase 2 built — Headless Communication-Aware MARL Environment (`marl_env/`)**:
    - Pure-Python/NumPy package at repo root (`pyproject.toml`, `marl_env/{config,comm,grid_map,env,baselines}.py`), decoupled from Gazebo/ROS 2 with optional `gymnasium`/`pettingzoo` space compatibility.
    - Mirrors `swarm_control` (`frames.py`, `network_monitor.py`, `exploration_map.py`): `world_ned`↔ENU parity, log-distance RSSI + obstacle attenuation + logistic PDR + multi-hop BFS + relay-bridge detection, SDF & procedural obstacle loading, per-UAV belief maps synced over active links with bandwidth budgets, and reproducible metrics (`coverage_pct`, `gcs_coverage_pct`, `connectivity_ratio`, `full_connectivity_ratio`, `disconnection_steps`, `messages_sent/delivered`, `collisions`).
    - Verified with `PYTHONPATH=. pytest -v tests/test_marl_env.py` (**6/6 passed in 0.41s**).
    - 5-episode benchmark (3 UAVs, 36×36m, `comm_range=14m`, 6 obstacles, stochastic PDR, ~1,900–2,300 steps/s):
      - `Random`: cov 33.5%, gcs_cov 33.5%, conn 1.000, coll 8.6
      - `Frontier (naive)`: cov 93.7%, gcs_cov 92.9%, conn 0.590, full_conn 0.406, coll 15.2
      - `Frontier (comm-aware)`: cov 80.6%, gcs_cov 80.5%, conn 0.757, full_conn 0.619, coll 3.2
  - **Next step**: Roadmap #2 — implement communication-aware MARL training (CTDE MAPPO / attention or GNN message passing + connectivity/relay shaping) vs naive MAPPO and frontier baselines, plus reproducible experiment runner & plots.
- `2026-12-06` (`agy`, Gazebo world selector & launcher polish):
  - Upgraded `sim.sh` and `docker/start_sim.sh` to support all **14 built-in PX4 Gazebo worlds** (`aruco`, `baylands`, `default`, `forest`, `frictionless`, `kth_marinarium`, `kthspacelab`, `lawn`, `moving_platform`, `ridge`, `rover`, `underwater`, `walls`, `windy`):
    - `./sim.sh worlds` lists all worlds; `./sim.sh research [world] [n_uav]`, `./sim.sh single [world]`, `./sim.sh swarm [world]` validate world names and forward `HEADLESS`, `N_UAV`, `PX4_GZ_WORLD`, and `PX4_SIM_MODEL`.
    - Added swarm control shortcuts: `./sim.sh takeoff [alt] [id]`, `./sim.sh goto <id> <n> <e> <d> [frame]`, `./sim.sh hold [id]`, `./sim.sh rtl [alt] [id]`, `./sim.sh land [id]`, `./sim.sh status`.
  - Verified `HEADLESS=1 ./sim.sh research baylands 2` → `./sim.sh status` (2 UAVs, `fully_connected=True`) → `./sim.sh takeoff 2.0` (`z=-1.95m`, `armed=True offboard=True`) → `./sim.sh land` → `./sim.sh down`.
- `2026-12-06` (`agy`, Heterogeneous Leader-Follower Airframes, Hexacopter Visual Fix & Desktop Launchers):
  - Updated `docker/start_sim_multi.sh` and `sim.sh` so both `./sim.sh research` and `./sim.sh swarm` default to `LEADER_MODEL=gz_hex_x` (`4022`, instance `0`) and `FOLLOWER_MODEL=gz_x500` (`4001`, instances `>=1`), with automatic PX4 instance EEPROM reset on model switch.
  - Fixed `/home/os/PX4-Autopilot/Tools/simulation/gz/models/hex_x/model.sdf`: replaced mismatched 4-arm `x500` chassis mesh (`NXP-HGD-CF.dae`) with a proper 6-arm carbon-fiber Hexacopter X frame connecting directly to `rotor_0..5` (`<1 mm` alignment), 6 `5010` motor bases/bells, dark carbon propellers, landing skids, and orange leader dome/front markers. Verified live in 3-UAV Gazebo (`walls`, `uav_1..3` online, `fully_connected=True`), then torn down cleanly via `./sim.sh down`.
  - Replaced stale Oct 16 Desktop shortcuts with 6 one-click launchers (`Gazebo Drone Sim` with all 14 worlds, `Swarm Flight Deck`, `MARL Results & Benchmarks`, `Drone Sim Visualizer`, `QGroundControl`, `Stop Drone Sim`) backed by `scripts/desktop_launcher.sh`, `scripts/run_benchmark.py`, and `scripts/desktop/*.desktop`.
  - **Next Session Resume Point (Week 8 → Week 9):**
    1. Quick Week 5 patch: add explicit message latency/delay queue to `marl_env/comm.py` & `marl_env/env.py` (to match subtitle *"Network Connectivity, Latency and Packet Loss"*).
    2. Week 9: implement PPO/MAPPO training pipeline (naive MAPPO vs. communication-aware MAPPO) and compare against `Random`, `Frontier (naive)`, and `Frontier (comm-aware)` across multi-seed scenarios, saving CSVs & plots to `results/`.
    3. Wire autonomous explorer/trained policy runner into `swarm_control` for Gazebo validation.
- `2026-12-07` (`agy`, Gazebo GPU/Ogre2 Fix, Hexacopter X FLU/FRD Frame Fix & 5 Project Research Maps):
  - **Fixed Gazebo GUI rendering & timeouts (`sim.sh`, `docker/start_sim*.sh`, `docker/docker-compose.yml`, `px4-rc.gzsim`):**
    - Enabled Intel hardware GPU acceleration (`/dev/dri` + `ogre2` on `Mesa Intel(R) Graphics (RPL-P)` OpenGL 4.6), removing forced `llvmpipe`/`ogre` (kept `SW_RENDER=1` fallback).
    - Persisted Gazebo Fuel cache to `$HOME/.gz/fuel:/root/.gz/fuel:rw` (preserving 426 MB `baylands` + `coast water` cache), replaced blind `sleep 12` with dynamic `/world/<w>/scene/info` readiness polling, increased `px4-rc.gzsim` timeout to `PX4_GZ_WAIT_ATTEMPTS:-120`, and fixed `XDG_RUNTIME_DIR=/tmp/runtime-root` Qt ownership warning.
  - **Fixed Hexacopter X frame (`PX4-Autopilot/Tools/simulation/gz/models/hex_x/model.sdf`, `4022_gz_hex_x`):**
    - Fixed inverted Y-axis on all 6 rotors/arms/motors (converted PX4 FRD `(PX, PY)` properly to Gazebo FLU `(PX, -PY)` with exact `0.433`/`0.25`/`0.50 m` hexagon geometry), updated inertia (`2.4 kg`, `ixx/iyy=0.048`, `izz=0.090`), added wide 4-strut landing gear + GPS mast, and auto-syncs `4022_gz_hex_x` & `px4-rc.gzsim` into `build/px4_sitl_default/etc/` with MD5-based EEPROM reset.
  - **Added 5 purpose-built research SDF maps (`worlds/*.sdf`):** `urban_blocks`, `disaster_sar`, `warehouse_corridors`, `comm_relay_canyon`, `open_field_obstacles` (all 40×40 m, offline, 1:1 `exploration_map` + `marl_env.GridMap` parity), wired into `sim.sh`, `scripts/desktop_launcher.sh`, and `tests/test_marl_env.py` (**7/7 pytest passed**).
  - **Verified live with hardware GPU GUI:** `urban_blocks` (`2s` world boot, `1764` obstacle cells, `hex_x_0` stable hover at `z=-2.49 m`, roll `-0.09°`, pitch `-0.03°`, flew cleanly to `world_ned=(4.98, 1.98, -2.49)`) and `baylands` (`4s` cached boot, full PBR grass/asphalt, all 3 drones spawned cleanly). Torn down cleanly via `./sim.sh down`.
- `2026-12-07` (`agy`, Week 5 Latency/Packet-Loss Patch + Week 9 CTDE MAPPO Pipeline & 5-World Benchmark):
  - **Committed prior verified GPU/hex_x/5-world work** (`d564f53`).
  - **Added explicit message latency/delay queue & packet-loss telemetry (`marl_env/{config,comm,env}.py`):**
    - Added `MessageDelayQueue` + `QueuedMessage`, hop-proportional latency (`base_latency_steps`, `latency_per_hop_steps`, `latency_jitter_steps`, `retransmit_delay_on_low_pdr`), stochastic dropped-link tracking (`dropped_edges`), and `mean_latency_steps` / `mean_latency_ms` / `messages_dropped` / `packet_delivery_ratio` / `pending_messages` metrics.
    - Extended decentralized per-UAV observations with `comm_state` (6-D, including normalized expected latency), `frontier_radar` (11-D, 8 compass sectors + nearest frontier vector from each UAV's own `belief_grid`), and `action_mask` (9-D local safety shield from own known obstacles).
  - **Set up `.venv` (Python 3.12 + `torch==2.15.0+cpu`, `gymnasium`, `matplotlib`, `pytest`) & built CTDE MAPPO (`marl_env/mappo.py`, `scripts/train_mappo.py`, `scripts/run_benchmark.py`, `tests/test_mappo.py`):**
    - Controlled ablation: `MAPPO (naive)` (exploration-only reward, `comm_state` & `neighbor_rel` zero-masked) vs. `MAPPO (comm-aware)` (full comm/relay/GCS-sync reward + `NeighborAttentionEncoder` + centralized global-state critic).
    - Trained both across all 5 project SDF worlds (`60` updates × `8` envs × `160` steps = `76.8k` env-steps / `230.4k` agent-steps per model); saved checkpoints (`results/checkpoints/mappo_{naive,comm_aware}.pt`, 460 KB each), CSVs (`results/mappo_*.csv`), and plots (`results/mappo_learning_curves.png`, `results/benchmark_comparison.png`, `results/world_breakdown.png`).
    - **5-Policy × 5-World × 5-Seed Benchmark Summary (`comm_range=14m`, 3 UAVs, 40×40m, stochastic PDR + 1-hop latency):**
      - `Random`: Cov 28.6%, GCS 27.8%, Conn 0.972, Lat 201.3ms, Coll 18.2, Rew 241.75
      - `Frontier (naive)`: Cov 90.0%, GCS 85.9%, Conn 0.535, Lat 221.6ms, Coll 0.4, Rew 690.74
      - `Frontier (comm-aware)`: Cov 71.3%, GCS 71.2%, Conn 0.844, Lat 242.5ms, Coll 33.2, Rew 578.57
      - `MAPPO (naive)`: Cov 80.0%, GCS 74.6%, Conn 0.372, Lat 216.8ms, Coll 88.3, Rew 371.48
      - `MAPPO (comm-aware)`: **Cov 93.1% (#1)**, **GCS 88.3% (#1)**, Conn 0.466, Lat 228.0ms, **Coll 0.7**, **Rew 698.99 (#1)** (notably 95.3% GCS coverage on `disaster_sar` vs. 58.6% Frontier naive, and 94.7% GCS / 0.657 Conn on `warehouse_corridors`).
    - Verified all **11/11 pytest tests pass** (`tests/test_marl_env.py` + `tests/test_mappo.py`).
  - **Next Session Resume Point (Week 10 — ROS 2 + Gazebo Policy Deployment & Multi-Seed Ablation):**
    1. Wire `MAPPOPolicy` (and `DecentralizedFrontierPolicy` baseline) into a ROS 2 `swarm_control` policy runner node (`ros2_ws/src/swarm_control/swarm_control/policy_runner.py`) publishing `Mission.TYPE_GOTO` (`world_ned`) over `/uav_N/mission` using `/map`, `/uav_N/position`, and `/swarm/network_state`.
    2. Validate trained `mappo_comm_aware.pt` live in 3-UAV Gazebo Harmonic on `urban_blocks` and `comm_relay_canyon`, logging full ROS 2 experiment metrics via `experiment_logger.py`.
    3. Optional thesis polish: run 3-seed training sweeps (200 updates) + connectivity-weight Pareto sweep (`w_connected` / `w_disconnected` / `w_relay`) for error-bar plots.
