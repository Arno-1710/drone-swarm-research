# MARL Environment & ROS 2 Parity Specification

Derived directly from:
- [`marl_env/env.py`](../marl_env/env.py)
- [`marl_env/comm.py`](../marl_env/comm.py)
- [`marl_env/grid_map.py`](../marl_env/grid_map.py)
- [`marl_env/config.py`](../marl_env/config.py)
- [`ros2_ws/src/swarm_control/swarm_control/frames.py`](../ros2_ws/src/swarm_control/swarm_control/frames.py)
- [`ros2_ws/src/swarm_control/swarm_control/network_monitor.py`](../ros2_ws/src/swarm_control/swarm_control/network_monitor.py)
- [`ros2_ws/src/swarm_control/swarm_control/exploration_map.py`](../ros2_ws/src/swarm_control/swarm_control/exploration_map.py)

Machine-readable companion: [`marl_env_spec.json`](marl_env_spec.json).

---

## 1. Coordinate Frames & Grid Conventions

- **World operating frame (`world_ned`)**: `(North, East, Down)` in metres (`d = -alt_m`).
- **ROS / Gazebo `map` frame (ENU)**: `(East, North, Up)`.
  - `gz_pose_to_ned(gx, gy, gz) = (gy, gx, -gz)`
  - `world_ned_to_map_enu(n, e, d) = (e, n, -d)`
- **Grid layout** (default `width_m = 40.0`, `height_m = 40.0`, `resolution_m = 0.5`):
  - `cols = round(width_m / resolution_m) = 80`, `rows = round(height_m / resolution_m) = 80`
  - `origin_x = -width_m / 2.0 = -20.0` (ENU East), `origin_y = -height_m / 2.0 = -20.0` (ENU North)
  - Cell encoding: `UNKNOWN = -1`, `FREE = 0`, `OBSTACLE = 100`.
  - Default deterministic ENU spawn poses (`spacing_m = 2.0`): `[( (i // 2) * 2.0, (i % 2) * 2.0, 0.0 ) for i in range(n_uav)]`.

---

## 2. Action Space Contract

| Mode | Space | Meaning |
|---|---|---|
| Discrete (`continuous_actions=False`, default) | `Discrete(9)` | Index `0..8` into `DISCRETE_DELTAS_NE`, scaled by `step_size_m` (`1.0` m) |
| Continuous (`continuous_actions=True`) | `Box(-1.0, 1.0, shape=(2,), float32)` | `(dN, dE)` clipped to unit circle norm `<= 1.0`, scaled by `step_size_m` |

### `DISCRETE_DELTAS_NE` (`_DIAG = 1 / sqrt(2)`)

| Index | Direction | `(dN, dE)` |
|---:|---|---|
| `0` | `HOLD` | `(0.0, 0.0)` |
| `1` | `North` | `(1.0, 0.0)` |
| `2` | `NE` | `(_DIAG, _DIAG)` |
| `3` | `East` | `(0.0, 1.0)` |
| `4` | `SE` | `(-_DIAG, _DIAG)` |
| `5` | `South` | `(-1.0, 0.0)` |
| `6` | `SW` | `(-_DIAG, -_DIAG)` |
| `7` | `West` | `(0.0, -1.0)` |
| `8` | `NW` | `(_DIAG, -_DIAG)` |

---

## 3. Observation Space Contract (`Dict`)

Let `p = obs_patch_size` (default `15`, odd) and `n_other = max(1, n_uav - 1)`. All arrays are `float32`.

| Key | Shape | Range | Construction |
|---|---|---|---|
| `pose_ned` | `(3,)` | `[-1.5, 1.5]` | `[pos_n / (height_m / 2), pos_e / (width_m / 2), pos_d / (cruise_alt_m * 2)]` |
| `local_map` | `(3, p, p)` | `[0.0, 1.0]` | Egocentric patch from UAV's own `belief_grid`: ch `0` = `FREE`, ch `1` = `OBSTACLE` or out-of-bounds, ch `2` = 4-adjacent frontiers |
| `frontier_radar` | `(11,)` | `[-1.0, 1.0]` | `[0..7]` normalized inverse-distance-weighted frontier density in 8 compass sectors (`N, NE, E, SE, S, SW, W, NW`); `[8..9]` unit `(dN, dE)` to nearest frontier (`0, 0` if none); `[10]` `clip(d_min / hypot(width_m, height_m), 0, 1)` (`1.0` if none) |
| `comm_state` | `(6,)` | `[-1.0, 1.0]` | `[reachable_to_gcs (0/1), min_neighbor_dist_norm, connected_neighbors / n_other, hop_norm, avg_pdr, est_latency_norm]` |
| `neighbor_rel` | `(n_other, 4)` | `[-2.0, 2.0]` | For each other UAV `j` (sorted by ID): if connected `[clip(dN / comm_range, -2, 2), clip(dE / comm_range, -2, 2), 1.0, clip((rssi - rssi_thresh) / 40, -1, 1)]`, else `[0, 0, 0, 0]` |
| `action_mask` | `(9,)` | `{0.0, 1.0}` | `1.0` if action is valid; for `1..8`, `0.0` if candidate `(pos + delta * step_size_m)` is out-of-bounds or within `ceil((collision_radius_m * 0.5) / res)` cells of a known `OBSTACLE` in UAV's own `belief_grid` |

---

## 4. RF Communication Model Parity (`CommModel` vs `NetworkMonitor`)

- **Distance**: 3D Euclidean `dist = ||p1 - p2||_2`, `d_eff = max(dist, 1.0)`.
- **Path loss & RSSI**:
  - `path_loss = 40.0 + 10.0 * path_loss_exp * log10(d_eff) + obstacle_hits * obstacle_attenuation_db`
  - (`NetworkMonitor` uses `obstacle_attenuation_db = 0.0`.)
  - `rssi_dbm = tx_power_dbm - path_loss`
- **Connectivity & PDR**:
  - `connected = (dist <= comm_range_m) and (rssi_dbm >= rssi_threshold_dbm)`
  - If `dist <= comm_range_m * 1.25`: `pdr = 1 / (1 + exp(-(rssi_dbm - rssi_threshold_dbm) / 3.0))` (clamped exponent in `[-40, 40]` in `CommModel`), else `0.0`.
- **Multi-hop Graph**: BFS from GCS node `0` over active undirected edges gives `hop_counts` and `gcs_reachable`.
