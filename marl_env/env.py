"""Headless PettingZoo-style ParallelEnv & Gymnasium-style centralized wrapper
for Communication-Aware Cooperative Multi-UAV Exploration.

Design goals:
- Fast pure-NumPy stepping (hundreds to thousands of steps/sec, zero Gazebo/ROS dependency).
- Optional Gymnasium/PettingZoo space compatibility (uses gymnasium.spaces if installed,
  otherwise provides lightweight compatible Space classes).
- Exact coordinate & RF-link parity with swarm_control (frames.py, network_monitor.py,
  exploration_map.py) so learned policies can deploy to ROS 2 + PX4 + Gazebo.
"""

from dataclasses import dataclass
import math
from typing import Any, Dict, List, Optional, Sequence, Tuple, Union

import numpy as np

from marl_env.comm import CommModel, NetworkSnapshot
from marl_env.config import EnvConfig
from marl_env.grid_map import (
    FREE,
    OBSTACLE,
    UNKNOWN,
    GridMap,
    default_spawn_poses_enu,
    gz_pose_to_ned,
)

# Optional gymnasium spaces support
try:
    import gymnasium as gym
    from gymnasium import spaces as gym_spaces

    _HAS_GYMNASIUM = True
except ImportError:  # pragma: no cover - lightweight fallback when gymnasium isn't installed
    _HAS_GYMNASIUM = False

    class _Space:
        pass

    class _Discrete(_Space):
        def __init__(self, n: int):
            self.n = int(n)
            self.shape = ()
            self.dtype = np.int64

        def sample(self, rng: Optional[np.random.Generator] = None) -> int:
            g = rng if rng is not None else np.random.default_rng()
            return int(g.integers(0, self.n))

        def contains(self, x: Any) -> bool:
            return isinstance(x, (int, np.integer)) and 0 <= int(x) < self.n

    class _Box(_Space):
        def __init__(self, low, high, shape, dtype=np.float32):
            self.low = np.broadcast_to(np.asarray(low, dtype=dtype), shape).copy()
            self.high = np.broadcast_to(np.asarray(high, dtype=dtype), shape).copy()
            self.shape = tuple(shape)
            self.dtype = np.dtype(dtype)

        def sample(self, rng: Optional[np.random.Generator] = None) -> np.ndarray:
            g = rng if rng is not None else np.random.default_rng()
            return g.uniform(self.low, self.high).astype(self.dtype)

        def contains(self, x: Any) -> bool:
            arr = np.asarray(x)
            return arr.shape == self.shape and bool(np.all(arr >= self.low) and np.all(arr <= self.high))

    class _Dict(_Space):
        def __init__(self, spaces: Dict[str, Any]):
            self.spaces = dict(spaces)

        def sample(self, rng: Optional[np.random.Generator] = None) -> Dict[str, Any]:
            return {k: sp.sample(rng) for k, sp in self.spaces.items()}

        def contains(self, x: Any) -> bool:
            return isinstance(x, dict) and set(x.keys()) == set(self.spaces.keys()) and all(
                self.spaces[k].contains(x[k]) for k in self.spaces
            )

    class _GymSpacesFallback:
        Discrete = _Discrete
        Box = _Box
        Dict = _Dict

    gym_spaces = _GymSpacesFallback()  # type: ignore


# 9 discrete actions: HOLD + 8 compass directions in world_ned (dN, dE)
_DIAG = 1.0 / math.sqrt(2.0)
DISCRETE_DELTAS_NE: Tuple[Tuple[float, float], ...] = (
    (0.0, 0.0),       # 0: HOLD
    (1.0, 0.0),       # 1: North
    (_DIAG, _DIAG),   # 2: NE
    (0.0, 1.0),       # 3: East
    (-_DIAG, _DIAG),  # 4: SE
    (-1.0, 0.0),      # 5: South
    (-_DIAG, -_DIAG), # 6: SW
    (0.0, -1.0),      # 7: West
    (_DIAG, -_DIAG),  # 8: NW
)


class CommunicationAwareExplorationEnv:
    """PettingZoo ParallelEnv-compatible multi-UAV communication-aware exploration env.

    Agents are named 'uav_1', ..., 'uav_N' (matching ROS 2 /uav_N/* namespaces).
    """

    metadata = {"name": "communication_aware_exploration_v0", "is_parallelizable": True}

    def __init__(self, config: Optional[EnvConfig] = None):
        self.cfg = config if config is not None else EnvConfig()
        assert self.cfg.n_uav >= 1, "n_uav must be >= 1"
        assert self.cfg.obs_patch_size % 2 == 1, "obs_patch_size must be odd"

        self.possible_agents: List[str] = [f"uav_{i}" for i in range(1, self.cfg.n_uav + 1)]
        self.agents: List[str] = list(self.possible_agents)
        self._id_to_agent = {i: f"uav_{i}" for i in range(1, self.cfg.n_uav + 1)}
        self._agent_to_id = {f"uav_{i}": i for i in range(1, self.cfg.n_uav + 1)}

        self.grid_map = GridMap(
            width_m=self.cfg.width_m,
            height_m=self.cfg.height_m,
            resolution_m=self.cfg.resolution_m,
        )
        self.comm = CommModel(
            comm_range_m=self.cfg.comm_range_m,
            gcs_pos_ned=self.cfg.gcs_pos_ned,
            tx_power_dbm=self.cfg.tx_power_dbm,
            path_loss_exp=self.cfg.path_loss_exp,
            rssi_threshold_dbm=self.cfg.rssi_threshold_dbm,
            obstacle_attenuation_db=self.cfg.obstacle_attenuation_db,
        )

        # Spaces
        p = self.cfg.obs_patch_size
        n_other = max(1, self.cfg.n_uav - 1)
        self._obs_space = gym_spaces.Dict(
            {
                "pose_ned": gym_spaces.Box(low=-1.5, high=1.5, shape=(3,), dtype=np.float32),
                "local_map": gym_spaces.Box(low=0.0, high=1.0, shape=(3, p, p), dtype=np.float32),
                "comm_state": gym_spaces.Box(low=-1.0, high=1.0, shape=(5,), dtype=np.float32),
                "neighbor_rel": gym_spaces.Box(
                    low=-2.0, high=2.0, shape=(n_other, 4), dtype=np.float32
                ),
            }
        )
        if self.cfg.continuous_actions:
            self._act_space = gym_spaces.Box(low=-1.0, high=1.0, shape=(2,), dtype=np.float32)
        else:
            self._act_space = gym_spaces.Discrete(len(DISCRETE_DELTAS_NE))

        # Runtime state (initialized on reset)
        self._rng = np.random.default_rng(0)
        self.step_count: int = 0
        self.positions_ned: Dict[int, np.ndarray] = {}
        self.belief_grids: Dict[int, np.ndarray] = {}
        self.gcs_grid: np.ndarray = self.grid_map.new_belief_grid()
        self.last_snapshot: Optional[NetworkSnapshot] = None

        # Episode metrics accumulators
        self._connected_uav_steps: int = 0
        self._disconnected_uav_steps: int = 0
        self._full_connected_steps: int = 0
        self._messages_sent: int = 0
        self._messages_delivered: int = 0
        self._collisions: int = 0

    def observation_space(self, agent: str):
        return self._obs_space

    def action_space(self, agent: str):
        return self._act_space

    def reset(
        self,
        seed: Optional[int] = None,
        options: Optional[Dict[str, Any]] = None,
    ) -> Tuple[Dict[str, Dict[str, np.ndarray]], Dict[str, Dict[str, Any]]]:
        if seed is not None:
            self._rng = np.random.default_rng(seed)

        self.agents = list(self.possible_agents)
        self.step_count = 0
        self._connected_uav_steps = 0
        self._disconnected_uav_steps = 0
        self._full_connected_steps = 0
        self._messages_sent = 0
        self._messages_delivered = 0
        self._collisions = 0

        # Obstacles: SDF world or procedural
        if self.cfg.sdf_world:
            self.grid_map.load_sdf_obstacles(self.cfg.sdf_world)
        elif self.cfg.procedural_obstacles > 0:
            self.grid_map.generate_procedural_obstacles(
                self._rng, n_obstacles=self.cfg.procedural_obstacles
            )
        else:
            self.grid_map.obstacles.fill(False)
            self.grid_map.reset_exploration()

        # Spawn UAVs at cruise altitude using deterministic Gazebo ENU -> world_ned layout
        spawn_enu = default_spawn_poses_enu(self.cfg.n_uav, spacing_m=self.cfg.spawn_spacing_m)
        self.positions_ned = {}
        self.belief_grids = {}
        self.gcs_grid = self.grid_map.new_belief_grid()

        for idx, (gx, gy, _gz) in enumerate(spawn_enu, start=1):
            n, e, _ = gz_pose_to_ned(gx, gy, self.cfg.cruise_alt_m)
            self.positions_ned[idx] = np.array([n, e, -self.cfg.cruise_alt_m], dtype=np.float64)
            self.belief_grids[idx] = self.grid_map.new_belief_grid()
            # Initial sensor sweep
            self.grid_map.observe(
                self.positions_ned[idx], self.cfg.sensor_radius_m, self.belief_grids[idx]
            )

        # Initial network evaluation + map sync
        self.last_snapshot = self._eval_network()
        self._sync_maps(self.last_snapshot)

        obs = {ag: self._build_obs(self._agent_to_id[ag]) for ag in self.agents}
        metrics = self.get_metrics()
        infos = {ag: {"metrics": metrics} for ag in self.agents}
        return obs, infos

    def _eval_network(self) -> NetworkSnapshot:
        obs_counter = (
            self.grid_map.count_obstacle_crossings
            if self.cfg.obstacle_attenuation_db > 0.0
            else None
        )
        return self.comm.evaluate(
            self.positions_ned,
            obstacle_counter=obs_counter,
            rng=self._rng,
            stochastic_pdr=self.cfg.stochastic_pdr,
        )

    def _merge_grids(self, src_grid: np.ndarray, dst_grid: np.ndarray, budget: int) -> int:
        """Copy up to `budget` known cells from src_grid into unknown cells of dst_grid."""
        diff_mask = (src_grid != UNKNOWN) & (dst_grid == UNKNOWN)
        n_diff = int(np.count_nonzero(diff_mask))
        if n_diff == 0:
            return 0
        if n_diff <= budget:
            dst_grid[diff_mask] = src_grid[diff_mask]
            return n_diff
        # Prioritize cells within bandwidth budget
        ys, xs = np.nonzero(diff_mask)
        sel = self._rng.choice(n_diff, size=budget, replace=False)
        dst_grid[ys[sel], xs[sel]] = src_grid[ys[sel], xs[sel]]
        return budget

    def _sync_maps(self, snap: NetworkSnapshot) -> Dict[int, int]:
        """Exchange belief grids across active links and relay updates to GCS.

        Returns:
            per-UAV count of newly synced free cells delivered to the GCS.
        """
        budget = self.cfg.bandwidth_msgs_per_step
        gcs_new_by_uav: Dict[int, int] = {i: 0 for i in self.positions_ned}

        # 1. Pairwise UAV <-> UAV map sharing over active links
        for edge in snap.edges:
            if edge.src == 0 or edge.dst == 0:
                continue
            if edge.dst not in snap.adjacency.get(edge.src, ()):
                continue
            g_i = self.belief_grids[edge.src]
            g_j = self.belief_grids[edge.dst]
            sent_ij = self._merge_grids(g_i, g_j, budget)
            sent_ji = self._merge_grids(g_j, g_i, budget)
            if sent_ij > 0:
                self._messages_sent += 1
                self._messages_delivered += 1
            if sent_ji > 0:
                self._messages_sent += 1
                self._messages_delivered += 1

        # 2. Multi-hop sync to GCS: every UAV reachable from GCS merges its map
        # into gcs_grid (simulating multi-hop routing along the connected component),
        # and receives GCS map updates back.
        for uid in snap.gcs_reachable:
            before_gcs_free = int(np.count_nonzero(self.gcs_grid == FREE))
            sent = self._merge_grids(self.belief_grids[uid], self.gcs_grid, budget)
            if sent > 0:
                hops = snap.hop_counts.get(uid, 1)
                self._messages_sent += hops
                self._messages_delivered += hops
                after_gcs_free = int(np.count_nonzero(self.gcs_grid == FREE))
                gcs_new_by_uav[uid] = max(0, after_gcs_free - before_gcs_free)
            # Downlink GCS merged map back to reachable UAV
            self._merge_grids(self.gcs_grid, self.belief_grids[uid], budget)

        return gcs_new_by_uav

    def _action_to_delta_ne(self, action: Any) -> Tuple[float, float]:
        if self.cfg.continuous_actions:
            arr = np.asarray(action, dtype=np.float64).reshape(2)
            norm = float(np.hypot(arr[0], arr[1]))
            if norm > 1.0:
                arr = arr / norm
            return float(arr[0] * self.cfg.step_size_m), float(arr[1] * self.cfg.step_size_m)
        idx = int(action)
        dn, de = DISCRETE_DELTAS_NE[idx]
        return dn * self.cfg.step_size_m, de * self.cfg.step_size_m

    def step(
        self, actions: Dict[str, Any]
    ) -> Tuple[
        Dict[str, Dict[str, np.ndarray]],
        Dict[str, float],
        Dict[str, bool],
        Dict[str, bool],
        Dict[str, Dict[str, Any]],
    ]:
        self.step_count += 1
        rewards: Dict[str, float] = {ag: self.cfg.w_step for ag in self.agents}
        collided: Dict[int, bool] = {i: False for i in self.positions_ned}

        # 1. Proposed moves
        proposed: Dict[int, np.ndarray] = {}
        for ag in self.agents:
            uid = self._agent_to_id[ag]
            dn, de = self._action_to_delta_ne(actions[ag])
            cur = self.positions_ned[uid]
            cand = np.array([cur[0] + dn, cur[1] + de, cur[2]], dtype=np.float64)
            if (
                not self.grid_map.is_in_bounds_ned(cand[0], cand[1])
                or self.grid_map.is_obstacle_ned(cand[0], cand[1], radius_m=self.cfg.collision_radius_m * 0.5)
            ):
                collided[uid] = True
                proposed[uid] = cur.copy()
            else:
                proposed[uid] = cand

        # 2. Check inter-UAV collisions
        uids = sorted(proposed.keys())
        for idx, i in enumerate(uids):
            for j in uids[idx + 1 :]:
                dist = float(np.linalg.norm(proposed[i][:2] - proposed[j][:2]))
                if dist < self.cfg.collision_radius_m:
                    collided[i] = True
                    collided[j] = True
                    # Reject colliding moves
                    proposed[i] = self.positions_ned[i].copy()
                    proposed[j] = self.positions_ned[j].copy()

        # Commit positions & observe environment
        for uid, pos in proposed.items():
            self.positions_ned[uid] = pos
            ag = self._id_to_agent[uid]
            if collided[uid]:
                self._collisions += 1
                rewards[ag] += self.cfg.w_collision
            new_global, _new_local = self.grid_map.observe(
                pos, self.cfg.sensor_radius_m, self.belief_grids[uid]
            )
            rewards[ag] += self.cfg.w_explore * new_global

        # 3. Evaluate communication graph & sync maps
        snap = self._eval_network()
        self.last_snapshot = snap
        gcs_synced = self._sync_maps(snap)

        reachable_set = set(snap.gcs_reachable)
        if snap.fully_connected:
            self._full_connected_steps += 1

        for uid in uids:
            ag = self._id_to_agent[uid]
            if uid in reachable_set:
                self._connected_uav_steps += 1
                rewards[ag] += self.cfg.w_connected
            else:
                self._disconnected_uav_steps += 1
                rewards[ag] += self.cfg.w_disconnected
            if uid in snap.relay_uavs:
                rewards[ag] += self.cfg.w_relay
            rewards[ag] += self.cfg.w_gcs_sync * gcs_synced[uid]

        # 4. Termination / truncation
        cov_pct = self.grid_map.coverage_pct()
        gcs_cov_pct = self.grid_map.coverage_pct(self.gcs_grid)
        done_explore = gcs_cov_pct >= self.cfg.coverage_target_pct
        if done_explore:
            for ag in self.agents:
                rewards[ag] += self.cfg.w_complete_bonus

        truncated = (self.step_count >= self.cfg.max_steps) and not done_explore

        terminations = {ag: bool(done_explore) for ag in self.agents}
        truncations = {ag: bool(truncated) for ag in self.agents}

        obs = {ag: self._build_obs(self._agent_to_id[ag]) for ag in self.agents}
        metrics = self.get_metrics()
        infos = {
            ag: {
                "metrics": metrics,
                "connected": self._agent_to_id[ag] in reachable_set,
                "is_relay": self._agent_to_id[ag] in snap.relay_uavs,
                "collided": collided[self._agent_to_id[ag]],
            }
            for ag in self.agents
        }

        if done_explore or truncated:
            self.agents = []

        return obs, rewards, terminations, truncations, infos

    def _build_obs(self, uid: int) -> Dict[str, np.ndarray]:
        pos = self.positions_ned[uid]
        half_h = max(1.0, self.cfg.height_m / 2.0)
        half_w = max(1.0, self.cfg.width_m / 2.0)
        pose_norm = np.array(
            [pos[0] / half_h, pos[1] / half_w, pos[2] / max(1.0, self.cfg.cruise_alt_m * 2.0)],
            dtype=np.float32,
        )

        local_map = self.grid_map.extract_egocentric_patch(
            pos, self.belief_grids[uid], patch_size=self.cfg.obs_patch_size
        )

        snap = self.last_snapshot
        assert snap is not None
        reachable = uid in snap.hop_counts
        neighbors_connected = [n for n in snap.adjacency.get(uid, ()) if n != 0]

        # Compute edge lookup for this UAV
        edge_map: Dict[int, Any] = {}
        for e in snap.edges:
            if e.src == uid:
                edge_map[e.dst] = e
            elif e.dst == uid:
                edge_map[e.src] = e

        pdrs = [edge_map[n].pdr for n in neighbors_connected if n in edge_map]
        if 0 in snap.adjacency.get(uid, ()) and 0 in edge_map:
            pdrs.append(edge_map[0].pdr)
        avg_pdr = float(np.mean(pdrs)) if pdrs else 0.0

        other_ids = [j for j in sorted(self.positions_ned.keys()) if j != uid]
        n_other = max(1, self.cfg.n_uav - 1)
        neighbor_rel = np.zeros((n_other, 4), dtype=np.float32)
        min_dist_norm = 1.0

        for idx, j in enumerate(other_ids):
            is_conn = j in snap.adjacency.get(uid, ())
            if is_conn:
                d_ne = self.positions_ned[j][:2] - pos[:2]
                dist = float(np.hypot(d_ne[0], d_ne[1]))
                min_dist_norm = min(min_dist_norm, min(1.0, dist / max(1.0, self.cfg.comm_range_m)))
                edge = edge_map.get(j)
                rssi_norm = (
                    float(np.clip((edge.rssi_dbm - self.cfg.rssi_threshold_dbm) / 40.0, -1.0, 1.0))
                    if edge is not None
                    else 0.0
                )
                neighbor_rel[idx] = np.array(
                    [
                        np.clip(d_ne[0] / max(1.0, self.cfg.comm_range_m), -2.0, 2.0),
                        np.clip(d_ne[1] / max(1.0, self.cfg.comm_range_m), -2.0, 2.0),
                        1.0,
                        rssi_norm,
                    ],
                    dtype=np.float32,
                )

        hop_norm = (
            float(snap.hop_counts[uid]) / float(self.cfg.n_uav)
            if reachable
            else 1.0
        )
        comm_state = np.array(
            [
                1.0 if reachable else 0.0,
                min_dist_norm,
                len(neighbors_connected) / float(max(1, self.cfg.n_uav - 1)),
                hop_norm,
                avg_pdr,
            ],
            dtype=np.float32,
        )

        return {
            "pose_ned": pose_norm,
            "local_map": local_map,
            "comm_state": comm_state,
            "neighbor_rel": neighbor_rel,
        }

    def get_metrics(self) -> Dict[str, Any]:
        total_uav_steps = max(1, self._connected_uav_steps + self._disconnected_uav_steps)
        steps_denom = max(1, self.step_count)
        return {
            "step": self.step_count,
            "coverage_pct": round(self.grid_map.coverage_pct(), 3),
            "gcs_coverage_pct": round(self.grid_map.coverage_pct(self.gcs_grid), 3),
            "connectivity_ratio": round(self._connected_uav_steps / total_uav_steps, 4),
            "full_connectivity_ratio": round(self._full_connected_steps / steps_denom, 4),
            "disconnection_steps": self._disconnected_uav_steps,
            "messages_sent": self._messages_sent,
            "messages_delivered": self._messages_delivered,
            "collisions": self._collisions,
        }


class CentralizedExplorationEnv:
    """Gymnasium-style single-agent wrapper over CommunicationAwareExplorationEnv.

    Flattens per-agent observations into a single 1D float32 vector and accepts
    a sequence of N actions (one per UAV).
    """

    def __init__(self, config: Optional[EnvConfig] = None):
        self.env = CommunicationAwareExplorationEnv(config=config)
        self.cfg = self.env.cfg
        obs_sample, _ = self.env.reset(seed=0)
        flat = self._flatten_obs(obs_sample)
        self.observation_space = gym_spaces.Box(
            low=-2.0, high=2.0, shape=flat.shape, dtype=np.float32
        )
        if self.cfg.continuous_actions:
            self.action_space = gym_spaces.Box(
                low=-1.0, high=1.0, shape=(self.cfg.n_uav, 2), dtype=np.float32
            )
        else:
            self.action_space = gym_spaces.Box(
                low=0, high=len(DISCRETE_DELTAS_NE) - 1, shape=(self.cfg.n_uav,), dtype=np.int64
            )

    def _flatten_obs(self, obs_dict: Dict[str, Dict[str, np.ndarray]]) -> np.ndarray:
        parts = []
        for ag in self.env.possible_agents:
            o = obs_dict[ag]
            parts.extend(
                [
                    o["pose_ned"].ravel(),
                    o["local_map"].ravel(),
                    o["comm_state"].ravel(),
                    o["neighbor_rel"].ravel(),
                ]
            )
        return np.concatenate(parts).astype(np.float32)

    def reset(
        self, seed: Optional[int] = None, options: Optional[Dict[str, Any]] = None
    ) -> Tuple[np.ndarray, Dict[str, Any]]:
        obs_dict, infos = self.env.reset(seed=seed, options=options)
        first_info = infos[self.env.possible_agents[0]]
        return self._flatten_obs(obs_dict), first_info

    def step(
        self, action: Sequence[Any]
    ) -> Tuple[np.ndarray, float, bool, bool, Dict[str, Any]]:
        act_dict = {
            ag: action[idx] for idx, ag in enumerate(self.env.possible_agents)
        }
        obs_dict, rewards, terms, truncs, infos = self.env.step(act_dict)
        total_reward = float(sum(rewards.values()))
        terminated = all(terms.values())
        truncated = all(truncs.values())
        first_info = infos[self.env.possible_agents[0]]
        return self._flatten_obs(obs_dict), total_reward, terminated, truncated, first_info
