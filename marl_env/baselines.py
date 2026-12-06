"""Baseline policies for CommunicationAwareExplorationEnv.

Provides:
- RandomPolicy: uniform random discrete/continuous actions.
- DecentralizedFrontierPolicy: moves each UAV toward its nearest frontier cell
  in its own local belief grid; when comm_aware=True, pulls disconnected or
  boundary-range UAVs back toward the GCS or nearest connected relay so the
  swarm maintains connectivity and relays explored cells back to the GCS.
"""

import math
from typing import Any, Dict, Optional

import numpy as np

from marl_env.env import DISCRETE_DELTAS_NE, CommunicationAwareExplorationEnv
from marl_env.grid_map import GridMap


class RandomPolicy:
    """Uniform random action baseline."""

    def __init__(self, seed: int = 0):
        self._rng = np.random.default_rng(seed)

    def act(self, env: CommunicationAwareExplorationEnv, obs: Dict[str, Any]) -> Dict[str, Any]:
        actions = {}
        for ag in env.agents:
            if env.cfg.continuous_actions:
                actions[ag] = self._rng.uniform(-1.0, 1.0, size=(2,)).astype(np.float32)
            else:
                actions[ag] = int(self._rng.integers(0, len(DISCRETE_DELTAS_NE)))
        return actions


class DecentralizedFrontierPolicy:
    """Decentralized frontier-based exploration with optional communication awareness."""

    def __init__(self, comm_aware: bool = False, comm_margin: float = 0.80, seed: int = 0):
        self.comm_aware = bool(comm_aware)
        self.comm_margin = float(comm_margin)
        self._rng = np.random.default_rng(seed)

    @staticmethod
    def _vec_to_discrete(dn: float, de: float) -> int:
        if math.hypot(dn, de) < 1e-6:
            return 0
        best_idx = 0
        best_dot = -1e9
        norm = math.hypot(dn, de)
        un, ue = dn / norm, de / norm
        for idx in range(1, len(DISCRETE_DELTAS_NE)):
            cand_n, cand_e = DISCRETE_DELTAS_NE[idx]
            dot = un * cand_n + ue * cand_e
            if dot > best_dot:
                best_dot = dot
                best_idx = idx
        return best_idx

    def _choose_action_toward(
        self, env: CommunicationAwareExplorationEnv, uid: int, target_n: float, target_e: float
    ) -> Any:
        cur = env.positions_ned[uid]
        dn = target_n - cur[0]
        de = target_e - cur[1]
        if env.cfg.continuous_actions:
            norm = math.hypot(dn, de)
            if norm < 1e-6:
                return np.zeros(2, dtype=np.float32)
            return np.array([dn / norm, de / norm], dtype=np.float32)

        # Rank all 8 movement directions by alignment with (dn, de), pick first obstacle-free one
        norm = math.hypot(dn, de)
        if norm < 1e-6:
            return 0
        un, ue = dn / norm, de / norm
        scored = []
        for idx in range(1, len(DISCRETE_DELTAS_NE)):
            cn, ce = DISCRETE_DELTAS_NE[idx]
            scored.append((un * cn + ue * ce, idx))
        scored.sort(reverse=True)
        for _score, idx in scored:
            cn, ce = DISCRETE_DELTAS_NE[idx]
            cand_n = cur[0] + cn * env.cfg.step_size_m
            cand_e = cur[1] + ce * env.cfg.step_size_m
            if env.grid_map.is_in_bounds_ned(cand_n, cand_e) and not env.grid_map.is_obstacle_ned(
                cand_n, cand_e, radius_m=env.cfg.collision_radius_m * 0.5
            ):
                return idx
        return 0

    def act(self, env: CommunicationAwareExplorationEnv, obs: Dict[str, Any]) -> Dict[str, Any]:
        actions: Dict[str, Any] = {}
        snap = env.last_snapshot
        gcs_n, gcs_e = env.cfg.gcs_pos_ned[0], env.cfg.gcs_pos_ned[1]

        for ag in env.agents:
            uid = env._agent_to_id[ag]
            cur = env.positions_ned[uid]
            belief = env.belief_grids[uid]

            # Communication-aware tether: if disconnected from GCS, head back toward
            # the nearest currently GCS-reachable UAV (relay) or the GCS itself.
            if self.comm_aware and snap is not None and uid not in snap.hop_counts:
                anchors = [(gcs_n, gcs_e)] + [
                    (float(env.positions_ned[r][0]), float(env.positions_ned[r][1]))
                    for r in snap.gcs_reachable
                ]
                nearest_anchor = min(anchors, key=lambda a: math.hypot(a[0] - cur[0], a[1] - cur[1]))
                actions[ag] = self._choose_action_toward(env, uid, nearest_anchor[0], nearest_anchor[1])
                continue

            frontiers = GridMap.compute_frontiers(belief)
            ys, xs = np.nonzero(frontiers)
            if len(ys) == 0:
                # No frontiers left in local belief: return toward GCS to sync
                actions[ag] = self._choose_action_toward(env, uid, gcs_n, gcs_e)
                continue

            # Convert frontier cells to world_ned and pick nearest (with small per-UAV angular bias
            # so UAVs fan out into different sectors instead of clumping together).
            f_e = env.grid_map.origin_x + (xs + 0.5) * env.grid_map.res
            f_n = env.grid_map.origin_y + (ys + 0.5) * env.grid_map.res
            dists = np.hypot(f_n - cur[0], f_e - cur[1])

            # Soft sector preference by UAV ID
            sector_angle = 2.0 * math.pi * (uid - 1) / max(1, env.cfg.n_uav)
            dir_n = math.cos(sector_angle)
            dir_e = math.sin(sector_angle)
            align = ((f_n - cur[0]) * dir_n + (f_e - cur[1]) * dir_e) / np.maximum(dists, 1e-3)
            score = dists - 1.5 * align

            if self.comm_aware:
                # Penalize frontiers that exceed safe comm_range from nearest connected anchor
                anchors = [(gcs_n, gcs_e)]
                if snap is not None:
                    for nb in snap.adjacency.get(uid, ()):
                        if nb != 0 and nb in snap.hop_counts and snap.hop_counts[nb] <= snap.hop_counts.get(uid, 99):
                            anchors.append((float(env.positions_ned[nb][0]), float(env.positions_ned[nb][1])))
                dist_anchor = np.minimum.reduce(
                    [np.hypot(f_n - an, f_e - ae) for an, ae in anchors]
                )
                safe_r = env.cfg.comm_range_m * self.comm_margin
                score = score + np.maximum(0.0, dist_anchor - safe_r) * 3.0

            best = int(np.argmin(score))
            actions[ag] = self._choose_action_toward(env, uid, float(f_n[best]), float(f_e[best]))

        return actions


def evaluate_policy(
    env: CommunicationAwareExplorationEnv,
    policy: Any,
    n_episodes: int = 5,
    base_seed: int = 42,
) -> Dict[str, float]:
    """Run n_episodes and return mean metrics across episodes."""
    agg: Dict[str, list] = {}
    for ep in range(n_episodes):
        obs, _ = env.reset(seed=base_seed + ep)
        ep_reward = 0.0
        while env.agents:
            actions = policy.act(env, obs)
            obs, rewards, _terms, _truncs, infos = env.step(actions)
            ep_reward += float(sum(rewards.values()))
        m = env.get_metrics()
        m["total_reward"] = round(ep_reward, 3)
        for k, v in m.items():
            agg.setdefault(k, []).append(float(v))
    return {k: round(float(np.mean(vs)), 4) for k, vs in agg.items()}
