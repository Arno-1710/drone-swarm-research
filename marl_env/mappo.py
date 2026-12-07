"""Communication-Aware CTDE MAPPO for Multi-UAV Cooperative Exploration.

Implements two controlled variants sharing the same CTDE PPO backbone:
- ``naive``: exploration-only reward; masks communication/neighbor inputs in the actor.
- ``comm_aware``: full communication-aware reward (GCS sync, connectivity, relay shaping)
  with a communication-state branch and masked neighbor attention encoder in the actor,
  plus a centralized global-state critic (CTDE).

Both variants expose a ``MAPPOPolicy`` inference wrapper implementing ``act(env, obs)``
for drop-in compatibility with ``marl_env.baselines.evaluate_policy`` and ROS 2 deployment.
"""

from __future__ import annotations

from dataclasses import asdict, dataclass, replace
import math
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional, Sequence, Tuple

import numpy as np
import torch
import torch.nn as nn
import torch.nn.functional as F
from torch.distributions import Categorical

from marl_env.config import EnvConfig
from marl_env.env import DISCRETE_DELTAS_NE, CommunicationAwareExplorationEnv


@dataclass
class MAPPOConfig:
    """Hyperparameters for CTDE MAPPO training."""

    mode: str = "comm_aware"  # "comm_aware" or "naive"
    num_envs: int = 8
    rollout_steps: int = 160
    total_updates: int = 60
    ppo_epochs: int = 4
    minibatch_size: int = 256
    lr: float = 3e-4
    gamma: float = 0.99
    gae_lambda: float = 0.95
    clip_eps: float = 0.2
    vf_coef: float = 0.5
    ent_coef_start: float = 0.02
    ent_coef_end: float = 0.005
    max_grad_norm: float = 0.5
    hidden_dim: int = 128
    seed: int = 42
    device: str = "cpu"


def make_mode_env_config(base_cfg: EnvConfig, mode: str) -> EnvConfig:
    """Return an EnvConfig whose reward shaping matches the requested training mode."""
    if mode == "comm_aware":
        return replace(base_cfg)
    if mode == "naive":
        # Naive exploration ablation: optimize raw exploration & collision avoidance only,
        # ignoring connectivity, relay bridges, and GCS sync incentives.
        return replace(
            base_cfg,
            w_gcs_sync=0.0,
            w_connected=0.0,
            w_disconnected=0.0,
            w_relay=0.0,
        )
    raise ValueError(f"Unknown MAPPO mode: {mode!r} (expected 'comm_aware' or 'naive')")


def _orthogonal_init(layer: nn.Module, gain: float = math.sqrt(2.0)) -> None:
    if isinstance(layer, (nn.Linear, nn.Conv2d)):
        nn.init.orthogonal_(layer.weight, gain=gain)
        if layer.bias is not None:
            nn.init.constant_(layer.bias, 0.0)


class LocalMapEncoder(nn.Module):
    """Lightweight 2-layer CNN encoding egocentric (3, P, P) belief patches."""

    def __init__(self, patch_size: int = 15, out_dim: int = 64):
        super().__init__()
        self.conv = nn.Sequential(
            nn.Conv2d(3, 16, kernel_size=3, stride=2, padding=1),
            nn.ReLU(),
            nn.Conv2d(16, 32, kernel_size=3, stride=2, padding=1),
            nn.ReLU(),
            nn.AdaptiveAvgPool2d((3, 3)),
            nn.Flatten(),
        )
        self.fc = nn.Sequential(
            nn.Linear(32 * 3 * 3, out_dim),
            nn.LayerNorm(out_dim),
            nn.ReLU(),
        )
        self.apply(lambda m: _orthogonal_init(m, gain=math.sqrt(2.0)))

    def forward(self, local_map: torch.Tensor) -> torch.Tensor:
        return self.fc(self.conv(local_map))


class NeighborAttentionEncoder(nn.Module):
    """Masked attention aggregator over relative neighbor poses & RSSI features."""

    def __init__(self, in_dim: int = 4, out_dim: int = 32):
        super().__init__()
        self.val_net = nn.Sequential(
            nn.Linear(in_dim, out_dim),
            nn.ReLU(),
            nn.Linear(out_dim, out_dim),
            nn.ReLU(),
        )
        self.score_net = nn.Linear(out_dim, 1)
        self.apply(lambda m: _orthogonal_init(m, gain=math.sqrt(2.0)))

    def forward(self, neighbor_rel: torch.Tensor) -> torch.Tensor:
        # neighbor_rel: (B, n_other, 4) where channel 2 is is_connected in {0, 1}
        conn_mask = (neighbor_rel[..., 2] > 0.5).float()  # (B, n_other)
        vals = self.val_net(neighbor_rel)  # (B, n_other, out_dim)
        logits = self.score_net(vals).squeeze(-1)  # (B, n_other)
        logits = logits.masked_fill(conn_mask < 0.5, -1e9)
        weights = torch.softmax(logits, dim=-1)
        # Zero out rows where no neighbor is connected
        has_any = (conn_mask.sum(dim=-1, keepdim=True) > 0.0).float()
        weights = weights * has_any
        return torch.sum(vals * weights.unsqueeze(-1), dim=1)  # (B, out_dim)


class MAPPOActorCritic(nn.Module):
    """Parameter-shared decentralized actor + centralized global-state critic (CTDE)."""

    def __init__(
        self,
        n_uav: int,
        patch_size: int = 15,
        radar_dim: int = 11,
        comm_dim: int = 6,
        n_actions: int = len(DISCRETE_DELTAS_NE),
        hidden_dim: int = 128,
        comm_aware: bool = True,
    ):
        super().__init__()
        self.n_uav = int(n_uav)
        self.patch_size = int(patch_size)
        self.radar_dim = int(radar_dim)
        self.comm_dim = int(comm_dim)
        self.n_actions = int(n_actions)
        self.comm_aware = bool(comm_aware)
        self.map_feat_dim = 64
        self.nbr_feat_dim = 32

        # Shared map CNN for actor
        self.actor_map_enc = LocalMapEncoder(patch_size=patch_size, out_dim=self.map_feat_dim)
        self.actor_nbr_enc = NeighborAttentionEncoder(in_dim=4, out_dim=self.nbr_feat_dim)

        actor_in_dim = (
            self.map_feat_dim + 3 + self.radar_dim + self.comm_dim + self.nbr_feat_dim + self.n_uav
        )
        self.actor_head = nn.Sequential(
            nn.Linear(actor_in_dim, hidden_dim),
            nn.LayerNorm(hidden_dim),
            nn.Tanh(),
            nn.Linear(hidden_dim, hidden_dim),
            nn.LayerNorm(hidden_dim),
            nn.Tanh(),
            nn.Linear(hidden_dim, n_actions),
        )
        self.actor_head.apply(lambda m: _orthogonal_init(m, gain=math.sqrt(2.0)))
        _orthogonal_init(self.actor_head[-1], gain=0.01)

        # Centralized critic receives global team summary + agent-specific conditioning:
        # global_state dim = n_uav * (3 pose + comm_dim + 3 local_map_stats) + 4 global_scalars
        self.global_state_dim = self.n_uav * (3 + self.comm_dim + 3) + 4
        critic_in_dim = self.global_state_dim + self.map_feat_dim + self.n_uav
        self.critic_map_enc = LocalMapEncoder(patch_size=patch_size, out_dim=self.map_feat_dim)
        self.critic_head = nn.Sequential(
            nn.Linear(critic_in_dim, hidden_dim),
            nn.LayerNorm(hidden_dim),
            nn.Tanh(),
            nn.Linear(hidden_dim, hidden_dim),
            nn.LayerNorm(hidden_dim),
            nn.Tanh(),
            nn.Linear(hidden_dim, 1),
        )
        self.critic_head.apply(lambda m: _orthogonal_init(m, gain=math.sqrt(2.0)))
        _orthogonal_init(self.critic_head[-1], gain=1.0)

    def actor_logits(
        self,
        pose_ned: torch.Tensor,
        local_map: torch.Tensor,
        frontier_radar: torch.Tensor,
        comm_state: torch.Tensor,
        neighbor_rel: torch.Tensor,
        agent_onehot: torch.Tensor,
        action_mask: Optional[torch.Tensor] = None,
    ) -> torch.Tensor:
        map_feat = self.actor_map_enc(local_map)
        if self.comm_aware:
            c_feat = comm_state
            nbr_feat = self.actor_nbr_enc(neighbor_rel)
        else:
            # Naive ablation: zero-mask communication & neighbor link features
            c_feat = torch.zeros_like(comm_state)
            nbr_feat = torch.zeros(
                (pose_ned.shape[0], self.nbr_feat_dim),
                dtype=pose_ned.dtype,
                device=pose_ned.device,
            )
        x = torch.cat([map_feat, pose_ned, frontier_radar, c_feat, nbr_feat, agent_onehot], dim=-1)
        logits = self.actor_head(x)
        if action_mask is not None:
            logits = logits.masked_fill(action_mask < 0.5, -1e8)
        return logits

    def critic_value(
        self,
        global_state: torch.Tensor,
        local_map: torch.Tensor,
        agent_onehot: torch.Tensor,
    ) -> torch.Tensor:
        map_feat = self.critic_map_enc(local_map)
        x = torch.cat([global_state, map_feat, agent_onehot], dim=-1)
        return self.critic_head(x).squeeze(-1)

    def act_and_value(
        self,
        pose_ned: torch.Tensor,
        local_map: torch.Tensor,
        frontier_radar: torch.Tensor,
        comm_state: torch.Tensor,
        neighbor_rel: torch.Tensor,
        agent_onehot: torch.Tensor,
        global_state: torch.Tensor,
        action_mask: Optional[torch.Tensor] = None,
        deterministic: bool = False,
    ) -> Tuple[torch.Tensor, torch.Tensor, torch.Tensor]:
        logits = self.actor_logits(
            pose_ned,
            local_map,
            frontier_radar,
            comm_state,
            neighbor_rel,
            agent_onehot,
            action_mask=action_mask,
        )
        dist = Categorical(logits=logits)
        action = torch.argmax(logits, dim=-1) if deterministic else dist.sample()
        log_prob = dist.log_prob(action)
        value = self.critic_value(global_state, local_map, agent_onehot)
        return action, log_prob, value

    def evaluate_actions(
        self,
        pose_ned: torch.Tensor,
        local_map: torch.Tensor,
        frontier_radar: torch.Tensor,
        comm_state: torch.Tensor,
        neighbor_rel: torch.Tensor,
        agent_onehot: torch.Tensor,
        global_state: torch.Tensor,
        actions: torch.Tensor,
        action_mask: Optional[torch.Tensor] = None,
    ) -> Tuple[torch.Tensor, torch.Tensor, torch.Tensor]:
        logits = self.actor_logits(
            pose_ned,
            local_map,
            frontier_radar,
            comm_state,
            neighbor_rel,
            agent_onehot,
            action_mask=action_mask,
        )
        dist = Categorical(logits=logits)
        log_probs = dist.log_prob(actions)
        entropy = dist.entropy()
        values = self.critic_value(global_state, local_map, agent_onehot)
        return log_probs, entropy, values


def build_global_state(
    env: CommunicationAwareExplorationEnv,
    obs_dict: Dict[str, Dict[str, np.ndarray]],
) -> np.ndarray:
    """Construct centralized critic state vector from env + all agents' observations."""
    parts: List[np.ndarray] = []
    for ag in env.possible_agents:
        o = obs_dict[ag]
        # 3-channel mean summary of local belief patch (free frac, obs frac, frontier frac)
        map_stats = o["local_map"].mean(axis=(1, 2)).astype(np.float32)
        parts.extend([o["pose_ned"].astype(np.float32), o["comm_state"].astype(np.float32), map_stats])

    m = env.get_metrics()
    snap = env.last_snapshot
    relay_frac = float(len(snap.relay_uavs)) / float(max(1, env.cfg.n_uav)) if snap else 0.0
    global_scalars = np.array(
        [
            float(m["coverage_pct"]) / 100.0,
            float(m["gcs_coverage_pct"]) / 100.0,
            float(m["connectivity_ratio"]),
            relay_frac,
        ],
        dtype=np.float32,
    )
    parts.append(global_scalars)
    return np.concatenate(parts, axis=0)


class MAPPOPolicy:
    """Inference wrapper compatible with ``evaluate_policy(env, policy)``."""

    def __init__(
        self,
        model: MAPPOActorCritic,
        deterministic: bool = True,
        device: str = "cpu",
        metadata: Optional[Dict[str, Any]] = None,
    ):
        self.model = model.to(device)
        self.model.eval()
        self.deterministic = bool(deterministic)
        self.device = torch.device(device)
        self.metadata = metadata or {}

    @torch.no_grad()
    def act(
        self, env: CommunicationAwareExplorationEnv, obs: Dict[str, Dict[str, np.ndarray]]
    ) -> Dict[str, int]:
        agents = list(env.agents)
        n = len(agents)
        if n == 0:
            return {}
        pose = np.stack([obs[ag]["pose_ned"] for ag in agents], axis=0)
        lmap = np.stack([obs[ag]["local_map"] for ag in agents], axis=0)
        radar = np.stack([obs[ag]["frontier_radar"] for ag in agents], axis=0)
        comm = np.stack([obs[ag]["comm_state"] for ag in agents], axis=0)
        nbr = np.stack([obs[ag]["neighbor_rel"] for ag in agents], axis=0)
        amask = np.stack([obs[ag]["action_mask"] for ag in agents], axis=0)
        onehot = np.eye(self.model.n_uav, dtype=np.float32)[:n]

        logits = self.model.actor_logits(
            torch.as_tensor(pose, dtype=torch.float32, device=self.device),
            torch.as_tensor(lmap, dtype=torch.float32, device=self.device),
            torch.as_tensor(radar, dtype=torch.float32, device=self.device),
            torch.as_tensor(comm, dtype=torch.float32, device=self.device),
            torch.as_tensor(nbr, dtype=torch.float32, device=self.device),
            torch.as_tensor(onehot, dtype=torch.float32, device=self.device),
            action_mask=torch.as_tensor(amask, dtype=torch.float32, device=self.device),
        )
        if self.deterministic:
            acts = torch.argmax(logits, dim=-1).cpu().numpy()
        else:
            acts = Categorical(logits=logits).sample().cpu().numpy()
        return {ag: int(acts[i]) for i, ag in enumerate(agents)}

    def save(self, path: str | Path) -> None:
        p = Path(path)
        p.parent.mkdir(parents=True, exist_ok=True)
        payload = {
            "state_dict": self.model.state_dict(),
            "model_kwargs": {
                "n_uav": self.model.n_uav,
                "patch_size": self.model.patch_size,
                "radar_dim": self.model.radar_dim,
                "comm_dim": self.model.comm_dim,
                "n_actions": self.model.n_actions,
                "hidden_dim": self.model.actor_head[0].out_features,
                "comm_aware": self.model.comm_aware,
            },
            "metadata": self.metadata,
        }
        torch.save(payload, str(p))

    @classmethod
    def load(
        cls,
        path: str | Path,
        deterministic: bool = True,
        device: str = "cpu",
    ) -> "MAPPOPolicy":
        payload = torch.load(str(path), map_location=device, weights_only=False)
        model = MAPPOActorCritic(**payload["model_kwargs"])
        model.load_state_dict(payload["state_dict"])
        return cls(
            model=model,
            deterministic=deterministic,
            device=device,
            metadata=payload.get("metadata", {}),
        )


def train_mappo(
    base_env_cfg: EnvConfig,
    mappo_cfg: MAPPOConfig,
    world_paths: Optional[Sequence[Optional[str]]] = None,
    progress_callback: Optional[Callable[[Dict[str, Any]], None]] = None,
) -> Tuple[MAPPOPolicy, List[Dict[str, Any]]]:
    """Train a CTDE MAPPO policy across vectorized envs (optionally multi-world).

    Returns:
        (trained MAPPOPolicy, list of per-update training log dicts)
    """
    torch.manual_seed(mappo_cfg.seed)
    np.random.seed(mappo_cfg.seed)
    device = torch.device(mappo_cfg.device)

    mode_cfg = make_mode_env_config(base_env_cfg, mappo_cfg.mode)
    worlds: List[Optional[str]] = (
        list(world_paths) if world_paths and len(world_paths) > 0 else [mode_cfg.sdf_world]
    )

    envs: List[CommunicationAwareExplorationEnv] = []
    obs_list: List[Dict[str, Dict[str, np.ndarray]]] = []
    ep_rewards = np.zeros(mappo_cfg.num_envs, dtype=np.float64)
    ep_counter = 0

    for e_idx in range(mappo_cfg.num_envs):
        w_path = worlds[e_idx % len(worlds)]
        ecfg = replace(mode_cfg, sdf_world=w_path)
        env = CommunicationAwareExplorationEnv(ecfg)
        obs, _ = env.reset(seed=mappo_cfg.seed * 1000 + e_idx)
        envs.append(env)
        obs_list.append(obs)

    n_uav = mode_cfg.n_uav
    n_other = max(1, n_uav - 1)
    patch = mode_cfg.obs_patch_size
    radar_dim = int(envs[0].observation_space("uav_1").spaces["frontier_radar"].shape[0])
    comm_dim = int(envs[0].observation_space("uav_1").spaces["comm_state"].shape[0])
    n_actions = len(DISCRETE_DELTAS_NE)

    model = MAPPOActorCritic(
        n_uav=n_uav,
        patch_size=patch,
        radar_dim=radar_dim,
        comm_dim=comm_dim,
        n_actions=n_actions,
        hidden_dim=mappo_cfg.hidden_dim,
        comm_aware=(mappo_cfg.mode == "comm_aware"),
    ).to(device)
    optimizer = torch.optim.Adam(model.parameters(), lr=mappo_cfg.lr, eps=1e-5)

    T = mappo_cfg.rollout_steps
    E = mappo_cfg.num_envs
    B = E * n_uav
    g_dim = model.global_state_dim
    eye_agents = np.eye(n_uav, dtype=np.float32)

    # Pre-allocated rollout buffers: (T, E, N, ...)
    buf_pose = np.zeros((T, E, n_uav, 3), dtype=np.float32)
    buf_lmap = np.zeros((T, E, n_uav, 3, patch, patch), dtype=np.float32)
    buf_radar = np.zeros((T, E, n_uav, radar_dim), dtype=np.float32)
    buf_comm = np.zeros((T, E, n_uav, comm_dim), dtype=np.float32)
    buf_nbr = np.zeros((T, E, n_uav, n_other, 4), dtype=np.float32)
    buf_amask = np.ones((T, E, n_uav, n_actions), dtype=np.float32)
    buf_oh = np.zeros((T, E, n_uav, n_uav), dtype=np.float32)
    buf_gstate = np.zeros((T, E, n_uav, g_dim), dtype=np.float32)
    buf_act = np.zeros((T, E, n_uav), dtype=np.int64)
    buf_logp = np.zeros((T, E, n_uav), dtype=np.float32)
    buf_val = np.zeros((T, E, n_uav), dtype=np.float32)
    buf_rew = np.zeros((T, E, n_uav), dtype=np.float32)
    buf_done = np.zeros((T, E, n_uav), dtype=np.float32)

    history: List[Dict[str, Any]] = []
    rng = np.random.default_rng(mappo_cfg.seed + 777)

    for update in range(1, mappo_cfg.total_updates + 1):
        frac = (update - 1) / max(1, mappo_cfg.total_updates - 1)
        cur_lr = mappo_cfg.lr * (1.0 - 0.8 * frac)
        for pg in optimizer.param_groups:
            pg["lr"] = cur_lr
        ent_coef = mappo_cfg.ent_coef_start + frac * (mappo_cfg.ent_coef_end - mappo_cfg.ent_coef_start)

        completed_metrics: List[Dict[str, Any]] = []
        completed_rewards: List[float] = []

        model.eval()
        for t in range(T):
            # Pack current step observations across all envs and agents
            step_pose = np.empty((E, n_uav, 3), dtype=np.float32)
            step_lmap = np.empty((E, n_uav, 3, patch, patch), dtype=np.float32)
            step_radar = np.empty((E, n_uav, radar_dim), dtype=np.float32)
            step_comm = np.empty((E, n_uav, comm_dim), dtype=np.float32)
            step_nbr = np.empty((E, n_uav, n_other, 4), dtype=np.float32)
            step_amask = np.ones((E, n_uav, n_actions), dtype=np.float32)
            step_oh = np.broadcast_to(eye_agents, (E, n_uav, n_uav)).copy()
            step_gs = np.empty((E, n_uav, g_dim), dtype=np.float32)

            for e_idx in range(E):
                gs = build_global_state(envs[e_idx], obs_list[e_idx])
                step_gs[e_idx] = gs[None, :]
                for a_idx, ag in enumerate(envs[e_idx].possible_agents):
                    o = obs_list[e_idx][ag]
                    step_pose[e_idx, a_idx] = o["pose_ned"]
                    step_lmap[e_idx, a_idx] = o["local_map"]
                    step_radar[e_idx, a_idx] = o["frontier_radar"]
                    step_comm[e_idx, a_idx] = o["comm_state"]
                    step_nbr[e_idx, a_idx] = o["neighbor_rel"]
                    step_amask[e_idx, a_idx] = o["action_mask"]

            with torch.no_grad():
                act_t, logp_t, val_t = model.act_and_value(
                    torch.as_tensor(step_pose.reshape(B, 3), device=device),
                    torch.as_tensor(step_lmap.reshape(B, 3, patch, patch), device=device),
                    torch.as_tensor(step_radar.reshape(B, radar_dim), device=device),
                    torch.as_tensor(step_comm.reshape(B, comm_dim), device=device),
                    torch.as_tensor(step_nbr.reshape(B, n_other, 4), device=device),
                    torch.as_tensor(step_oh.reshape(B, n_uav), device=device),
                    torch.as_tensor(step_gs.reshape(B, g_dim), device=device),
                    action_mask=torch.as_tensor(step_amask.reshape(B, n_actions), device=device),
                    deterministic=False,
                )

            act_np = act_t.cpu().numpy().reshape(E, n_uav)
            logp_np = logp_t.cpu().numpy().reshape(E, n_uav)
            val_np = val_t.cpu().numpy().reshape(E, n_uav)

            buf_pose[t] = step_pose
            buf_lmap[t] = step_lmap
            buf_radar[t] = step_radar
            buf_comm[t] = step_comm
            buf_nbr[t] = step_nbr
            buf_amask[t] = step_amask
            buf_oh[t] = step_oh
            buf_gstate[t] = step_gs
            buf_act[t] = act_np
            buf_logp[t] = logp_np
            buf_val[t] = val_np

            for e_idx in range(E):
                env = envs[e_idx]
                act_dict = {
                    ag: int(act_np[e_idx, a_idx]) for a_idx, ag in enumerate(env.possible_agents)
                }
                next_obs, rewards, terms, truncs, _infos = env.step(act_dict)
                done = all(terms.values()) or all(truncs.values())
                for a_idx, ag in enumerate(env.possible_agents):
                    buf_rew[t, e_idx, a_idx] = float(rewards[ag])
                    buf_done[t, e_idx, a_idx] = 1.0 if done else 0.0
                ep_rewards[e_idx] += float(sum(rewards.values()))

                if done:
                    completed_metrics.append(env.get_metrics())
                    completed_rewards.append(float(ep_rewards[e_idx]))
                    ep_rewards[e_idx] = 0.0
                    ep_counter += 1
                    # Rotate across world pool on episode reset for multi-map generalization
                    next_world = worlds[(e_idx + ep_counter) % len(worlds)]
                    if next_world != env.cfg.sdf_world:
                        env.cfg.sdf_world = next_world
                    next_obs, _ = env.reset(seed=int(rng.integers(0, 10_000_000)))
                obs_list[e_idx] = next_obs

        # Bootstrap last values for GAE
        last_lmap = np.empty((E, n_uav, 3, patch, patch), dtype=np.float32)
        last_oh = np.broadcast_to(eye_agents, (E, n_uav, n_uav)).copy()
        last_gs = np.empty((E, n_uav, g_dim), dtype=np.float32)
        for e_idx in range(E):
            gs = build_global_state(envs[e_idx], obs_list[e_idx])
            last_gs[e_idx] = gs[None, :]
            for a_idx, ag in enumerate(envs[e_idx].possible_agents):
                last_lmap[e_idx, a_idx] = obs_list[e_idx][ag]["local_map"]

        with torch.no_grad():
            last_val = (
                model.critic_value(
                    torch.as_tensor(last_gs.reshape(B, g_dim), device=device),
                    torch.as_tensor(last_lmap.reshape(B, 3, patch, patch), device=device),
                    torch.as_tensor(last_oh.reshape(B, n_uav), device=device),
                )
                .cpu()
                .numpy()
                .reshape(E, n_uav)
            )

        # Compute GAE advantages & returns
        adv = np.zeros((T, E, n_uav), dtype=np.float32)
        last_gae = np.zeros((E, n_uav), dtype=np.float32)
        for t in reversed(range(T)):
            next_v = last_val if t == T - 1 else buf_val[t + 1]
            non_term = 1.0 - buf_done[t]
            delta = buf_rew[t] + mappo_cfg.gamma * next_v * non_term - buf_val[t]
            last_gae = delta + mappo_cfg.gamma * mappo_cfg.gae_lambda * non_term * last_gae
            adv[t] = last_gae
        returns = adv + buf_val

        # Flatten rollout batch: N_samples = T * E * n_uav
        N = T * E * n_uav
        t_pose = torch.as_tensor(buf_pose.reshape(N, 3), device=device)
        t_lmap = torch.as_tensor(buf_lmap.reshape(N, 3, patch, patch), device=device)
        t_radar = torch.as_tensor(buf_radar.reshape(N, radar_dim), device=device)
        t_comm = torch.as_tensor(buf_comm.reshape(N, comm_dim), device=device)
        t_nbr = torch.as_tensor(buf_nbr.reshape(N, n_other, 4), device=device)
        t_amask = torch.as_tensor(buf_amask.reshape(N, n_actions), device=device)
        t_oh = torch.as_tensor(buf_oh.reshape(N, n_uav), device=device)
        t_gs = torch.as_tensor(buf_gstate.reshape(N, g_dim), device=device)
        t_act = torch.as_tensor(buf_act.reshape(N), device=device)
        t_old_logp = torch.as_tensor(buf_logp.reshape(N), device=device)
        t_adv = torch.as_tensor(adv.reshape(N), device=device)
        t_ret = torch.as_tensor(returns.reshape(N), device=device)

        model.train()
        pg_losses: List[float] = []
        vf_losses: List[float] = []
        entropies: List[float] = []

        mb = min(mappo_cfg.minibatch_size, N)
        for _epoch in range(mappo_cfg.ppo_epochs):
            perm = rng.permutation(N)
            for start in range(0, N, mb):
                idx = perm[start : start + mb]
                if len(idx) < 4:
                    continue
                idx_t = torch.as_tensor(idx, dtype=torch.long, device=device)
                new_logp, ent, new_val = model.evaluate_actions(
                    t_pose[idx_t],
                    t_lmap[idx_t],
                    t_radar[idx_t],
                    t_comm[idx_t],
                    t_nbr[idx_t],
                    t_oh[idx_t],
                    t_gs[idx_t],
                    t_act[idx_t],
                    action_mask=t_amask[idx_t],
                )
                mb_adv = t_adv[idx_t]
                mb_adv = (mb_adv - mb_adv.mean()) / (mb_adv.std() + 1e-8)

                ratio = torch.exp(new_logp - t_old_logp[idx_t])
                surr1 = ratio * mb_adv
                surr2 = torch.clamp(ratio, 1.0 - mappo_cfg.clip_eps, 1.0 + mappo_cfg.clip_eps) * mb_adv
                pg_loss = -torch.min(surr1, surr2).mean()
                vf_loss = F.mse_loss(new_val, t_ret[idx_t])
                ent_mean = ent.mean()

                loss = pg_loss + mappo_cfg.vf_coef * vf_loss - ent_coef * ent_mean
                optimizer.zero_grad()
                loss.backward()
                nn.utils.clip_grad_norm_(model.parameters(), mappo_cfg.max_grad_norm)
                optimizer.step()

                pg_losses.append(float(pg_loss.item()))
                vf_losses.append(float(vf_loss.item()))
                entropies.append(float(ent_mean.item()))

        # Aggregate telemetry for this update
        if completed_metrics:
            mean_cov = float(np.mean([m["coverage_pct"] for m in completed_metrics]))
            mean_gcs = float(np.mean([m["gcs_coverage_pct"] for m in completed_metrics]))
            mean_conn = float(np.mean([m["connectivity_ratio"] for m in completed_metrics]))
            mean_full = float(np.mean([m["full_connectivity_ratio"] for m in completed_metrics]))
            mean_coll = float(np.mean([m["collisions"] for m in completed_metrics]))
            mean_lat = float(np.mean([m["mean_latency_ms"] for m in completed_metrics]))
            mean_pdr = float(np.mean([m["packet_delivery_ratio"] for m in completed_metrics]))
            mean_rew = float(np.mean(completed_rewards))
        else:
            cur_ms = [env.get_metrics() for env in envs]
            mean_cov = float(np.mean([m["coverage_pct"] for m in cur_ms]))
            mean_gcs = float(np.mean([m["gcs_coverage_pct"] for m in cur_ms]))
            mean_conn = float(np.mean([m["connectivity_ratio"] for m in cur_ms]))
            mean_full = float(np.mean([m["full_connectivity_ratio"] for m in cur_ms]))
            mean_coll = float(np.mean([m["collisions"] for m in cur_ms]))
            mean_lat = float(np.mean([m["mean_latency_ms"] for m in cur_ms]))
            mean_pdr = float(np.mean([m["packet_delivery_ratio"] for m in cur_ms]))
            mean_rew = float(buf_rew.sum(axis=(0, 2)).mean())

        row = {
            "update": update,
            "env_steps": update * T * E,
            "mode": mappo_cfg.mode,
            "mean_reward": round(mean_rew, 3),
            "coverage_pct": round(mean_cov, 2),
            "gcs_coverage_pct": round(mean_gcs, 2),
            "connectivity_ratio": round(mean_conn, 4),
            "full_connectivity_ratio": round(mean_full, 4),
            "collisions": round(mean_coll, 2),
            "mean_latency_ms": round(mean_lat, 1),
            "packet_delivery_ratio": round(mean_pdr, 4),
            "pg_loss": round(float(np.mean(pg_losses)), 5),
            "vf_loss": round(float(np.mean(vf_losses)), 5),
            "entropy": round(float(np.mean(entropies)), 4),
            "episodes_completed": len(completed_metrics),
        }
        history.append(row)
        if progress_callback is not None:
            progress_callback(row)

    policy = MAPPOPolicy(
        model=model,
        deterministic=True,
        device=mappo_cfg.device,
        metadata={
            "mode": mappo_cfg.mode,
            "mappo_cfg": asdict(mappo_cfg),
            "base_env_cfg": asdict(base_env_cfg),
            "worlds": [str(w) if w else "procedural" for w in worlds],
        },
    )
    return policy, history
