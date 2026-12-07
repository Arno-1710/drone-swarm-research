"""Smoke & roundtrip tests for CTDE MAPPO (naive and comm_aware)."""

import pytest

torch = pytest.importorskip("torch")

from marl_env import CommunicationAwareExplorationEnv, EnvConfig
from marl_env.baselines import evaluate_policy
from marl_env.mappo import MAPPOConfig, MAPPOPolicy, make_mode_env_config, train_mappo


def test_make_mode_env_config_ablation():
    base = EnvConfig()
    comm_cfg = make_mode_env_config(base, "comm_aware")
    naive_cfg = make_mode_env_config(base, "naive")
    assert comm_cfg.w_connected > 0.0 and comm_cfg.w_relay > 0.0 and comm_cfg.w_gcs_sync > 0.0
    assert naive_cfg.w_connected == 0.0
    assert naive_cfg.w_disconnected == 0.0
    assert naive_cfg.w_relay == 0.0
    assert naive_cfg.w_gcs_sync == 0.0
    assert naive_cfg.w_explore == base.w_explore


@pytest.mark.parametrize("mode", ["naive", "comm_aware"])
def test_mappo_short_train_save_load_and_eval(tmp_path, mode):
    base_cfg = EnvConfig(
        n_uav=3,
        max_steps=20,
        width_m=24.0,
        height_m=24.0,
        comm_range_m=12.0,
        procedural_obstacles=2,
        stochastic_pdr=True,
    )
    mcfg = MAPPOConfig(
        mode=mode,
        num_envs=2,
        rollout_steps=16,
        total_updates=2,
        ppo_epochs=2,
        minibatch_size=32,
        hidden_dim=32,
        seed=7,
    )
    policy, history = train_mappo(base_cfg, mcfg)
    assert len(history) == 2
    assert policy.model.comm_aware is (mode == "comm_aware")

    ckpt = tmp_path / f"mappo_{mode}.pt"
    policy.save(ckpt)
    loaded = MAPPOPolicy.load(ckpt)

    env = CommunicationAwareExplorationEnv(base_cfg)
    metrics = evaluate_policy(env, loaded, n_episodes=2, base_seed=11)
    assert "gcs_coverage_pct" in metrics
    assert "mean_latency_ms" in metrics
    assert "packet_delivery_ratio" in metrics
    assert 0.0 <= metrics["connectivity_ratio"] <= 1.0
