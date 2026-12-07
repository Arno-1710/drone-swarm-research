"""Unit, parity, baseline, and performance tests for marl_env."""

import math
import time
import numpy as np
import pytest

from marl_env import (
    CentralizedExplorationEnv,
    CommModel,
    CommunicationAwareExplorationEnv,
    DecentralizedFrontierPolicy,
    EnvConfig,
    GridMap,
    RandomPolicy,
    gz_pose_to_ned,
    world_ned_to_map_enu,
)
from marl_env.baselines import evaluate_policy
from marl_env.grid_map import FREE, OBSTACLE, UNKNOWN, default_spawn_poses_enu


def test_frame_conversions_parity():
    # Matches swarm_control/frames.py
    assert gz_pose_to_ned(2.0, 3.0, 4.0) == (3.0, 2.0, -4.0)
    assert world_ned_to_map_enu(3.0, 2.0, -4.0) == (2.0, 3.0, 4.0)
    spawns = default_spawn_poses_enu(3, spacing_m=2.0)
    assert spawns == [(0.0, 0.0, 0.0), (0.0, 2.0, 0.0), (2.0, 0.0, 0.0)]
    ned_spawns = [gz_pose_to_ned(*p) for p in spawns]
    assert ned_spawns == [(0.0, 0.0, 0.0), (2.0, 0.0, 0.0), (0.0, 2.0, 0.0)]


def test_comm_model_rssi_multihop_and_relay():
    comm = CommModel(
        comm_range_m=12.0,
        gcs_pos_ned=(0.0, 0.0, 0.0),
        tx_power_dbm=20.0,
        path_loss_exp=2.4,
        rssi_threshold_dbm=-85.0,
        obstacle_attenuation_db=5.0,
    )
    # Exact log-distance RSSI check at 10 m
    m10 = comm.link_metrics(0, 1, (0, 0, 0), (10, 0, 0), obstacle_hits=0)
    expected_rssi = round(20.0 - (40.0 + 10.0 * 2.4 * math.log10(10.0)), 2)
    assert m10.rssi_dbm == expected_rssi
    assert m10.connected is True

    # Obstacle attenuation reduces RSSI by 5 dB per wall hit
    m10_wall = comm.link_metrics(0, 1, (0, 0, 0), (10, 0, 0), obstacle_hits=2)
    assert m10_wall.rssi_dbm == round(expected_rssi - 10.0, 2)

    # Multi-hop relay topology: GCS(0) -- UAV1(10m) -- UAV2(20m); UAV3(50m, disconnected)
    snap = comm.evaluate(
        {
            1: (10.0, 0.0, -2.0),
            2: (20.0, 0.0, -2.0),
            3: (50.0, 0.0, -2.0),
        },
        stochastic_pdr=False,
    )
    assert snap.gcs_reachable == [1, 2]
    assert snap.hop_counts[1] == 1
    assert snap.hop_counts[2] == 2
    assert 3 not in snap.hop_counts
    assert snap.fully_connected is False
    assert snap.relay_uavs == {1}


def test_grid_map_sdf_sensing_and_frontiers(tmp_path):
    sdf = tmp_path / "test_walls.sdf"
    sdf.write_text(
        """<?xml version="1.0" ?>
        <sdf version="1.8">
          <world name="test">
            <model name="ground_plane"><pose>0 0 0 0 0 0</pose></model>
            <model name="wall_1">
              <pose>5.0 0.0 1.0 0 0 0</pose>
              <link name="link">
                <collision name="col">
                  <geometry><box><size>1.0 6.0 2.0</size></box></geometry>
                </collision>
              </link>
            </model>
          </world>
        </sdf>
        """
    )
    gm = GridMap(width_m=20.0, height_m=20.0, resolution_m=0.5)
    n_obs = gm.load_sdf_obstacles(str(sdf))
    assert n_obs > 0
    # Wall is at ENU x=5.0, y=0.0 => world_ned (0.0, 5.0, -2.0)
    assert gm.is_obstacle_ned(0.0, 5.0) is True
    assert gm.is_obstacle_ned(0.0, 0.0) is False
    # Ray from (0, 0) to (0, 8) crosses the wall at e=5
    assert gm.count_obstacle_crossings((0.0, 0.0, -2.0), (0.0, 8.0, -2.0)) >= 1
    assert gm.count_obstacle_crossings((0.0, 0.0, -2.0), (0.0, 2.0, -2.0)) == 0

    belief = gm.new_belief_grid()
    new_g, new_l = gm.observe((0.0, 0.0, -2.0), sensor_radius_m=3.0, belief_grid=belief)
    assert new_g > 0 and new_l == new_g
    frontiers = GridMap.compute_frontiers(belief)
    assert int(np.count_nonzero(frontiers)) > 0

    patch = gm.extract_egocentric_patch((0.0, 0.0, -2.0), belief, patch_size=15)
    assert patch.shape == (3, 15, 15)
    assert patch[0, 7, 7] == 1.0  # center cell is explored free


def test_env_determinism_spaces_and_continuous():
    cfg = EnvConfig(n_uav=3, max_steps=30, width_m=24.0, height_m=24.0, stochastic_pdr=True)
    env1 = CommunicationAwareExplorationEnv(cfg)
    env2 = CommunicationAwareExplorationEnv(cfg)

    obs1, _ = env1.reset(seed=123)
    obs2, _ = env2.reset(seed=123)
    for ag in env1.possible_agents:
        assert env1.observation_space(ag).contains(obs1[ag])
        for k in obs1[ag]:
            np.testing.assert_array_equal(obs1[ag][k], obs2[ag][k])

    actions = {ag: idx + 1 for idx, ag in enumerate(env1.possible_agents)}
    o1, r1, t1, tr1, _ = env1.step(actions)
    o2, r2, t2, tr2, _ = env2.step(actions)
    assert r1 == r2 and t1 == t2 and tr1 == tr2
    for ag in env1.possible_agents:
        np.testing.assert_array_equal(o1[ag]["pose_ned"], o2[ag]["pose_ned"])

    # Continuous actions + Centralized wrapper
    cfg_c = EnvConfig(n_uav=2, max_steps=15, continuous_actions=True)
    cenv = CentralizedExplorationEnv(cfg_c)
    cobs, info = cenv.reset(seed=7)
    assert cenv.observation_space.contains(cobs)
    cobs2, rew, term, trunc, info2 = cenv.step(np.array([[0.5, 0.0], [0.0, 0.5]], dtype=np.float32))
    assert cobs2.shape == cobs.shape
    assert isinstance(rew, float)
    assert "metrics" in info2


def test_map_sync_respects_connectivity():
    # Single UAV with short comm range: once outside comm_range_m, global coverage grows
    # while gcs_coverage_pct freezes until it returns within range.
    cfg = EnvConfig(
        n_uav=1,
        max_steps=40,
        width_m=40.0,
        height_m=40.0,
        comm_range_m=5.0,
        procedural_obstacles=0,
        stochastic_pdr=False,
    )
    env = CommunicationAwareExplorationEnv(cfg)
    env.reset(seed=1)

    # Fly straight North (action=1) for 10 steps -> 10m away (> 5m comm range)
    for _ in range(10):
        env.step({"uav_1": 1})
    m_far = env.get_metrics()
    assert m_far["coverage_pct"] > m_far["gcs_coverage_pct"]
    assert m_far["disconnection_steps"] > 0

    # Fly South (action=5) back into range -> GCS coverage catches up
    for _ in range(8):
        env.step({"uav_1": 5})
    m_back = env.get_metrics()
    assert m_back["gcs_coverage_pct"] > m_far["gcs_coverage_pct"]


def test_baselines_and_stepping_speed():
    cfg = EnvConfig(
        n_uav=3,
        max_steps=80,
        width_m=30.0,
        height_m=30.0,
        comm_range_m=12.0,
        procedural_obstacles=4,
        stochastic_pdr=False,
    )
    env = CommunicationAwareExplorationEnv(cfg)

    t0 = time.perf_counter()
    rand_m = evaluate_policy(env, RandomPolicy(seed=0), n_episodes=3, base_seed=10)
    elapsed = time.perf_counter() - t0
    steps_per_sec = (3 * cfg.max_steps) / max(elapsed, 1e-6)

    frontier_m = evaluate_policy(
        env, DecentralizedFrontierPolicy(comm_aware=False, seed=0), n_episodes=3, base_seed=10
    )
    comm_frontier_m = evaluate_policy(
        env, DecentralizedFrontierPolicy(comm_aware=True, seed=0), n_episodes=3, base_seed=10
    )

    # Frontier beats random on coverage
    assert frontier_m["coverage_pct"] > rand_m["coverage_pct"]
    # Comm-aware frontier achieves strong connectivity
    assert comm_frontier_m["connectivity_ratio"] >= frontier_m["connectivity_ratio"]
    # Fast headless stepping (>150 steps/sec easily on CPU)
    assert steps_per_sec > 150.0, f"Too slow: {steps_per_sec:.1f} steps/sec"


def test_project_sdf_worlds_load_and_spawn_clear():
    from pathlib import Path

    worlds_dir = Path(__file__).resolve().parent.parent / "worlds"
    expected_worlds = [
        "urban_blocks",
        "disaster_sar",
        "warehouse_corridors",
        "comm_relay_canyon",
        "open_field_obstacles",
    ]
    spawns_ned = [gz_pose_to_ned(*p) for p in default_spawn_poses_enu(6, spacing_m=2.0)]

    for name in expected_worlds:
        sdf_path = worlds_dir / f"{name}.sdf"
        assert sdf_path.is_file(), f"Missing project world: {sdf_path}"
        gm = GridMap(width_m=40.0, height_m=40.0, resolution_m=0.5)
        n_obs = gm.load_sdf_obstacles(str(sdf_path))
        assert n_obs > 50, f"World {name} should have obstacle cells, got {n_obs}"
        for idx, (n, e, _d) in enumerate(spawns_ned, start=1):
            assert not gm.is_obstacle_ned(n, e, radius_m=0.75), (
                f"World {name} blocks spawn pose uav_{idx} at world_ned=({n}, {e})"
            )


def test_message_latency_queue_and_packet_loss():
    # Single UAV inside comm range with 2-step base + 1-step hop = 3-step delivery delay
    cfg = EnvConfig(
        n_uav=1,
        max_steps=20,
        width_m=30.0,
        height_m=30.0,
        comm_range_m=15.0,
        procedural_obstacles=0,
        stochastic_pdr=False,
        base_latency_steps=2,
        latency_per_hop_steps=1,
        retransmit_delay_on_low_pdr=False,
    )
    env = CommunicationAwareExplorationEnv(cfg)
    obs, _ = env.reset(seed=5)
    assert obs["uav_1"]["comm_state"].shape == (6,)
    gcs_cov_t0 = env.get_metrics()["gcs_coverage_pct"]

    # Step 1: UAV moves North, discovers new cells, packet enqueued for delivery at step 1 + 3 = 4
    env.step({"uav_1": 1})
    m1 = env.get_metrics()
    assert m1["coverage_pct"] > gcs_cov_t0
    assert m1["gcs_coverage_pct"] == gcs_cov_t0  # still in flight!
    assert m1["pending_messages"] >= 1

    # Steps 2 & 3: HOLD — packet from step 1 still in flight until step 4
    env.step({"uav_1": 0})
    env.step({"uav_1": 0})
    assert env.get_metrics()["gcs_coverage_pct"] == gcs_cov_t0

    # Step 4: packet from step 1 arrives at GCS
    env.step({"uav_1": 0})
    m4 = env.get_metrics()
    assert m4["gcs_coverage_pct"] > gcs_cov_t0
    assert m4["mean_latency_steps"] >= 2.0
    assert m4["mean_latency_ms"] >= 2.0 * cfg.step_dt_ms

    # Verify stochastic packet drops are tracked on marginal links
    cfg_loss = EnvConfig(
        n_uav=1,
        max_steps=30,
        width_m=40.0,
        height_m=40.0,
        comm_range_m=20.0,
        rssi_threshold_dbm=-68.0,  # marginal link near 10-15m
        procedural_obstacles=0,
        stochastic_pdr=True,
    )
    env_loss = CommunicationAwareExplorationEnv(cfg_loss)
    env_loss.reset(seed=99)
    for _ in range(18):
        env_loss.step({"uav_1": 1})
    ml = env_loss.get_metrics()
    assert ml["messages_sent"] >= ml["messages_delivered"]
    assert 0.0 <= ml["packet_delivery_ratio"] <= 1.0
