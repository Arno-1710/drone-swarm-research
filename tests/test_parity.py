"""Parity tests between marl_env, docs/marl_env_spec.json, and ROS 2 swarm_control."""

import json
import math
import os
import sys
import types
from pathlib import Path

import numpy as np
import pytest

from marl_env import CommModel, CommunicationAwareExplorationEnv, EnvConfig, GridMap
from marl_env.env import DISCRETE_DELTAS_NE
from marl_env.grid_map import (
    FREE,
    OBSTACLE,
    UNKNOWN,
    default_spawn_poses_enu as marl_spawn_poses,
    gz_pose_to_ned as marl_gz_to_ned,
    world_ned_to_map_enu as marl_ned_to_enu,
)

REPO_ROOT = Path(__file__).resolve().parent.parent
SPEC_PATH = REPO_ROOT / "docs" / "marl_env_spec.json"
SWARM_CONTROL_PKG_ROOT = REPO_ROOT / "ros2_ws" / "src" / "swarm_control"


def _ensure_ros2_stubs_if_missing():
    """Provide minimal rclpy/ROS msg stubs when running outside the ROS 2 container."""
    if "rclpy" not in sys.modules:
        rclpy_mod = types.ModuleType("rclpy")
        rclpy_node_mod = types.ModuleType("rclpy.node")
        rclpy_qos_mod = types.ModuleType("rclpy.qos")

        class _QoSProfile:
            def __init__(self, **_kwargs):
                pass

        class _DummyEnum:
            KEEP_LAST = 1
            BEST_EFFORT = 2
            VOLATILE = 3
            RELIABLE = 4
            TRANSIENT_LOCAL = 5

        class _DummyLogger:
            def info(self, *_a, **_k):
                pass

            def warn(self, *_a, **_k):
                pass

        class _DummyNode:
            def __init__(self, *_a, **_k):
                self._params = {}
                self._cbs = []

            def declare_parameter(self, name, value):
                self._params[name] = types.SimpleNamespace(value=value)

            def get_parameter(self, name):
                return self._params[name]

            def create_subscription(self, _msg_type, _topic, cb, _qos):
                self._cbs.append(cb)
                return cb

            def create_publisher(self, *_a, **_k):
                return types.SimpleNamespace(publish=lambda *_pa, **_pk: None)

            def create_timer(self, *_a, **_k):
                return None

            def get_logger(self):
                return _DummyLogger()

        rclpy_qos_mod.QoSProfile = _QoSProfile
        rclpy_qos_mod.HistoryPolicy = _DummyEnum
        rclpy_qos_mod.ReliabilityPolicy = _DummyEnum
        rclpy_qos_mod.DurabilityPolicy = _DummyEnum
        rclpy_node_mod.Node = _DummyNode
        rclpy_mod.node = rclpy_node_mod
        rclpy_mod.qos = rclpy_qos_mod

        sys.modules["rclpy"] = rclpy_mod
        sys.modules["rclpy.node"] = rclpy_node_mod
        sys.modules["rclpy.qos"] = rclpy_qos_mod

    for mod_name, attrs in (
        ("nav_msgs", {}),
        ("nav_msgs.msg", {"Odometry": object, "OccupancyGrid": object}),
        ("std_msgs", {}),
        ("std_msgs.msg", {"String": object, "Float32": object}),
        ("drone_control_interfaces", {}),
        ("drone_control_interfaces.msg", {"DroneState": object}),
    ):
        if mod_name not in sys.modules:
            m = types.ModuleType(mod_name)
            for k, v in attrs.items():
                setattr(m, k, v)
            sys.modules[mod_name] = m


def _import_swarm_control():
    _ensure_ros2_stubs_if_missing()
    pkg_str = str(SWARM_CONTROL_PKG_ROOT)
    if pkg_str not in sys.path:
        sys.path.insert(0, pkg_str)
    from swarm_control import exploration_map, frames, network_monitor  # type: ignore

    return frames, network_monitor, exploration_map


def test_spec_matches_env_spaces_and_actions():
    spec = json.loads(SPEC_PATH.read_text(encoding="utf-8"))

    cfg = EnvConfig(n_uav=4, obs_patch_size=15)
    env = CommunicationAwareExplorationEnv(cfg)
    obs, _ = env.reset(seed=7)

    # Action space parity
    assert env.action_space("uav_1").n == spec["action_space"]["discrete_n"]
    assert len(DISCRETE_DELTAS_NE) == len(spec["action_space"]["discrete_deltas_ne"])
    for actual, expected in zip(DISCRETE_DELTAS_NE, spec["action_space"]["discrete_deltas_ne"]):
        assert actual[0] == pytest.approx(expected[0], abs=1e-12)
        assert actual[1] == pytest.approx(expected[1], abs=1e-12)

    cont_env = CommunicationAwareExplorationEnv(EnvConfig(continuous_actions=True))
    act_space = cont_env.action_space("uav_1")
    assert list(act_space.shape) == spec["action_space"]["continuous_shape"]

    # Observation dict parity
    obs_spec = spec["observation_space"]
    uav_obs = obs["uav_1"]
    assert set(uav_obs.keys()) == set(obs_spec.keys())

    n_other = max(1, cfg.n_uav - 1)
    expected_shapes = {
        "pose_ned": tuple(obs_spec["pose_ned"]["shape"]),
        "local_map": (3, cfg.obs_patch_size, cfg.obs_patch_size),
        "frontier_radar": tuple(obs_spec["frontier_radar"]["shape"]),
        "comm_state": tuple(obs_spec["comm_state"]["shape"]),
        "neighbor_rel": (n_other, 4),
        "action_mask": tuple(obs_spec["action_mask"]["shape"]),
    }
    for key, s in obs_spec.items():
        arr = uav_obs[key]
        assert arr.shape == expected_shapes[key], f"{key} shape mismatch"
        assert str(arr.dtype) == s["dtype"], f"{key} dtype mismatch"
        assert float(np.min(arr)) >= s["low"] - 1e-6, f"{key} below low"
        assert float(np.max(arr)) <= s["high"] + 1e-6, f"{key} above high"

    # Grid & comm constants parity
    assert UNKNOWN == spec["grid"]["cell_values"]["UNKNOWN"]
    assert FREE == spec["grid"]["cell_values"]["FREE"]
    assert OBSTACLE == spec["grid"]["cell_values"]["OBSTACLE"]
    assert cfg.tx_power_dbm == spec["comm_model"]["default_tx_power_dbm"]
    assert cfg.path_loss_exp == spec["comm_model"]["default_path_loss_exp"]
    assert cfg.rssi_threshold_dbm == spec["comm_model"]["default_rssi_threshold_dbm"]


def test_frame_conversions_and_spawn_poses_parity():
    frames, _, _ = _import_swarm_control()

    sample_poses = [
        (0.0, 0.0, 0.0),
        (3.5, -4.2, 2.0),
        (-12.25, 8.75, -1.5),
    ]
    for gx, gy, gz in sample_poses:
        assert marl_gz_to_ned(gx, gy, gz) == frames.gz_pose_to_ned(gx, gy, gz)
        n, e, d = marl_gz_to_ned(gx, gy, gz)
        assert marl_ned_to_enu(n, e, d) == frames.world_ned_to_map_enu(n, e, d)
        assert marl_ned_to_enu(n, e, d) == pytest.approx((gx, gy, gz))

    for n_uav in (1, 2, 3, 5):
        m_poses = marl_spawn_poses(n_uav)
        f_poses = frames.default_spawn_poses_enu(n_uav)
        assert len(m_poses) == len(f_poses) == n_uav
        for mp, fp in zip(m_poses, f_poses):
            assert list(mp) == fp


def test_comm_model_parity_with_network_monitor():
    _, network_monitor, _ = _import_swarm_control()

    comm_range = 18.0
    comm = CommModel(
        comm_range_m=comm_range,
        gcs_pos_ned=(0.0, 0.0, 0.0),
        tx_power_dbm=20.0,
        path_loss_exp=2.4,
        rssi_threshold_dbm=-85.0,
        obstacle_attenuation_db=0.0,
    )
    nm = network_monitor.NetworkMonitor()
    nm.comm_range = comm_range

    p_origin = (0.0, 0.0, -2.0)
    test_targets = [
        (0.0, 0.0, -2.0),    # 0 m (d_eff clamped to 1.0)
        (5.0, 0.0, -2.0),    # close in-range
        (17.5, 0.0, -2.0),   # near comm_range edge
        (20.0, 0.0, -2.0),   # > comm_range, <= 1.25 * comm_range (PDR > 0, disconnected)
        (25.0, 0.0, -2.0),   # > 1.25 * comm_range (PDR == 0)
    ]
    for target in test_targets:
        m_marl = comm.link_metrics(1, 2, p_origin, target, obstacle_hits=0)
        m_ros = nm._link_metrics(p_origin, target)
        assert m_marl.dist_m == m_ros["dist_m"]
        assert m_marl.rssi_dbm == m_ros["rssi_dbm"]
        assert m_marl.connected is m_ros["connected"]
        assert m_marl.pdr == pytest.approx(m_ros["pdr"], abs=1e-3)


def test_sdf_world_and_exploration_map_parity():
    _, _, exploration_map = _import_swarm_control()
    worlds_dir = REPO_ROOT / "worlds"
    sdf_files = sorted(worlds_dir.glob("*.sdf"))
    assert len(sdf_files) == 5

    for sdf_path in sdf_files:
        gm = GridMap(width_m=40.0, height_m=40.0, resolution_m=0.5)
        n_obs_marl = gm.load_sdf_obstacles(str(sdf_path))

        em = exploration_map.ExplorationMap()
        em._load_sdf_obstacles(str(sdf_path))
        em.free_total = max(1, em.cols * em.rows - len(em._static_obstacles))

        assert gm.cols == em.cols
        assert gm.rows == em.rows
        assert gm.origin_x == em.origin_x
        assert gm.origin_y == em.origin_y
        assert n_obs_marl == len(em._static_obstacles)
        assert gm.free_total == em.free_total

        # Compare flattened occupancy grid (-1 unknown, 100 obstacle)
        assert gm.grid.ravel().tolist() == em.grid

        # Compare sensing clear at an obstacle-free point (0, 0, -2)
        belief = gm.new_belief_grid()
        gm.observe((0.0, 0.0, -2.0), sensor_radius_m=4.0, belief_grid=belief)

        pos_cb = em._make_pos_cb(1)
        odom_msg = types.SimpleNamespace(
            pose=types.SimpleNamespace(
                pose=types.SimpleNamespace(
                    position=types.SimpleNamespace(x=0.0, y=0.0, z=-2.0)
                )
            )
        )
        pos_cb(odom_msg)

        assert gm.grid.ravel().tolist() == em.grid
        assert gm.coverage_pct() == pytest.approx(100.0 * em.explored_cells / em.free_total, abs=1e-9)
