"""Unit tests for swarm_control.policy_runner."""

import json
from pathlib import Path
import sys
import types

import numpy as np
import pytest

REPO_ROOT = Path(__file__).resolve().parent.parent
SPEC_PATH = REPO_ROOT / "docs" / "marl_env_spec.json"
CKPT_PATH = REPO_ROOT / "results" / "checkpoints" / "mappo_comm_aware.pt"
SWARM_CONTROL_PKG_ROOT = REPO_ROOT / "ros2_ws" / "src" / "swarm_control"


def _ensure_ros2_stubs():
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

        class _DummyClock:
            def now(self):
                return types.SimpleNamespace(to_msg=lambda: types.SimpleNamespace(sec=0, nanosec=0))

        class _DummyPublisher:
            def __init__(self):
                self.published = []

            def publish(self, msg):
                self.published.append(msg)

        class _DummyNode:
            def __init__(self, *_a, **_k):
                self._params = {}
                self._subs = {}
                self._pubs = {}

            def declare_parameter(self, name, value):
                self._params[name] = types.SimpleNamespace(value=value)

            def get_parameter(self, name):
                return self._params[name]

            def create_subscription(self, _msg_type, topic, cb, _qos):
                self._subs[topic] = cb
                return cb

            def create_publisher(self, _msg_type, topic, _qos):
                pub = _DummyPublisher()
                self._pubs[topic] = pub
                return pub

            def create_timer(self, *_a, **_k):
                return None

            def get_clock(self):
                return _DummyClock()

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

    class _MissionMsg:
        TYPE_TAKEOFF = 1
        TYPE_LAND = 2
        TYPE_GOTO = 3
        TYPE_HOLD = 4
        TYPE_RETURN_HOME = 5

        def __init__(self):
            self.header = types.SimpleNamespace(stamp=None, frame_id="")
            self.drone_id = 0
            self.type = 0
            self.altitude_m = 0.0
            self.target_ned = [0.0, 0.0, 0.0]
            self.name = ""

    class _StringMsg:
        def __init__(self, data=""):
            self.data = data

    for mod_name, attrs in (
        ("nav_msgs", {}),
        ("nav_msgs.msg", {"Odometry": object, "OccupancyGrid": object}),
        ("std_msgs", {}),
        ("std_msgs.msg", {"String": _StringMsg, "Float32": object}),
        ("drone_control_interfaces", {}),
        ("drone_control_interfaces.msg", {"DroneState": object, "Mission": _MissionMsg}),
    ):
        if mod_name not in sys.modules:
            m = types.ModuleType(mod_name)
            for k, v in attrs.items():
                setattr(m, k, v)
            sys.modules[mod_name] = m


def _import_policy_runner():
    _ensure_ros2_stubs()
    pkg_str = str(SWARM_CONTROL_PKG_ROOT)
    if pkg_str not in sys.path:
        sys.path.insert(0, pkg_str)
    from swarm_control.policy_runner import PolicyRunner  # type: ignore

    return PolicyRunner


def _feed_telemetry(node, n_uav=3):
    positions = [(0.0, 0.0, -2.0), (2.0, 0.0, -2.0), (0.0, 2.0, -2.0)]
    for i in range(1, n_uav + 1):
        n, e, d = positions[i - 1]
        odom = types.SimpleNamespace(
            pose=types.SimpleNamespace(
                pose=types.SimpleNamespace(
                    position=types.SimpleNamespace(x=n, y=e, z=d)
                )
            )
        )
        node._subs[f"/uav_{i}/position"](odom)
        node._subs[f"/uav_{i}/status"](
            types.SimpleNamespace(armed=True, offboard=True)
        )

    net_payload = {
        "edges": [
            {"src": 0, "dst": 1, "connected": True, "pdr": 0.99, "rssi_dbm": -45.0},
            {"src": 0, "dst": 2, "connected": True, "pdr": 0.98, "rssi_dbm": -47.0},
            {"src": 0, "dst": 3, "connected": True, "pdr": 0.98, "rssi_dbm": -47.0},
            {"src": 1, "dst": 2, "connected": True, "pdr": 0.98, "rssi_dbm": -47.0},
            {"src": 1, "dst": 3, "connected": True, "pdr": 0.98, "rssi_dbm": -47.0},
            {"src": 2, "dst": 3, "connected": True, "pdr": 0.95, "rssi_dbm": -50.0},
        ]
    }
    node._subs["/swarm/network_state"](
        types.SimpleNamespace(data=json.dumps(net_payload))
    )


@pytest.mark.parametrize("policy_type", ["frontier", "mappo"])
def test_policy_runner_obs_and_mission_dispatch(policy_type):
    if policy_type == "mappo" and not CKPT_PATH.is_file():
        pytest.skip("mappo_comm_aware.pt checkpoint not found")

    PolicyRunner = _import_policy_runner()
    spec = json.loads(SPEC_PATH.read_text(encoding="utf-8"))

    node = PolicyRunner()
    if node.policy_type != policy_type:
        node.policy_type = policy_type
        node.policy = node._load_policy()

    _feed_telemetry(node, n_uav=3)

    # Check observation spec parity
    obs = node.build_observations()
    assert set(obs.keys()) == {"uav_1", "uav_2", "uav_3"}
    for uav_obs in obs.values():
        for key, s in spec["observation_space"].items():
            arr = uav_obs[key]
            assert str(arr.dtype) == s["dtype"]
            assert float(np.min(arr)) >= s["low"] - 1e-6
            assert float(np.max(arr)) <= s["high"] + 1e-6

    # Gated when auto_start=False
    node._step()
    for i in (1, 2, 3):
        assert len(node._pubs[f"/uav_{i}/mission"].published) == 0

    # Start via /policy_runner/command
    node._subs["/policy_runner/command"](
        types.SimpleNamespace(data=json.dumps({"action": "start"}))
    )
    node._step()

    total_published = sum(len(node._pubs[f"/uav_{i}/mission"].published) for i in (1, 2, 3))
    assert total_published >= 1
    for i in (1, 2, 3):
        for msg in node._pubs[f"/uav_{i}/mission"].published:
            assert msg.header.frame_id == "world_ned"
            assert msg.drone_id == i
            assert msg.type == 3  # Mission.TYPE_GOTO
            assert msg.target_ned[2] == pytest.approx(-node.cruise_alt_m)

    # Pause via /policy_runner/command
    node._subs["/policy_runner/command"](
        types.SimpleNamespace(data=json.dumps({"action": "stop"}))
    )
    prev_counts = [len(node._pubs[f"/uav_{i}/mission"].published) for i in (1, 2, 3)]
    node._step()
    after_counts = [len(node._pubs[f"/uav_{i}/mission"].published) for i in (1, 2, 3)]
    assert prev_counts == after_counts
