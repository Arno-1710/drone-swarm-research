"""Tests for M5 GPS-denied breadcrumb path memory and blackout reverse-replay."""

import json
from pathlib import Path
import sys
import types

import pytest

from tests.test_policy_runner import _ensure_ros2_stubs

REPO_ROOT = Path(__file__).resolve().parent.parent
SWARM_CONTROL_PKG_ROOT = REPO_ROOT / "ros2_ws" / "src" / "swarm_control"


def _import_resilient_nav():
    _ensure_ros2_stubs()
    pkg_str = str(SWARM_CONTROL_PKG_ROOT)
    if pkg_str not in sys.path:
        sys.path.insert(0, pkg_str)
    from swarm_control.resilient_nav import BreadcrumbTrail, ResilientNavigator  # type: ignore

    return BreadcrumbTrail, ResilientNavigator


def test_breadcrumb_trail_record_and_reverse_replay():
    BreadcrumbTrail, _ = _import_resilient_nav()
    trail = BreadcrumbTrail(spacing_m=1.5, arrival_radius_m=0.8, cruise_alt_m=2.0)

    # Record outbound path (0,0) -> (2,0) -> (4,0) -> (6,0)
    assert trail.record((0.0, 0.0, -2.0)) is True
    assert trail.record((0.5, 0.0, -2.0)) is False  # too close (< 1.5m)
    assert trail.record((2.0, 0.0, -2.0)) is True
    assert trail.record((4.0, 0.0, -2.0)) is True
    assert trail.record((6.0, 0.0, -2.0)) is True
    assert len(trail.breadcrumbs) == 4

    # Trigger simulated blackout
    trail.trigger_blackout()
    assert trail.blackout_active is True
    assert trail.returning is True
    assert trail.record((8.0, 0.0, -2.0)) is False  # frozen during blackout

    # Step reverse replay from (6, 0) -> (4, 0) -> (2, 0) -> (0, 0)
    wp, done = trail.next_target((6.0, 0.0, -2.0))
    assert wp == (4.0, 0.0, -2.0) and done is False

    wp, done = trail.next_target((4.1, 0.0, -2.0))
    assert wp == (2.0, 0.0, -2.0) and done is False

    wp, done = trail.next_target((2.1, 0.0, -2.0))
    assert wp == (0.0, 0.0, -2.0) and done is False

    wp, done = trail.next_target((0.2, 0.0, -2.0))
    assert wp == (0.0, 0.0, -2.0) and done is True
    assert trail.home_reached is True
    assert trail.returning is False


def test_resilient_navigator_node_blackout_experiment_10_runs():
    _, ResilientNavigator = _import_resilient_nav()

    for run_idx in range(10):
        node = ResilientNavigator()
        # Simulate UAV 1 flying out 6 m north
        for n_pos in (0.0, 2.0, 4.0, 6.0):
            odom = types.SimpleNamespace(
                pose=types.SimpleNamespace(
                    pose=types.SimpleNamespace(
                        position=types.SimpleNamespace(x=n_pos + 0.05 * run_idx, y=0.0, z=-2.0)
                    )
                )
            )
            node._subs["/uav_1/position"](odom)

        assert len(node.trails[1].breadcrumbs) == 4

        # Inject simulated blackout for uav_1
        node._subs["/resilient_nav/command"](
            types.SimpleNamespace(
                data=json.dumps({"action": "inject_blackout", "drone_id": 1})
            )
        )
        node._tick()

        pubs = node._pubs["/uav_1/mission"].published
        assert len(pubs) == 1
        assert pubs[0].header.frame_id == "world_ned"
        assert pubs[0].type == 3  # Mission.TYPE_GOTO
        assert pubs[0].name == "m5_breadcrumb_rtl"

        state = json.loads(node.state_pub.published[-1].data)
        assert state["uav_1"]["blackout_active"] is True
        assert state["uav_1"]["returning"] is True
