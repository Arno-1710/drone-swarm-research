"""M5 GPS-Denied Resilient Navigation (/resilient_nav) for swarm_control.

Simulation-only fault-injection and path-memory return-home controller:
  - Records world_ned breadcrumb waypoints per UAV while GNSS/C2 are healthy.
  - Accepts simulation-only blackout / return commands on /resilient_nav/command
    (JSON: {"action": "inject_blackout|clear_blackout|return_home", "drone_id": 1|0}).
  - On blackout or return_home, replays recorded breadcrumbs in reverse order
    via Mission.TYPE_GOTO (frame_id='world_ned') on /uav_N/mission, finishing at
    the UAV's home origin.
  - Publishes per-UAV navigation mode & breadcrumb status on /resilient_nav/state.
"""

import json
import math
from typing import Any, Dict, List, Tuple

import rclpy
from rclpy.node import Node

from drone_control_interfaces.msg import DroneState, Mission
from nav_msgs.msg import Odometry
from std_msgs.msg import String

from swarm_control.frames import BEST_EFFORT_QOS


class BreadcrumbTrail:
    """Pure-Python path-memory breadcrumb recorder and reverse-replay state machine."""

    def __init__(
        self,
        spacing_m: float = 1.5,
        arrival_radius_m: float = 0.8,
        cruise_alt_m: float = 2.0,
    ):
        self.spacing_m = float(spacing_m)
        self.arrival_radius_m = float(arrival_radius_m)
        self.cruise_alt_m = float(cruise_alt_m)
        self.breadcrumbs: List[Tuple[float, float, float]] = []
        self.blackout_active: bool = False
        self.returning: bool = False
        self.home_reached: bool = False
        self._replay_idx: int = -1

    def record(self, pos_ned: Tuple[float, float, float]) -> bool:
        """Record a breadcrumb if healthy, not returning, and >= spacing_m from last."""
        if self.blackout_active or self.returning:
            return False
        if not self.breadcrumbs:
            self.breadcrumbs.append(pos_ned)
            return True
        last = self.breadcrumbs[-1]
        dist = math.hypot(pos_ned[0] - last[0], pos_ned[1] - last[1])
        if dist >= self.spacing_m:
            self.breadcrumbs.append(pos_ned)
            return True
        return False

    def trigger_blackout(self) -> None:
        self.blackout_active = True
        self.start_return()

    def clear_blackout(self) -> None:
        self.blackout_active = False
        self.returning = False

    def start_return(self) -> None:
        self.returning = True
        self.home_reached = False
        self._replay_idx = len(self.breadcrumbs) - 1

    def next_target(
        self, current_ned: Tuple[float, float, float]
    ) -> Tuple[Tuple[float, float, float], bool]:
        """Return (target_ned, finished) for reverse-replay return-home."""
        if not self.breadcrumbs:
            return (0.0, 0.0, -self.cruise_alt_m), True

        while self._replay_idx >= 0:
            wp = self.breadcrumbs[self._replay_idx]
            dist = math.hypot(current_ned[0] - wp[0], current_ned[1] - wp[1])
            if dist <= self.arrival_radius_m:
                if self._replay_idx == 0:
                    self.home_reached = True
                    self.returning = False
                    return (wp[0], wp[1], -self.cruise_alt_m), True
                self._replay_idx -= 1
                continue
            return (wp[0], wp[1], -self.cruise_alt_m), False

        self.home_reached = True
        self.returning = False
        home = self.breadcrumbs[0]
        return (home[0], home[1], -self.cruise_alt_m), True


class ResilientNavigator(Node):
    """ROS 2 node managing M5 breadcrumb path memory and blackout return-home."""

    def __init__(self):
        super().__init__("resilient_nav")
        self.declare_parameter("n_uav", 3)
        self.declare_parameter("breadcrumb_spacing_m", 1.5)
        self.declare_parameter("arrival_radius_m", 0.8)
        self.declare_parameter("cruise_alt_m", 2.0)
        self.declare_parameter("tick_period_sec", 0.5)

        self.n = int(self.get_parameter("n_uav").value)
        spacing = float(self.get_parameter("breadcrumb_spacing_m").value)
        arrival = float(self.get_parameter("arrival_radius_m").value)
        self.cruise_alt_m = float(self.get_parameter("cruise_alt_m").value)
        tick_sec = float(self.get_parameter("tick_period_sec").value)

        self.trails: Dict[int, BreadcrumbTrail] = {
            i: BreadcrumbTrail(spacing, arrival, self.cruise_alt_m)
            for i in range(1, self.n + 1)
        }
        self.positions_ned: Dict[int, Tuple[float, float, float]] = {}
        self.statuses: Dict[int, Any] = {}
        self.mission_pubs: Dict[int, Any] = {}

        for i in range(1, self.n + 1):
            ns = f"/uav_{i}"
            self.create_subscription(
                Odometry, f"{ns}/position", self._make_pos_cb(i), BEST_EFFORT_QOS
            )
            self.create_subscription(
                DroneState, f"{ns}/status", self._make_status_cb(i), BEST_EFFORT_QOS
            )
            self.mission_pubs[i] = self.create_publisher(Mission, f"{ns}/mission", 10)

        self.create_subscription(String, "/resilient_nav/command", self._on_command, 10)
        self.state_pub = self.create_publisher(String, "/resilient_nav/state", 10)
        self.create_timer(tick_sec, self._tick)
        self.get_logger().info(f"resilient_nav up for {self.n} UAVs (simulation-only M5)")

    def _make_pos_cb(self, uid: int):
        def cb(msg: Odometry):
            p = msg.pose.pose.position
            pos = (float(p.x), float(p.y), float(p.z))
            self.positions_ned[uid] = pos
            st = self.statuses.get(uid)
            # Only record airborne breadcrumbs once armed & offboard (or if status absent in tests)
            if st is None or (getattr(st, "armed", False) and getattr(st, "offboard", False)):
                self.trails[uid].record(pos)

        return cb

    def _make_status_cb(self, uid: int):
        def cb(msg: DroneState):
            self.statuses[uid] = msg

        return cb

    def _on_command(self, msg: String):
        try:
            cmd = json.loads(msg.data)
        except json.JSONDecodeError as exc:
            self.get_logger().warn(f"invalid /resilient_nav/command JSON: {exc}")
            return
        action = str(cmd.get("action", "")).lower()
        target_id = int(cmd.get("drone_id", 0))
        targets = range(1, self.n + 1) if target_id == 0 else [target_id]

        for uid in targets:
            trail = self.trails.get(uid)
            if trail is None:
                continue
            if action == "inject_blackout":
                trail.trigger_blackout()
                self.get_logger().info(f"uav_{uid}: simulated GNSS/C2 blackout -> reverse-replay RTL")
            elif action == "clear_blackout":
                trail.clear_blackout()
                self.get_logger().info(f"uav_{uid}: simulated blackout cleared")
            elif action == "return_home":
                trail.start_return()
                self.get_logger().info(f"uav_{uid}: reverse-replay return_home started")
            else:
                self.get_logger().warn(f"unknown resilient_nav action: {action}")

    def _tick(self):
        state_payload: Dict[str, Any] = {}
        for uid in range(1, self.n + 1):
            trail = self.trails[uid]
            pos = self.positions_ned.get(uid)
            if trail.returning and pos is not None:
                target_ned, finished = trail.next_target(pos)
                m = Mission()
                m.header.stamp = self.get_clock().now().to_msg()
                m.header.frame_id = "world_ned"
                m.drone_id = uid
                m.type = int(Mission.TYPE_GOTO)
                m.altitude_m = self.cruise_alt_m
                m.target_ned = [target_ned[0], target_ned[1], target_ned[2]]
                m.name = "m5_breadcrumb_rtl" if not finished else "m5_home_reached"
                self.mission_pubs[uid].publish(m)

            state_payload[f"uav_{uid}"] = {
                "breadcrumbs": len(trail.breadcrumbs),
                "blackout_active": trail.blackout_active,
                "returning": trail.returning,
                "home_reached": trail.home_reached,
            }

        msg = String()
        msg.data = json.dumps(state_payload)
        self.state_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = ResilientNavigator()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
