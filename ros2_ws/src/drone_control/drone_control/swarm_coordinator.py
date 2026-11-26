"""Centralized swarm coordinator (Milestone 4).

Orchestrates N drones through the M2 service seam (drone_control_server
services + DroneState telemetry). It is autopilot-AGNOSTIC: it never imports
px4_msgs and never touches /fmu topics — it only calls services and subscribes
to standardized state, so it works with any backend and any number of drones.

First behavior: LEADER-FOLLOWER with a spacing offset.
  * The leader flies a configurable waypoint list.
  * The leader's setpoint is slew-limited to `leader_speed` m/s; followers
    track that smooth command so they can keep formation instead of chasing a
    sprinting leader (which caused a verified mid-air collision at 3 m/s).
  * The follower continuously holds `spacing` metres from the leader.

Frames (the subtle part):
  Each PX4 SITL instance has its OWN local NED origin at its spawn point. So
  the leader and follower report positions in DIFFERENT frames. To command the
  follower to a world position, we convert:
      follower_target(in follower frame)
          = leader_pos(in leader frame) + spacing - frame_offset
  where frame_offset is the follower's origin relative to the leader's origin,
  in NED. For the default spawn (drone0 at Gazebo 0,0; drone1 at Gazebo 0,2)
  that is NED (2, 0, 0). Gazebo ENU (x=E,y=N,z=Up) -> NED (y, x, -z).

Phases: IDLE -> TAKEOFF -> FOLLOW (leader runs waypoints, follower mirrors)
        -> LAND.

Services called (per drone, in its ROS namespace):
    ~/takeoff  ~/goto  ~/land
Telemetry subscribed (per drone):
    ~/state    (DroneState: position_ned, armed, offboard)
"""

import math
from enum import IntEnum

import rclpy
from rclpy.node import Node

from drone_control_interfaces.msg import DroneState
from drone_control_interfaces.srv import Takeoff, GoTo, Land


class Phase(IntEnum):
    IDLE = 0
    TAKEOFF = 1
    FOLLOW = 2
    HOLD = 3      # leader finished waypoints; followers still track (settle)
    LAND = 4
    DONE = 5


def gz_pose_to_ned(gx: float, gy: float, gz: float):
    """Gazebo ENU spawn pose (x=East, y=North, z=Up) -> NED offset (N, E, Down)."""
    return (gy, gx, -gz)


class SwarmCoordinator(Node):
    """Drives a leader along waypoints while a follower holds an offset."""

    def __init__(self):
        super().__init__("swarm_coordinator")

        # --- parameters -----------------------------------------------------
        # Drone ROS namespaces (must match the drone_server __ns values).
        self.declare_parameter("drones", ["drone1", "drone2"])
        # Index (into `drones`) of the leader.
        self.declare_parameter("leader_index", 0)
        # Desired follower offset from leader, in the LEADER's NED frame (m).
        self.declare_parameter("spacing", [2.0, 0.0, 0.0])
        # Leader waypoint list, flattened [x0,y0,z0, x1,y1,z1, ...] in leader NED.
        self.declare_parameter(
            "waypoints", [3.0, 0.0, -2.0,
                          3.0, 3.0, -2.0,
                          0.0, 3.0, -2.0,
                          0.0, 0.0, -2.0])
        # Takeoff altitude (m, positive up).
        self.declare_parameter("takeoff_alt", 2.0)
        # Control loop rate (Hz). This is how often we refresh goto targets;
        # PX4Interface streams the setpoint at 20 Hz regardless.
        self.declare_parameter("rate", 5.0)
        # Per-drone Gazebo spawn pose (x,y,z) -> used to derive each drone's
        # local-frame origin. Index-aligned with `drones`.
        # drone1 -> (0,0,0), drone2 -> (0,2,0)  (matches start_sim_multi.sh).
        self.declare_parameter("spawn_poses", [0.0, 0.0, 0.0,
                                               0.0, 2.0, 0.0])
        # Leader setpoint slew rate (m/s). PX4 would otherwise sprint to each
        # waypoint (~2-3 m/s here) and outrun the follower, which only reacts
        # to the leader's measured position. With 2 m spacing a 1 s lag made
        # the leader fly through the follower (verified: 0.08 m separation).
        # 1.0 m/s keeps the follower within a few decimetres of its slot.
        self.declare_parameter("leader_speed", 1.0)
        # How close (m, horizontal) before advancing to the next waypoint.
        self.declare_parameter("waypoint_radius", 0.4)
        # Altitude tolerance (m) to consider takeoff complete.
        self.declare_parameter("alt_tolerance", 0.25)
        # Settle time (s) spent in HOLD after the leader reaches its final
        # waypoint, so the follower converges on its spacing offset BEFORE we
        # command LAND. Without this the follower is left mid-track and lands
        # wherever it happened to be (the M4 flight data showed exactly this).
        self.declare_parameter("hold_settle_sec", 3.0)

        gp = self.get_parameter
        self._drones = list(gp("drones").get_parameter_value().string_array_value)
        self._leader_idx = gp("leader_index").get_parameter_value().integer_value
        self._spacing = list(gp("spacing").get_parameter_value().double_array_value)
        wps = list(gp("waypoints").get_parameter_value().double_array_value)
        self._takeoff_alt = gp("takeoff_alt").get_parameter_value().double_value
        self._rate = gp("rate").get_parameter_value().double_value
        sp = list(gp("spawn_poses").get_parameter_value().double_array_value)
        self._leader_speed = gp("leader_speed").get_parameter_value().double_value
        self._wp_radius = gp("waypoint_radius").get_parameter_value().double_value
        self._alt_tol = gp("alt_tolerance").get_parameter_value().double_value
        self._hold_settle = gp("hold_settle_sec").get_parameter_value().double_value

        # Reshape flattened waypoint list into [ [x,y,z], ... ].
        self._waypoints = [wps[i:i + 3] for i in range(0, len(wps), 3)]

        # Compute each drone's local-frame origin (NED) from its spawn pose,
        # relative to the leader's origin. This is the frame_offset used to
        # convert leader-frame targets into each follower's own frame.
        sp_rows = [sp[i:i + 3] for i in range(0, len(sp), 3)]
        sp_ned = [gz_pose_to_ned(*r) for r in sp_rows]
        leader_origin = sp_ned[self._leader_idx]
        self._frame_offset = [
            (o[0] - leader_origin[0], o[1] - leader_origin[1], o[2] - leader_origin[2])
            for o in sp_ned
        ]

        # --- per-drone clients + telemetry ---------------------------------
        # service[name] = {srv_type_name: client}; state[name] = latest DroneState.
        # NOTE: named _srv (NOT _clients) — rclpy's Node uses the private
        # attribute _clients internally for its executor; shadowing it breaks
        # create_client (it does self._clients.append(...)). Same trap as the
        # M2 CLI. srv[name][op] = service client.
        self._srv = {d: {} for d in self._drones}
        self._state = {d: None for d in self._drones}
        base_of = lambda d: f"/{d}/drone_control_server"
        for d in self._drones:
            base = base_of(d)
            self._srv[d]["takeoff"] = self.create_client(
                Takeoff, f"{base}/takeoff")
            self._srv[d]["goto"] = self.create_client(
                GoTo, f"{base}/goto")
            self._srv[d]["land"] = self.create_client(
                Land, f"{base}/land")
            self.create_subscription(DroneState, f"{base}/state",
                                     self._make_state_cb(d), 10)

        # --- state machine --------------------------------------------------
        self._phase = Phase.IDLE
        self._wp_index = 0
        self._hold_start = None   # time entering HOLD (for the settle dwell)
        # Slew-limited leader setpoint, seeded from the measured position when
        # FOLLOW starts. Followers track THIS (not the measured leader pos) so
        # they get a smooth feed-forward target instead of chasing a sprint.
        self._leader_cmd = None

        self.create_timer(1.0 / max(self._rate, 0.5), self._tick)

        self.get_logger().info(
            f"swarm_coordinator up: leader={self._drones[self._leader_idx]} "
            f"followers={[d for i, d in enumerate(self._drones) if i != self._leader_idx]} "
            f"spacing={self._spacing} frame_offsets={self._frame_offset}")

    # --- telemetry ---------------------------------------------------------
    def _make_state_cb(self, name: str):
        def cb(msg: DroneState):
            self._state[name] = msg
        return cb

    def _pos(self, name: str):
        s = self._state.get(name)
        if s is None:
            return None
        return list(s.position_ned)

    # --- service call helpers (fire-and-forget) ----------------------------
    def _call_takeoff(self, name: str, alt: float):
        req = Takeoff.Request()
        req.altitude = float(alt)
        self._srv[name]["takeoff"].call_async(req)

    def _call_goto(self, name: str, x: float, y: float, z: float):
        req = GoTo.Request()
        req.x, req.y, req.z = float(x), float(y), float(z)
        self._srv[name]["goto"].call_async(req)

    def _call_land(self, name: str):
        self._srv[name]["land"].call_async(Land.Request())

    # --- public start ------------------------------------------------------
    def start(self):
        """Begin the mission (takeoff -> follow -> land)."""
        if self._phase == Phase.IDLE:
            self._phase = Phase.TAKEOFF
            for d in self._drones:
                self._call_takeoff(d, self._takeoff_alt)
            self.get_logger().info(
                f"Phase TAKEOFF -> all to {self._takeoff_alt:.1f} m")
        else:
            self.get_logger().warn(f"start() ignored in phase {self._phase.name}")

    # --- main control tick -------------------------------------------------
    def _tick(self):
        if self._phase == Phase.TAKEOFF:
            self._tick_takeoff()
        elif self._phase == Phase.FOLLOW:
            self._tick_follow()
        elif self._phase == Phase.HOLD:
            self._tick_hold()
        elif self._phase == Phase.LAND:
            self._tick_land()
        # IDLE / DONE: do nothing.

    def _all_at_altitude(self) -> bool:
        target_z = -abs(self._takeoff_alt)  # NED: up is negative
        for d in self._drones:
            p = self._pos(d)
            if p is None or abs(p[2] - target_z) > self._alt_tol:
                return False
        return True

    def _tick_takeoff(self):
        if self._all_at_altitude():
            self._phase = Phase.FOLLOW
            self._wp_index = 0
            self.get_logger().info("Phase FOLLOW (leader runs waypoints)")
        # else: keep holding; PX4 is climbing.

    def _leader_name(self) -> str:
        return self._drones[self._leader_idx]

    def _track_followers(self, lpos):
        """Command every follower to hold `spacing` from the leader, converted
        into that follower's own local frame via its frame_offset. This is the
        core leader-follower behaviour and runs every tick in FOLLOW and HOLD,
        so a follower is NEVER left without an active setpoint."""
        for i, d in enumerate(self._drones):
            if i == self._leader_idx:
                continue
            off = self._frame_offset[i]
            tx = lpos[0] + self._spacing[0] - off[0]
            ty = lpos[1] + self._spacing[1] - off[1]
            tz = lpos[2] + self._spacing[2] - off[2]
            self._call_goto(d, tx, ty, tz)

    def _tick_follow(self):
        leader = self._leader_name()
        lpos = self._pos(leader)
        if lpos is None:
            return

        # Seed the slew-limited setpoint at the leader's measured position.
        if self._leader_cmd is None:
            self._leader_cmd = list(lpos)

        # Leader: slew the COMMANDED setpoint toward the current waypoint at
        # leader_speed so the follower can keep formation (PX4's step response
        # would otherwise outpace it and cause a mid-air collision).
        if self._wp_index < len(self._waypoints):
            wp = self._waypoints[self._wp_index]
            dx = wp[0] - self._leader_cmd[0]
            dy = wp[1] - self._leader_cmd[1]
            dz = wp[2] - self._leader_cmd[2]
            dist = math.sqrt(dx * dx + dy * dy + dz * dz)
            step = self._leader_speed / max(self._rate, 0.5)
            if dist <= step or dist == 0.0:
                self._leader_cmd = list(wp)
            else:
                self._leader_cmd = [
                    self._leader_cmd[0] + dx / dist * step,
                    self._leader_cmd[1] + dy / dist * step,
                    self._leader_cmd[2] + dz / dist * step,
                ]
            self._call_goto(leader, *self._leader_cmd)

            # Advance when the ACTUAL leader is close enough horizontally.
            if math.hypot(lpos[0] - wp[0], lpos[1] - wp[1]) < self._wp_radius:
                self.get_logger().info(
                    f"leader reached wp {self._wp_index} -> next")
                self._wp_index += 1

        # Followers: track the smooth commanded position, not the measured one.
        self._track_followers(self._leader_cmd)

        # Leader finished the path -> HOLD so the follower settles on its
        # offset before we land (do NOT jump straight to LAND).
        if self._wp_index >= len(self._waypoints):
            self._phase = Phase.HOLD
            self._hold_start = self.get_clock().now().nanoseconds
            self.get_logger().info(
                f"Phase HOLD (follower settling {self._hold_settle:.1f}s)")

    def _tick_hold(self):
        """Leader hovers at its final waypoint; followers keep tracking so they
        converge on the spacing offset. After the settle dwell, land everyone."""
        lpos = self._pos(self._leader_name())
        if lpos is not None:
            self._track_followers(lpos)

        if self._hold_start is None:
            return
        elapsed = (self.get_clock().now().nanoseconds - self._hold_start) / 1e9
        if elapsed >= self._hold_settle:
            self._phase = Phase.LAND
            self.get_logger().info("Phase LAND (all drones)")
            for d in self._drones:
                self._call_land(d)

    def _tick_land(self):
        # Wait until everyone is near the ground (z ~ 0), then finish.
        for d in self._drones:
            p = self._pos(d)
            if p is None or abs(p[2]) > 0.3:
                return
        self._phase = Phase.DONE
        self.get_logger().info("Mission DONE (all landed)")


def main(args=None):
    rclpy.init(args=args)
    node = SwarmCoordinator()
    # By default the mission starts EXPLICITLY (a `std_msgs/Empty` on
    # ~/start, or `ros2 service call` on any drone), so you can take a
    # clean "before" snapshot and nothing launches unexpectedly on boot.
    # Pass -p auto_start:=true to launch unattended (CI / headless demos).
    node.declare_parameter("auto_start", False)
    if node.get_parameter("auto_start").get_parameter_value().bool_value:
        node.get_logger().info("auto_start=true -> launching mission in 2s")
        node.create_timer(2.0, node.start)
    else:
        from std_msgs.msg import Empty
        node.create_subscription(
            Empty, "~/start", lambda _msg: node.start(), 10)
        start_topic = f"{node.get_namespace().rstrip('/')}/{node.get_name()}/start"
        node.get_logger().info(
            "Waiting for mission start. Trigger with:\n"
            f"  ros2 topic pub --once {start_topic} std_msgs/msg/Empty '{{}}'\n"
            "  (or call node.start() )")
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        try:
            node.destroy_node()
        except Exception:  # noqa: BLE001
            pass
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:  # noqa: BLE001
            pass


if __name__ == "__main__":
    main()
