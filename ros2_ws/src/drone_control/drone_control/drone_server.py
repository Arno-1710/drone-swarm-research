"""High-level drone control server (Milestone 2).

Exposes the standard command interface as ROS 2 services and publishes
standardized telemetry.  This node is autopilot-AGNOSTIC: it talks only
to a DroneInterface.  The concrete backend (PX4 today, ArduPilot later)
is chosen by the `~backend` parameter and instantiated behind the seam.

Services (relative to node namespace, default /drone_control_server):
    ~/takeoff  (drone_control_interfaces/srv/Takeoff)
    ~/goto     (drone_control_interfaces/srv/GoTo)
    ~/move     (drone_control_interfaces/srv/Move)
    ~/land     (drone_control_interfaces/srv/Land)
    ~/hold     (drone_control_interfaces/srv/Hold)
    ~/arm      (drone_control_interfaces/srv/Arm)

Telemetry:
    ~/state    (drone_control_interfaces/msg/DroneState)  at ~10 Hz

Parameters:
    ~backend   (string, default "px4")  which DroneInterface to load
    ~namespace (string, default "")     PX4 DDS namespace ("" = /fmu)
    ~drone_id  (int,    default 1)      identity for multi-drone (M3)
"""

import rclpy
from rclpy.node import Node

from drone_control_interfaces.srv import Arm, Takeoff, GoTo, Move, Land, Hold
from drone_control_interfaces.msg import DroneState as DroneStateMsg

from drone_control.drone_interface import DroneInterface
from drone_control.px4_interface import PX4Interface


class DroneControlServer(Node):
    """ROS 2 service façade over an autopilot-agnostic DroneInterface."""

    def __init__(self):
        super().__init__("drone_control_server")

        # --- parameters -----------------------------------------------------
        self.declare_parameter("backend", "px4")
        self.declare_parameter("namespace", "")
        self.declare_parameter("drone_id", 1)
        # MAV_SYS_ID PX4 filters commands on (Milestone 3: = PX4 instance+1).
        # Default -1 == "unset" -> PX4Interface falls back to drone_id.
        self.declare_parameter("target_system", -1)

        backend = self.get_parameter("backend").get_parameter_value().string_value
        namespace = self.get_parameter("namespace").get_parameter_value().string_value
        drone_id = self.get_parameter("drone_id").get_parameter_value().integer_value
        ts = self.get_parameter("target_system").get_parameter_value().integer_value
        target_system = None if ts < 0 else ts

        # --- backend selection (the ONE place that knows concrete types) -----
        if backend == "px4":
            self._drone: DroneInterface = PX4Interface(
                self, namespace=namespace, drone_id=drone_id,
                target_system=target_system)
        else:
            raise ValueError(
                f"Unknown backend '{backend}'. Available: px4 "
                "(add ardupilot here in a future milestone)")

        # --- services -------------------------------------------------------
        self.create_service(Takeoff, "~/takeoff", self._on_takeoff)
        self.create_service(GoTo, "~/goto", self._on_goto)
        self.create_service(Move, "~/move", self._on_move)
        self.create_service(Land, "~/land", self._on_land)
        self.create_service(Hold, "~/hold", self._on_hold)
        self.create_service(Arm, "~/arm", self._on_arm)

        # --- telemetry ------------------------------------------------------
        self._state_pub = self.create_publisher(
            DroneStateMsg, "~/state", 10)
        self.create_timer(0.1, self._publish_state)  # 10 Hz

        self.get_logger().info(
            f"drone_control_server up (backend={backend}, "
            f"ns='{namespace}', id={drone_id})")

    # --- service handlers ---------------------------------------------------
    def _on_takeoff(self, req, res):
        alt = req.altitude if req.altitude > 0.0 else 2.0
        ok = self._drone.takeoff(alt)
        res.success = ok
        res.message = f"takeoff to {alt:.2f} m" if ok else "takeoff rejected"
        return res

    def _on_goto(self, req, res):
        ok = self._drone.goto_ned(req.x, req.y, req.z)
        res.success = ok
        res.message = f"goto ({req.x:.2f},{req.y:.2f},{req.z:.2f})" if ok else "goto rejected"
        return res

    def _on_move(self, req, res):
        ok = self._drone.move_ned(req.dx, req.dy, req.dz)
        res.success = ok
        res.message = f"move ({req.dx:.2f},{req.dy:.2f},{req.dz:.2f})" if ok else "move rejected"
        return res

    def _on_land(self, req, res):
        ok = self._drone.land()
        res.success = ok
        res.message = "landing" if ok else "land rejected"
        return res

    def _on_hold(self, req, res):
        ok = self._drone.hold()
        res.success = ok
        res.message = "holding" if ok else "hold rejected"
        return res

    def _on_arm(self, req, res):
        ok = self._drone.arm(req.arm)
        res.success = ok
        res.message = "armed" if req.arm else "disarmed" if ok else "arm rejected"
        return res

    # --- telemetry publisher ------------------------------------------------
    def _publish_state(self):
        s = self._drone.state()
        msg = DroneStateMsg()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.drone_id = s.drone_id
        msg.armed = s.armed
        msg.offboard = s.offboard
        msg.position_ned = [float(v) for v in s.position_ned]
        msg.target_ned = [float(v) for v in s.target_ned]
        msg.battery_pct = float(s.battery_pct)
        self._state_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = DroneControlServer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
