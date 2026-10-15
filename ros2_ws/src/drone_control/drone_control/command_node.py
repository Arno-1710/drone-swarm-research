"""Interactive keyboard CLI for the drone (Milestone 2).

This is now a THIN CLIENT over the standardized ROS 2 services exposed by
drone_control_server.  It contains NO autopilot-specific code and does NOT
import px4_msgs — it only calls services, so it works with any backend
(PX4 today, ArduPilot later) and with any number of drones (pass a
namespace for Milestone 3 swarm).

Run drone_control_server first, then this CLI.  Type commands:

    takeoff [alt]   arm + climb to altitude (default 2 m, positive up)
    x <m>           move +x North (relative)
    y <m>           move +y East  (relative)
    z <m>           move along DOWN axis (negative = climb, NED)
    up <m>          climb <m> metres (positive = up, convenience)
    land            descend and land
    hold            hover in place
    arm / disarm    arm or disarm
    pos             print current position (NED)

Frame is NED: up is -z.  `up 2` == `z -2`.
"""

import sys
import threading

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException

from drone_control_interfaces.srv import Arm, Takeoff, GoTo, Move, Land, Hold
from drone_control_interfaces.msg import DroneState


class CommandCli(Node):
    """Keyboard client that drives drone_control_server over services."""

    def __init__(self, namespace: str = ""):
        # Node name + service prefix reflect the target drone namespace.
        super().__init__("drone_command_cli")
        self._ns = namespace.strip("/")
        # Base for services: "/drone_control_server" or "/uav_1/drone_control_server"
        self._base = (f"/{self._ns}/drone_control_server"
                      if self._ns else "/drone_control_server")

        # NOTE: named _srv (NOT _clients) — rclpy's Node uses the private
        # attribute _clients internally for its executor; shadowing it breaks spin.
        self._srv = {
            "takeoff": self.create_client(Takeoff, f"{self._base}/takeoff"),
            "goto":    self.create_client(GoTo,    f"{self._base}/goto"),
            "move":    self.create_client(Move,    f"{self._base}/move"),
            "land":    self.create_client(Land,    f"{self._base}/land"),
            "hold":    self.create_client(Hold,    f"{self._base}/hold"),
            "arm":     self.create_client(Arm,     f"{self._base}/arm"),
        }

        self._pos = [0.0, 0.0, 0.0]
        self.create_subscription(DroneState, f"{self._base}/state",
                                 self._on_state, 10)

        self.get_logger().info(
            f"CLI targeting {self._base} — commands: "
            "takeoff [alt] / x / y / z / up / land / hold / arm / disarm / pos")

    def _on_state(self, msg: DroneState):
        self._pos = list(msg.position_ned)

    def _call(self, name: str, request) -> bool:
        client = self._srv[name]
        if not client.wait_for_service(timeout_sec=2.0):
            self.get_logger().error(
                f"service {client.srv_name} not available — is drone_control_server running?")
            return False
        # Non-blocking: the main thread already runs rclpy.spin() on this node,
        # so we must NOT spin here (double-spin -> futures never complete).
        # Fire the call and let the executor deliver the response to _done().
        future = client.call_async(request)
        future.add_done_callback(lambda f, n=name: self._done(f, n))
        return True

    def _done(self, future, name: str):
        try:
            resp = future.result()
        except Exception as exc:  # noqa: BLE001 — surface any call failure
            self.get_logger().error(f"{name} call failed: {exc}")
            return
        level = self.get_logger().info if resp.success else self.get_logger().warn
        level(f"{name}: {resp.message}")

    # --- command handlers ---------------------------------------------------
    def cmd_takeoff(self, alt: float):
        req = Takeoff.Request()
        req.altitude = float(alt)
        self._call("takeoff", req)

    def cmd_goto(self, x, y, z):
        req = GoTo.Request()
        req.x, req.y, req.z = float(x), float(y), float(z)
        self._call("goto", req)

    def cmd_move(self, dx, dy, dz):
        req = Move.Request()
        req.dx, req.dy, req.dz = float(dx), float(dy), float(dz)
        self._call("move", req)

    def cmd_land(self):
        self._call("land", Land.Request())

    def cmd_hold(self):
        self._call("hold", Hold.Request())

    def cmd_arm(self, arm: bool):
        req = Arm.Request()
        req.arm = bool(arm)
        self._call("arm", req)

    def cmd_pos(self):
        self.get_logger().info(
            f"position NED = ({self._pos[0]:.2f}, {self._pos[1]:.2f}, {self._pos[2]:.2f})")

    # --- dispatcher ---------------------------------------------------------
    def process_line(self, line: str):
        parts = line.strip().split()
        if not parts:
            return
        cmd = parts[0].lower()
        try:
            if cmd == "takeoff":
                alt = float(parts[1]) if len(parts) > 1 else 2.0
                self.cmd_takeoff(alt)
            elif cmd == "x" and len(parts) == 2:
                self.cmd_move(float(parts[1]), 0.0, 0.0)
            elif cmd == "y" and len(parts) == 2:
                self.cmd_move(0.0, float(parts[1]), 0.0)
            elif cmd == "z" and len(parts) == 2:
                self.cmd_move(0.0, 0.0, float(parts[1]))
            elif cmd == "up" and len(parts) == 2:
                # convenience: positive up -> NED negative z
                self.cmd_move(0.0, 0.0, -float(parts[1]))
            elif cmd == "goto" and len(parts) == 4:
                self.cmd_goto(parts[1], parts[2], parts[3])
            elif cmd == "land":
                self.cmd_land()
            elif cmd == "hold":
                self.cmd_hold()
            elif cmd == "arm":
                self.cmd_arm(True)
            elif cmd == "disarm":
                self.cmd_arm(False)
            elif cmd == "pos":
                self.cmd_pos()
            else:
                self.get_logger().warn(f"Unknown command: {line!r}")
        except ValueError:
            self.get_logger().warn(f"Bad number in command: {line!r}")


def main(args=None):
    # Allow targeting a drone:  --ros-args -p namespace:=uav_1  (or CLI arg)
    namespace = ""
    if len(sys.argv) > 1 and not sys.argv[1].startswith("-"):
        namespace = sys.argv[1]

    rclpy.init(args=args)
    cli = CommandCli(namespace=namespace)

    def reader():
        for line in sys.stdin:
            cli.process_line(line)

    threading.Thread(target=reader, daemon=True).start()

    try:
        rclpy.spin(cli)
    except KeyboardInterrupt:
        pass
    except ExternalShutdownException:
        # Normal: context shut down while spinning (Ctrl-C / stdin EOF / ros2 run
        # teardown). Not an error.
        pass
    finally:
        try:
            cli.destroy_node()
        except Exception:  # noqa: BLE001 — node may already be torn down
            pass
        # Guard against double-shutdown (spin can shut the context down first,
        # e.g. on external signal / stdin EOF), which raises RCLError.
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:  # noqa: BLE001
            pass


if __name__ == "__main__":
    main()
