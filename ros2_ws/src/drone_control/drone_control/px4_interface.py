"""PX4 offboard backend implementing DroneInterface (Milestone 2).

This is the ONLY module that imports px4_msgs.  It translates the
autopilot-agnostic DroneInterface calls into PX4 Offboard mode messages:

  * OffboardControlMode  -> streamed >2 Hz (PX4 rejects offboard otherwise)
  * TrajectorySetpoint    -> the target position
  * VehicleCommand        -> ARM / DISARM / SET_MODE

The high-level command layer never sees these types — it only calls
DroneInterface methods — so an ArduPilot backend can drop in later
without touching any command logic.

Frame: local NED (up = -z), matching PX4 natively.  No sign flip needed
at this layer; altitude_to_ned_z() is applied by callers above.
"""

import math

import rclpy
from rclpy.node import Node
from px4_msgs.msg import (
    BatteryStatus,
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleCommand,
    VehicleOdometry,
    VehicleStatus,
)

from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy

from drone_control.drone_interface import DroneInterface, DroneState

# --- PX4 VehicleCommand IDs -------------------------------------------------
VEHICLE_CMD_COMPONENT_ARM_DISARM = 400
VEHICLE_CMD_DO_SET_MODE = 176
PX4_CUSTOM_MAIN_MODE_OFFBOARD = 6

# PX4 publishes /fmu/out/* telemetry as BEST_EFFORT. A default (RELIABLE)
# subscription is INCOMPATIBLE and silently receives nothing ("offering
# incompatible QoS... RELIABILITY"). Match PX4's profile for all subscriptions.
PX4_TELEMETRY_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
    durability=DurabilityPolicy.VOLATILE,
)


class PX4Interface(DroneInterface):
    """Executes DroneInterface commands via PX4 Offboard mode over XRCE-DDS."""

    def __init__(self, node: Node, namespace: str = "", drone_id: int = 1,
                 target_system: int = None):
        """`namespace` is prepended to /fmu topics ("" for single drone,
        "uav_1" etc. for Milestone 3 multi-drone).

        `target_system` is the MAV_SYS_ID that PX4's Commander filters
        VehicleCommand on (see Commander::handle_command). PX4 SITL sets
        MAV_SYS_ID = instance+1, so for instance -i 1 you must pass 2.
        Defaults to drone_id when omitted (correct for the single-drone
        instance-0 case, where MAV_SYS_ID == 1).
        """
        self._node = node
        self._drone_id = drone_id
        # Build topic names: "/fmu/out/..." or "/uav_1/fmu/out/..."
        prefix = f"/{namespace}/fmu" if namespace else "/fmu"
        self._prefix = prefix
        self._target_system = drone_id if target_system is None else target_system

        self._state = DroneState(drone_id=drone_id)

        # Subscribe to telemetry PX4 publishes (BEST_EFFORT QoS — must match
        # PX4's publisher or no messages are delivered).
        self._node.create_subscription(
            VehicleOdometry, f"{prefix}/out/vehicle_odometry",
            self._on_odometry, PX4_TELEMETRY_QOS)
        # VehicleStatus is a versioned uORB message (MESSAGE_VERSION = 4), so
        # PX4 publishes only /fmu/out/vehicle_status_v4. Subscribing to the
        # unsuffixed name silently receives nothing -> armed/offboard would
        # never update.
        self._node.create_subscription(
            VehicleStatus, f"{prefix}/out/vehicle_status_v4",
            self._on_status, PX4_TELEMETRY_QOS)
        self._node.create_subscription(
            BatteryStatus, f"{prefix}/out/battery_status_v1",
            self._on_battery, PX4_TELEMETRY_QOS)

        # Publishers PX4 consumes.
        self._pub_offboard = self._node.create_publisher(
            OffboardControlMode, f"{prefix}/in/offboard_control_mode", 10)
        self._pub_setpoint = self._node.create_publisher(
            TrajectorySetpoint, f"{prefix}/in/trajectory_setpoint", 10)
        self._pub_command = self._node.create_publisher(
            VehicleCommand, f"{prefix}/in/vehicle_command", 10)

        # PX4 requires the offboard stream at >2 Hz; use 20 Hz.
        self._node.create_timer(0.05, self._stream_offboard)

        self._node.get_logger().info(
            f"PX4Interface ready (ns='{namespace}', target_system={self._target_system}, "
            f"topics under {prefix})")

    # --- telemetry callbacks ----------------------------------------------
    def _on_odometry(self, msg: VehicleOdometry):
        # px4_msgs VehicleOdometry.position is [x, y, z] in local NED.
        pos = [float(msg.position[0]),
               float(msg.position[1]),
               float(msg.position[2])]
        if all(math.isfinite(v) for v in pos):
            self._state.position_ned = pos

    def _on_status(self, msg: VehicleStatus):
        # VehicleStatus arming_state: 1 = DISARMED, 2 = ARMED
        self._state.armed = (msg.arming_state == 2)
        # navigation_state 14 = OFFBOARD (PX4 NAVIGATION_STATE_OFFBOARD,
        # see msg/versioned/VehicleStatus.msg). Was wrongly 20 -> offboard
        # never reported true.
        self._state.offboard = (msg.nav_state == 14)

    def _on_battery(self, msg: BatteryStatus):
        if msg.connected and math.isfinite(msg.remaining) and msg.remaining >= 0.0:
            self._state.battery_pct = max(0.0, min(100.0, float(msg.remaining) * 100.0))

    # --- offboard stream (must run continuously) --------------------------
    def _stream_offboard(self):
        mode = OffboardControlMode()
        mode.position = True
        mode.velocity = False
        mode.acceleration = False
        mode.attitude = False
        mode.body_rate = False
        mode.thrust_and_torque = False
        mode.direct_actuator = False
        mode.timestamp = int(self._node.get_clock().now().nanoseconds / 1000)
        self._pub_offboard.publish(mode)

        sp = TrajectorySetpoint()
        t = self._state.target_ned
        sp.position = [float(t[0]), float(t[1]), float(t[2])]
        sp.velocity = [float("nan")] * 3
        sp.acceleration = [float("nan")] * 3
        sp.yawspeed = float("nan")
        sp.timestamp = mode.timestamp
        self._pub_setpoint.publish(sp)

    def _send_command(self, command: int, param1: float = 0.0,
                      param2: float = 0.0):
        cmd = VehicleCommand()
        cmd.timestamp = int(self._node.get_clock().now().nanoseconds / 1000)
        cmd.command = command
        cmd.param1 = float(param1)
        cmd.param2 = float(param2)
        cmd.target_system = self._target_system
        cmd.target_component = 1
        cmd.source_system = 1
        cmd.source_component = 1
        cmd.from_external = True
        self._pub_command.publish(cmd)

    # --- DroneInterface implementation ------------------------------------
    def arm(self, arm: bool = True) -> bool:
        # PX4 ARMING_ACTION_ARM = 1.0, ARMING_ACTION_DISARM = 0.0
        self._send_command(VEHICLE_CMD_COMPONENT_ARM_DISARM,
                           param1=1.0 if arm else 0.0)
        self._node.get_logger().info("Arming..." if arm else "Disarming...")
        return True

    def takeoff(self, altitude_m: float = 2.0) -> bool:
        # Target: hold current x,y; climb to altitude (NED z negative up).
        x, y, _ = self._state.position_ned
        self._state.target_ned = [x, y, self.altitude_to_ned_z(altitude_m)]
        self.arm(True)
        self._send_command(VEHICLE_CMD_DO_SET_MODE, 1.0,
                           float(PX4_CUSTOM_MAIN_MODE_OFFBOARD))
        self._node.get_logger().info(f"Takeoff -> {altitude_m:.2f} m")
        return True

    def goto_ned(self, x: float, y: float, z: float) -> bool:
        self._state.target_ned = [float(x), float(y), float(z)]
        self._node.get_logger().info(
            f"GoTo NED ({x:.2f}, {y:.2f}, {z:.2f})")
        return True

    def move_ned(self, dx: float, dy: float, dz: float) -> bool:
        t = self._state.target_ned
        self._state.target_ned = [t[0] + dx, t[1] + dy, t[2] + dz]
        self._node.get_logger().info(
            f"Move d({dx:.2f}, {dy:.2f}, {dz:.2f}) -> "
            f"target ({self._state.target_ned[0]:.2f}, "
            f"{self._state.target_ned[1]:.2f}, {self._state.target_ned[2]:.2f})")
        return True

    def hold(self) -> bool:
        # Freeze at current measured position.
        self._state.target_ned = list(self._state.position_ned)
        self._node.get_logger().info("Hold")
        return True

    def land(self) -> bool:
        # Command descent to z=0 (ground).  A fuller impl would switch to
        # AUTO.LAND mode; position-descent keeps offboard streaming active.
        x, y, _ = self._state.position_ned
        self._state.target_ned = [x, y, 0.0]
        self._node.get_logger().info("Land -> descend to z=0")
        return True

    def state(self) -> DroneState:
        return self._state
