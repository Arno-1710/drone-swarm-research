"""Global swarm manager node (/swarm_manager).

Subscribes /uav_N/position (world_ned) + /uav_N/status, publishes /uav_N/mission
(frame_id='world_ned'), and accepts JSON mission commands on /swarm_manager/command.
"""
import json

import rclpy
from rclpy.node import Node

from nav_msgs.msg import Odometry
from std_msgs.msg import String
from drone_control_interfaces.msg import DroneState, Mission

from swarm_control.frames import BEST_EFFORT_QOS


class SwarmManager(Node):
    def __init__(self):
        super().__init__('swarm_manager')
        self.declare_parameter('n_uav', 3)
        self.n = int(self.get_parameter('n_uav').value)

        self.positions = {}
        self.status = {}
        self.mission_pubs = {}

        for i in range(1, self.n + 1):
            ns = f'/uav_{i}'
            self.create_subscription(Odometry, f'{ns}/position',
                                     self._make_pos_cb(i), BEST_EFFORT_QOS)
            self.create_subscription(DroneState, f'{ns}/status',
                                     self._make_status_cb(i), BEST_EFFORT_QOS)
            self.mission_pubs[i] = self.create_publisher(Mission, f'{ns}/mission', 10)

        self.create_subscription(String, '/swarm_manager/command', self._on_command, 10)
        self.create_timer(2.0, self._tick)
        self.get_logger().info(f'swarm_manager up for {self.n} UAVs (frame=world_ned)')

    def _make_pos_cb(self, i):
        def cb(msg):
            self.positions[i] = msg
        return cb

    def _make_status_cb(self, i):
        def cb(msg):
            self.status[i] = msg
        return cb

    def _tick(self):
        up = sorted(set(self.positions) | set(self.status))
        self.get_logger().info(f'UAVs reporting: {up}')

    def _on_command(self, msg: String):
        """Accept JSON commands: {"action": "takeoff|land|hold|rtl|goto", "drone_id": 0|N, ...}."""
        try:
            cmd = json.loads(msg.data)
        except json.JSONDecodeError as exc:
            self.get_logger().warn(f'invalid JSON command: {exc}')
            return

        action = str(cmd.get('action', '')).lower()
        action_map = {
            'takeoff': Mission.TYPE_TAKEOFF,
            'land': Mission.TYPE_LAND,
            'goto': Mission.TYPE_GOTO,
            'hold': Mission.TYPE_HOLD,
            'rtl': Mission.TYPE_RETURN_HOME,
        }
        mtype = action_map.get(action)
        if mtype is None:
            self.get_logger().warn(f'unknown action: {action}')
            return

        target_id = int(cmd.get('drone_id', 0))
        target_ned = cmd.get('target_ned', [0.0, 0.0, -2.0])
        alt = float(cmd.get('altitude_m', 2.0))
        name = str(cmd.get('name', action))
        frame_id = str(cmd.get('frame_id', 'world_ned'))

        targets = range(1, self.n + 1) if target_id == 0 else [target_id]
        for uid in targets:
            self.assign_mission(uid, mtype, target_ned, altitude_m=alt, name=name, frame_id=frame_id)

    def assign_mission(self, drone_id, mission_type, target_ned, altitude_m=2.0, name='', frame_id='world_ned'):
        """Publish a Mission on /uav_<id>/mission. frame_id: 'world_ned' or 'local_ned'."""
        pub = self.mission_pubs.get(drone_id)
        if pub is None:
            self.get_logger().warn(f'no UAV {drone_id}')
            return
        m = Mission()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = frame_id
        m.drone_id = int(drone_id)
        m.type = int(mission_type)
        m.altitude_m = float(altitude_m)
        m.target_ned = [float(target_ned[0]), float(target_ned[1]), float(target_ned[2])]
        m.name = name
        pub.publish(m)


def main(args=None):
    rclpy.init(args=args)
    node = SwarmManager()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
