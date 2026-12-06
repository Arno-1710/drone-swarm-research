"""Global experiment logger node (/experiment_logger).

Logs /uav_N/position (world_ned), /uav_N/status (local_ned), /uav_N/mission,
/swarm/coverage, and /swarm/network_state to CSV.
"""
import json
import os
import time

import rclpy
from rclpy.node import Node

from nav_msgs.msg import Odometry
from std_msgs.msg import Float32, String
from drone_control_interfaces.msg import DroneState, Mission

from swarm_control.frames import BEST_EFFORT_QOS


class ExperimentLogger(Node):
    def __init__(self):
        super().__init__('experiment_logger')
        self.declare_parameter('n_uav', 3)
        self.declare_parameter('log_file', os.path.expanduser('~/experiment_log.csv'))
        self.n = int(self.get_parameter('n_uav').value)
        self.log_file = str(self.get_parameter('log_file').value)
        os.makedirs(os.path.dirname(self.log_file) or '.', exist_ok=True)

        self._fp = open(self.log_file, 'a', buffering=1)
        if self._fp.tell() == 0:
            self._fp.write('wall_time,source,drone_id,kind,x,y,z,armed,offboard,extra\n')

        for i in range(1, self.n + 1):
            ns = f'/uav_{i}'
            self.create_subscription(Odometry, f'{ns}/position',
                                     self._make_pos_cb(i), BEST_EFFORT_QOS)
            self.create_subscription(DroneState, f'{ns}/status',
                                     self._make_status_cb(i), BEST_EFFORT_QOS)
            self.create_subscription(Mission, f'{ns}/mission',
                                     self._make_mission_cb(i), BEST_EFFORT_QOS)
        self.create_subscription(Float32, '/swarm/coverage', self._on_coverage, 10)
        self.create_subscription(String, '/swarm/network_state', self._on_network, 10)
        self.get_logger().info(f'experiment_logger -> {self.log_file}')

    def _write(self, source, drone_id, kind, x, y, z, armed='', offboard='', extra=''):
        self._fp.write(f'{time.time():.6f},{source},{drone_id},{kind},'
                       f'{x},{y},{z},{armed},{offboard},{extra}\n')

    def _make_pos_cb(self, i):
        def cb(msg: Odometry):
            p = msg.pose.pose.position
            frame = msg.header.frame_id or 'world_ned'
            self._write(f'/uav_{i}/position', i, 'position', p.x, p.y, p.z,
                        extra=f'frame={frame}')
        return cb

    def _make_status_cb(self, i):
        def cb(msg: DroneState):
            pos = msg.position_ned
            self._write(f'/uav_{i}/status', msg.drone_id, 'status',
                        pos[0], pos[1], pos[2], msg.armed, msg.offboard,
                        f'battery={msg.battery_pct:.1f}')
        return cb

    def _make_mission_cb(self, i):
        def cb(msg: Mission):
            t = msg.target_ned
            self._write(f'/uav_{i}/mission', msg.drone_id, 'mission',
                        t[0], t[1], t[2], '', '', f'type={msg.type};name={msg.name}')
        return cb

    def _on_coverage(self, msg: Float32):
        self._write('/swarm/coverage', 0, 'coverage', msg.data, 0.0, 0.0)

    def _on_network(self, msg: String):
        try:
            d = json.loads(msg.data)
            self._write('/swarm/network_state', 0, 'network',
                        len(d.get('gcs_reachable', [])),
                        1 if d.get('fully_connected') else 0,
                        len(d.get('active_uavs', [])))
        except json.JSONDecodeError:
            pass

    def destroy_node(self):
        try:
            self._fp.close()
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = ExperimentLogger()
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
