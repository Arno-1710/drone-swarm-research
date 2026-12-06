"""Global communication-aware network monitor (/network_monitor).

Tracks telemetry freshness per UAV on /uav_N/position + /uav_N/status and
computes pairwise RF link quality (distance, log-distance RSSI, PDR, graph
connectivity to GCS) in the shared world_ned operating frame.
"""
import json
import math
import time
from collections import deque

import rclpy
from rclpy.node import Node

from nav_msgs.msg import Odometry
from std_msgs.msg import String
from drone_control_interfaces.msg import DroneState

from swarm_control.frames import BEST_EFFORT_QOS


class NetworkMonitor(Node):
    def __init__(self):
        super().__init__('network_monitor')
        self.declare_parameter('n_uav', 3)
        self.declare_parameter('timeout_sec', 2.0)
        self.declare_parameter('comm_range_m', 30.0)
        self.declare_parameter('gcs_pos_ned', [0.0, 0.0, 0.0])
        self.declare_parameter('tx_power_dbm', 20.0)
        self.declare_parameter('path_loss_exp', 2.4)
        self.declare_parameter('rssi_threshold_dbm', -85.0)

        self.n = int(self.get_parameter('n_uav').value)
        self.timeout = float(self.get_parameter('timeout_sec').value)
        self.comm_range = float(self.get_parameter('comm_range_m').value)
        self.gcs_pos = [float(v) for v in self.get_parameter('gcs_pos_ned').value]
        self.tx_power = float(self.get_parameter('tx_power_dbm').value)
        self.ple = float(self.get_parameter('path_loss_exp').value)
        self.rssi_thresh = float(self.get_parameter('rssi_threshold_dbm').value)

        self.last = {}       # id -> (last_seen_monotonic, kind)
        self.positions = {}  # id -> (x_n, y_e, z_d) in world_ned

        for i in range(1, self.n + 1):
            ns = f'/uav_{i}'
            self.create_subscription(Odometry, f'{ns}/position',
                                     self._make_pos_cb(i), BEST_EFFORT_QOS)
            self.create_subscription(DroneState, f'{ns}/status',
                                     self._make_status_cb(i), BEST_EFFORT_QOS)

        self.net_pub = self.create_publisher(String, '/swarm/network_state', 10)
        self.create_timer(1.0, self._report)
        self.get_logger().info(
            f'network_monitor up for {self.n} UAVs (range={self.comm_range:.1f}m)')

    def _make_pos_cb(self, i):
        def cb(msg: Odometry):
            self.last[i] = (time.monotonic(), 'position')
            p = msg.pose.pose.position
            self.positions[i] = (float(p.x), float(p.y), float(p.z))
        return cb

    def _make_status_cb(self, i):
        def cb(_msg: DroneState):
            self.last[i] = (time.monotonic(), 'status')
        return cb

    def _link_metrics(self, p1, p2):
        dist = math.sqrt(sum((a - b) ** 2 for a, b in zip(p1, p2)))
        d_eff = max(dist, 1.0)
        # Log-distance path-loss model (ref loss 40 dB at 1 m for 2.4 GHz).
        rssi = self.tx_power - (40.0 + 10.0 * self.ple * math.log10(d_eff))
        in_range = dist <= self.comm_range and rssi >= self.rssi_thresh
        # Smooth logistic packet-delivery ratio around threshold.
        pdr = 1.0 / (1.0 + math.exp(-(rssi - self.rssi_thresh) / 3.0)) if dist <= self.comm_range * 1.25 else 0.0
        return {
            'dist_m': round(dist, 3),
            'rssi_dbm': round(rssi, 2),
            'pdr': round(pdr, 3),
            'connected': bool(in_range),
        }

    def _report(self):
        now = time.monotonic()
        uav_states = {}
        active_ids = []

        for i in range(1, self.n + 1):
            seen = self.last.get(i)
            if seen is None:
                uav_states[f'uav_{i}'] = {'link': 'DOWN', 'age_s': None}
            else:
                age = now - seen[0]
                state = 'OK' if age < self.timeout else 'STALE'
                uav_states[f'uav_{i}'] = {'link': state, 'age_s': round(age, 2)}
                if state == 'OK' and i in self.positions:
                    active_ids.append(i)

        edges = []
        adj = {i: set() for i in active_ids}
        adj[0] = set()  # node 0 = GCS base station

        for i in active_ids:
            m_gcs = self._link_metrics(self.positions[i], self.gcs_pos)
            if m_gcs['connected']:
                adj[0].add(i)
                adj[i].add(0)
            edges.append({'src': 0, 'dst': i, **m_gcs})

        for idx, i in enumerate(active_ids):
            for j in active_ids[idx + 1:]:
                m_ij = self._link_metrics(self.positions[i], self.positions[j])
                if m_ij['connected']:
                    adj[i].add(j)
                    adj[j].add(i)
                edges.append({'src': i, 'dst': j, **m_ij})

        # BFS from GCS (node 0) to evaluate multi-hop swarm connectivity.
        reachable_from_gcs = set()
        if active_ids:
            q = deque([0])
            visited = {0}
            while q:
                cur = q.popleft()
                for nxt in adj.get(cur, ()):
                    if nxt not in visited:
                        visited.add(nxt)
                        q.append(nxt)
            reachable_from_gcs = sorted(n for n in visited if n != 0)
        else:
            reachable_from_gcs = []

        payload = {
            'timestamp': round(time.time(), 3),
            'frame': 'world_ned',
            'uavs': uav_states,
            'active_uavs': active_ids,
            'gcs_reachable': reachable_from_gcs,
            'fully_connected': len(active_ids) == self.n and len(reachable_from_gcs) == self.n,
            'edges': edges,
        }
        msg = String()
        msg.data = json.dumps(payload)
        self.net_pub.publish(msg)

        summary = ', '.join(f'uav_{i}:{uav_states[f"uav_{i}"]["link"]}' for i in range(1, self.n + 1))
        self.get_logger().info(f'{summary} | gcs_reachable={reachable_from_gcs}')


def main(args=None):
    rclpy.init(args=args)
    node = NetworkMonitor()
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
