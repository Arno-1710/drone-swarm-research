"""2D occupancy & cooperative exploration map node (/exploration_map).

Subscribes to /uav_N/position (world_ned), converts to ROS/Gazebo ENU 'map'
frame, clears cells observed within sensor_radius_m, optionally loads static
box obstacles from a Gazebo .sdf world file, and publishes:
  - /map             (nav_msgs/OccupancyGrid, frame_id='map')
  - /swarm/coverage  (std_msgs/Float32, explored % of free cells)
"""
import math
import os
import xml.etree.ElementTree as ET

import rclpy
from rclpy.node import Node

from nav_msgs.msg import OccupancyGrid
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32

from swarm_control.frames import BEST_EFFORT_QOS, MAP_QOS, world_ned_to_map_enu


class ExplorationMap(Node):
    def __init__(self):
        super().__init__('exploration_map')
        self.declare_parameter('n_uav', 3)
        self.declare_parameter('resolution_m', 0.5)
        self.declare_parameter('width_m', 40.0)
        self.declare_parameter('height_m', 40.0)
        self.declare_parameter('sensor_radius_m', 4.0)
        self.declare_parameter('min_explore_alt_m', 0.5)
        self.declare_parameter('sdf_world', '')

        self.n = int(self.get_parameter('n_uav').value)
        self.res = float(self.get_parameter('resolution_m').value)
        self.width_m = float(self.get_parameter('width_m').value)
        self.height_m = float(self.get_parameter('height_m').value)
        self.sensor_r = float(self.get_parameter('sensor_radius_m').value)
        self.min_alt = float(self.get_parameter('min_explore_alt_m').value)
        self.sdf_world = str(self.get_parameter('sdf_world').value)

        self.cols = max(1, int(round(self.width_m / self.res)))
        self.rows = max(1, int(round(self.height_m / self.res)))
        self.origin_x = -self.width_m / 2.0   # ENU East
        self.origin_y = -self.height_m / 2.0  # ENU North

        # -1 = unknown, 0 = explored free, 100 = occupied obstacle
        self.grid = [-1] * (self.cols * self.rows)
        self._static_obstacles = set()
        if self.sdf_world:
            self._load_sdf_obstacles(self.sdf_world)

        self.free_total = max(1, self.cols * self.rows - len(self._static_obstacles))
        self.explored_cells = 0

        for i in range(1, self.n + 1):
            self.create_subscription(
                Odometry, f'/uav_{i}/position', self._make_pos_cb(i), BEST_EFFORT_QOS)

        self.map_pub = self.create_publisher(OccupancyGrid, '/map', MAP_QOS)
        self.cov_pub = self.create_publisher(Float32, '/swarm/coverage', 10)
        self.create_timer(0.5, self._publish)

        self.get_logger().info(
            f'exploration_map up ({self.cols}x{self.rows} @ {self.res}m, '
            f'obstacles={len(self._static_obstacles)} cells, frame=map ENU)')

    def _cell(self, mx: float, my: float):
        col = int((mx - self.origin_x) / self.res)
        row = int((my - self.origin_y) / self.res)
        if 0 <= col < self.cols and 0 <= row < self.rows:
            return col, row
        return None

    def _load_sdf_obstacles(self, path: str):
        if not os.path.isfile(path):
            self.get_logger().warn(f'sdf_world not found: {path}')
            return
        try:
            root = ET.parse(path).getroot()
        except ET.ParseError as exc:
            self.get_logger().warn(f'failed to parse {path}: {exc}')
            return

        for model in root.findall('.//model'):
            name = model.attrib.get('name', '')
            if name in ('ground_plane', 'sun'):
                continue
            pose_el = model.find('pose')
            pose_vals = [float(v) for v in pose_el.text.split()] if pose_el is not None and pose_el.text else [0.0] * 6
            px, py = pose_vals[0], pose_vals[1]
            for box in model.findall('.//collision/geometry/box/size'):
                if not box.text:
                    continue
                sx, sy, _sz = [float(v) for v in box.text.split()[:3]]
                x0 = px - sx / 2.0
                x1 = px + sx / 2.0
                y0 = py - sy / 2.0
                y1 = py + sy / 2.0
                c0 = max(0, int((x0 - self.origin_x) / self.res))
                c1 = min(self.cols - 1, int((x1 - self.origin_x) / self.res))
                r0 = max(0, int((y0 - self.origin_y) / self.res))
                r1 = min(self.rows - 1, int((y1 - self.origin_y) / self.res))
                for r in range(r0, r1 + 1):
                    for c in range(c0, c1 + 1):
                        idx = r * self.cols + c
                        self.grid[idx] = 100
                        self._static_obstacles.add(idx)

    def _make_pos_cb(self, _i: int):
        def cb(msg: Odometry):
            p = msg.pose.pose.position
            mx, my, mz = world_ned_to_map_enu(p.x, p.y, p.z)
            if mz < self.min_alt:
                return
            r_cells = int(math.ceil(self.sensor_r / self.res))
            center = self._cell(mx, my)
            if center is None:
                return
            cc, cr = center
            r2 = self.sensor_r * self.sensor_r
            for dr in range(-r_cells, r_cells + 1):
                for dc in range(-r_cells, r_cells + 1):
                    c = cc + dc
                    r = cr + dr
                    if not (0 <= c < self.cols and 0 <= r < self.rows):
                        continue
                    cx = self.origin_x + (c + 0.5) * self.res
                    cy = self.origin_y + (r + 0.5) * self.res
                    if (cx - mx) ** 2 + (cy - my) ** 2 <= r2:
                        idx = r * self.cols + c
                        if self.grid[idx] == -1:
                            self.grid[idx] = 0
                            self.explored_cells += 1
        return cb

    def _publish(self):
        now = self.get_clock().now().to_msg()
        grid_msg = OccupancyGrid()
        grid_msg.header.stamp = now
        grid_msg.header.frame_id = 'map'
        grid_msg.info.map_load_time = now
        grid_msg.info.resolution = self.res
        grid_msg.info.width = self.cols
        grid_msg.info.height = self.rows
        grid_msg.info.origin.position.x = self.origin_x
        grid_msg.info.origin.position.y = self.origin_y
        grid_msg.info.origin.position.z = 0.0
        grid_msg.info.origin.orientation.w = 1.0
        grid_msg.data = self.grid
        self.map_pub.publish(grid_msg)

        cov = Float32()
        cov.data = float(100.0 * self.explored_cells / self.free_total)
        self.cov_pub.publish(cov)


def main(args=None):
    rclpy.init(args=args)
    node = ExplorationMap()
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
