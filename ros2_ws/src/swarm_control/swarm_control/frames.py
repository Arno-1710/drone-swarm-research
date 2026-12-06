"""Shared frame conversion helpers and ROS 2 QoS profiles for swarm_control."""
from typing import Sequence, Tuple

from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

BEST_EFFORT_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.VOLATILE,
)

MAP_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)


def gz_pose_to_ned(gx: float, gy: float, gz: float) -> Tuple[float, float, float]:
    """Convert Gazebo ENU (x=East, y=North, z=Up) to NED (North, East, Down)."""
    return (float(gy), float(gx), -float(gz))


def world_ned_to_map_enu(n: float, e: float, d: float = 0.0) -> Tuple[float, float, float]:
    """Convert world NED (North, East, Down) to ROS/Gazebo ENU (East, North, Up)."""
    return (float(e), float(n), -float(d))


def default_spawn_poses_enu(n_uav: int, spacing_m: float = 2.0) -> list:
    """Return deterministic Gazebo ENU spawn poses [x_e, y_n, z_up] for N UAVs."""
    poses = []
    for idx in range(n_uav):
        # idx 0 -> (0,0,0), idx 1 -> (0,2,0), idx 2 -> (2,0,0), idx 3 -> (2,2,0)...
        col = idx // 2
        row = idx % 2
        poses.append([float(col * spacing_m), float(row * spacing_m), 0.0])
    return poses


def px4_dds_namespace(uav_index_1based: int) -> str:
    """Map 1-based UAV ID (1..N) to PX4 SITL's default uXRCE-DDS namespace."""
    inst = uav_index_1based - 1
    return "" if inst <= 0 else f"uav_{inst}"


def parse_vec3(values: Sequence[float]) -> Tuple[float, float, float]:
    return (float(values[0]), float(values[1]), float(values[2]))
