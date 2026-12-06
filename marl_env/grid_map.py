"""2D occupancy & frontier grid map matching exploration_map.py conventions.

Uses the exact same coordinate frame conversions as swarm_control/frames.py:
  - world_ned (North, East, Down) -> map ENU (East, North, Up): (e, n, -d)
  - Grid cell encoding: -1 = unknown, 0 = explored free, 100 = occupied obstacle
"""

import math
import os
from typing import List, Optional, Sequence, Tuple
import xml.etree.ElementTree as ET

import numpy as np

UNKNOWN = -1
FREE = 0
OBSTACLE = 100


def gz_pose_to_ned(gx: float, gy: float, gz: float) -> Tuple[float, float, float]:
    """Convert Gazebo ENU (x=East, y=North, z=Up) to NED (North, East, Down)."""
    return (float(gy), float(gx), -float(gz))


def world_ned_to_map_enu(n: float, e: float, d: float = 0.0) -> Tuple[float, float, float]:
    """Convert world NED (North, East, Down) to ROS/Gazebo ENU (East, North, Up)."""
    return (float(e), float(n), -float(d))


def default_spawn_poses_enu(n_uav: int, spacing_m: float = 2.0) -> List[Tuple[float, float, float]]:
    """Deterministic Gazebo ENU spawn poses (matching swarm_control/frames.py)."""
    poses = []
    for idx in range(n_uav):
        col = idx // 2
        row = idx % 2
        poses.append((float(col * spacing_m), float(row * spacing_m), 0.0))
    return poses


class GridMap:
    """2D occupancy grid with SDF obstacle loading, sensing, and frontier extraction."""

    def __init__(
        self,
        width_m: float = 40.0,
        height_m: float = 40.0,
        resolution_m: float = 0.5,
    ):
        self.width_m = float(width_m)
        self.height_m = float(height_m)
        self.res = float(resolution_m)
        self.cols = max(1, int(round(self.width_m / self.res)))
        self.rows = max(1, int(round(self.height_m / self.res)))
        self.origin_x = -self.width_m / 2.0  # ENU East
        self.origin_y = -self.height_m / 2.0  # ENU North

        # True obstacle mask (rows, cols) bool
        self.obstacles = np.zeros((self.rows, self.cols), dtype=bool)
        # Global ground-truth explored grid (-1 unknown, 0 free, 100 obstacle)
        self.grid = np.full((self.rows, self.cols), UNKNOWN, dtype=np.int8)

    @property
    def free_total(self) -> int:
        return max(1, int(self.rows * self.cols - np.count_nonzero(self.obstacles)))

    def enu_to_cell(self, mx: float, my: float) -> Optional[Tuple[int, int]]:
        col = int((mx - self.origin_x) / self.res)
        row = int((my - self.origin_y) / self.res)
        if 0 <= col < self.cols and 0 <= row < self.rows:
            return col, row
        return None

    def ned_to_cell(self, n: float, e: float) -> Optional[Tuple[int, int]]:
        mx, my, _ = world_ned_to_map_enu(n, e, 0.0)
        return self.enu_to_cell(mx, my)

    def cell_to_ned(self, col: int, row: int, alt_m: float = 2.0) -> Tuple[float, float, float]:
        mx = self.origin_x + (col + 0.5) * self.res
        my = self.origin_y + (row + 0.5) * self.res
        return (float(my), float(mx), -float(alt_m))

    def is_in_bounds_ned(self, n: float, e: float, margin_m: float = 0.25) -> bool:
        mx, my, _ = world_ned_to_map_enu(n, e, 0.0)
        return (
            self.origin_x + margin_m <= mx <= self.origin_x + self.width_m - margin_m
            and self.origin_y + margin_m <= my <= self.origin_y + self.height_m - margin_m
        )

    def is_obstacle_ned(self, n: float, e: float, radius_m: float = 0.0) -> bool:
        mx, my, _ = world_ned_to_map_enu(n, e, 0.0)
        cell = self.enu_to_cell(mx, my)
        if cell is None:
            return True
        cc, cr = cell
        if radius_m <= 0.0:
            return bool(self.obstacles[cr, cc])
        r_cells = int(math.ceil(radius_m / self.res))
        r0 = max(0, cr - r_cells)
        r1 = min(self.rows - 1, cr + r_cells)
        c0 = max(0, cc - r_cells)
        c1 = min(self.cols - 1, cc + r_cells)
        for r in range(r0, r1 + 1):
            for c in range(c0, c1 + 1):
                if not self.obstacles[r, c]:
                    continue
                cx = self.origin_x + (c + 0.5) * self.res
                cy = self.origin_y + (r + 0.5) * self.res
                if (cx - mx) ** 2 + (cy - my) ** 2 <= radius_m * radius_m:
                    return True
        return False

    def reset_exploration(self) -> None:
        self.grid.fill(UNKNOWN)
        self.grid[self.obstacles] = OBSTACLE

    def new_belief_grid(self) -> np.ndarray:
        """Create a fresh per-agent or GCS belief grid (all unknown initially)."""
        return np.full((self.rows, self.cols), UNKNOWN, dtype=np.int8)

    def load_sdf_obstacles(self, path: str) -> int:
        """Load static box obstacles from a Gazebo .sdf file (mirrors exploration_map.py)."""
        if not os.path.isfile(path):
            return 0
        try:
            root = ET.parse(path).getroot()
        except ET.ParseError:
            return 0

        self.obstacles.fill(False)
        for model in root.findall(".//model"):
            name = model.attrib.get("name", "")
            if name in ("ground_plane", "sun"):
                continue
            pose_el = model.find("pose")
            pose_vals = (
                [float(v) for v in pose_el.text.split()]
                if pose_el is not None and pose_el.text
                else [0.0] * 6
            )
            px, py = pose_vals[0], pose_vals[1]
            for box in model.findall(".//collision/geometry/box/size"):
                if not box.text:
                    continue
                sx, sy, _sz = [float(v) for v in box.text.split()[:3]]
                self._mark_box_enu(px, py, sx, sy)

        self.reset_exploration()
        return int(np.count_nonzero(self.obstacles))

    def _mark_box_enu(self, cx: float, cy: float, sx: float, sy: float) -> None:
        c0 = max(0, int((cx - sx / 2.0 - self.origin_x) / self.res))
        c1 = min(self.cols - 1, int((cx + sx / 2.0 - self.origin_x) / self.res))
        r0 = max(0, int((cy - sy / 2.0 - self.origin_y) / self.res))
        r1 = min(self.rows - 1, int((cy + sy / 2.0 - self.origin_y) / self.res))
        self.obstacles[r0 : r1 + 1, c0 : c1 + 1] = True

    def generate_procedural_obstacles(
        self,
        rng: np.random.Generator,
        n_obstacles: int = 6,
        keepout_radius_m: float = 4.5,
    ) -> int:
        """Generate deterministic wall/box obstacles away from the spawn/GCS origin."""
        self.obstacles.fill(False)
        for _ in range(n_obstacles):
            for _attempt in range(20):
                cx = float(rng.uniform(self.origin_x + 3.0, self.origin_x + self.width_m - 3.0))
                cy = float(rng.uniform(self.origin_y + 3.0, self.origin_y + self.height_m - 3.0))
                if math.hypot(cx, cy) < keepout_radius_m:
                    continue
                if rng.random() < 0.5:
                    sx = float(rng.uniform(3.0, 8.0))
                    sy = float(rng.uniform(0.6, 1.5))
                else:
                    sx = float(rng.uniform(0.6, 1.5))
                    sy = float(rng.uniform(3.0, 8.0))
                # Ensure box doesn't overlap the spawn/GCS keepout zone
                if abs(cx) < sx / 2.0 + 3.0 and abs(cy) < sy / 2.0 + 3.0:
                    continue
                self._mark_box_enu(cx, cy, sx, sy)
                break
        self.reset_exploration()
        return int(np.count_nonzero(self.obstacles))

    def observe(
        self,
        pos_ned: Sequence[float],
        sensor_radius_m: float,
        belief_grid: np.ndarray,
    ) -> Tuple[int, int]:
        """Reveal cells within sensor_radius_m into both belief_grid and global grid.

        Returns:
            (newly_explored_global, newly_explored_local) free cell counts.
        """
        mx, my, _ = world_ned_to_map_enu(pos_ned[0], pos_ned[1], pos_ned[2])
        center = self.enu_to_cell(mx, my)
        if center is None:
            return 0, 0
        cc, cr = center
        r_cells = int(math.ceil(sensor_radius_m / self.res))
        r0 = max(0, cr - r_cells)
        r1 = min(self.rows - 1, cr + r_cells)
        c0 = max(0, cc - r_cells)
        c1 = min(self.cols - 1, cc + r_cells)

        # Vectorized circle mask in the local bounding box
        rows_idx = np.arange(r0, r1 + 1)[:, None]
        cols_idx = np.arange(c0, c1 + 1)[None, :]
        cy = self.origin_y + (rows_idx + 0.5) * self.res
        cx = self.origin_x + (cols_idx + 0.5) * self.res
        in_circle = (cx - mx) ** 2 + (cy - my) ** 2 <= sensor_radius_m * sensor_radius_m

        obs_patch = self.obstacles[r0 : r1 + 1, c0 : c1 + 1]
        global_patch = self.grid[r0 : r1 + 1, c0 : c1 + 1]
        belief_patch = belief_grid[r0 : r1 + 1, c0 : c1 + 1]

        free_in_circle = in_circle & (~obs_patch)
        obst_in_circle = in_circle & obs_patch

        new_global = int(np.count_nonzero(free_in_circle & (global_patch == UNKNOWN)))
        new_local = int(np.count_nonzero(free_in_circle & (belief_patch == UNKNOWN)))

        global_patch[free_in_circle] = FREE
        belief_patch[free_in_circle] = FREE
        belief_patch[obst_in_circle] = OBSTACLE

        return new_global, new_local

    def count_obstacle_crossings(
        self, p1_ned: Sequence[float], p2_ned: Sequence[float]
    ) -> int:
        """Count distinct obstacle wall segments crossed by the 2D line p1->p2."""
        c1 = self.ned_to_cell(p1_ned[0], p1_ned[1])
        c2 = self.ned_to_cell(p2_ned[0], p2_ned[1])
        if c1 is None or c2 is None:
            return 0
        x0, y0 = c1
        x1, y1 = c2
        steps = max(abs(x1 - x0), abs(y1 - y0))
        if steps == 0:
            return 0
        xs = np.linspace(x0, x1, steps + 1).round().astype(int)
        ys = np.linspace(y0, y1, steps + 1).round().astype(int)
        hits = self.obstacles[ys, xs]
        # Count transitions from free -> obstacle (number of walls penetrated)
        if not np.any(hits):
            return 0
        transitions = int(hits[0]) + int(np.count_nonzero(hits[1:] & (~hits[:-1])))
        return transitions

    @staticmethod
    def compute_frontiers(belief_grid: np.ndarray) -> np.ndarray:
        """Return boolean mask (rows, cols) of unknown cells 4-adjacent to explored free cells."""
        is_free = belief_grid == FREE
        is_unknown = belief_grid == UNKNOWN
        adj_free = np.zeros_like(is_free)
        adj_free[1:, :] |= is_free[:-1, :]
        adj_free[:-1, :] |= is_free[1:, :]
        adj_free[:, 1:] |= is_free[:, :-1]
        adj_free[:, :-1] |= is_free[:, 1:]
        return is_unknown & adj_free

    def extract_egocentric_patch(
        self, pos_ned: Sequence[float], belief_grid: np.ndarray, patch_size: int = 15
    ) -> np.ndarray:
        """Extract a (3, patch_size, patch_size) float32 patch centered on pos_ned.

        Channels:
            0: explored free (1.0)
            1: known obstacle or out-of-bounds (1.0)
            2: frontier (unknown adjacent to free) (1.0)
        """
        half = patch_size // 2
        patch = np.zeros((3, patch_size, patch_size), dtype=np.float32)
        patch[1, :, :] = 1.0  # default out-of-bounds treated as obstacle

        cell = self.ned_to_cell(pos_ned[0], pos_ned[1])
        if cell is None:
            return patch
        cc, cr = cell

        frontiers = self.compute_frontiers(belief_grid)

        r_start = cr - half
        c_start = cc - half
        r_end = r_start + patch_size
        c_end = c_start + patch_size

        src_r0 = max(0, r_start)
        src_r1 = min(self.rows, r_end)
        src_c0 = max(0, c_start)
        src_c1 = min(self.cols, c_end)

        dst_r0 = src_r0 - r_start
        dst_r1 = dst_r0 + (src_r1 - src_r0)
        dst_c0 = src_c0 - c_start
        dst_c1 = dst_c0 + (src_c1 - src_c0)

        sub = belief_grid[src_r0:src_r1, src_c0:src_c1]
        sub_f = frontiers[src_r0:src_r1, src_c0:src_c1]

        patch[0, dst_r0:dst_r1, dst_c0:dst_c1] = (sub == FREE).astype(np.float32)
        patch[1, dst_r0:dst_r1, dst_c0:dst_c1] = (sub == OBSTACLE).astype(np.float32)
        patch[2, dst_r0:dst_r1, dst_c0:dst_c1] = sub_f.astype(np.float32)
        return patch

    def coverage_pct(self, grid: Optional[np.ndarray] = None) -> float:
        g = self.grid if grid is None else grid
        explored = int(np.count_nonzero(g == FREE))
        return 100.0 * explored / self.free_total
