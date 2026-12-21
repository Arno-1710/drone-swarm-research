"""ROS 2 policy runner node (/policy_runner) for swarm_control.

Subscribes to:
  - /uav_N/position     (nav_msgs/Odometry, frame_id='world_ned')
  - /uav_N/status       (drone_control_interfaces/DroneState)
  - /map                (nav_msgs/OccupancyGrid, frame_id='map' ENU)
  - /swarm/network_state (std_msgs/String JSON from network_monitor)
  - /policy_runner/command (std_msgs/String JSON: {"action": "start|stop"})

Builds the exact observation dict specified in docs/marl_env_spec.json, runs
either a trained MAPPO checkpoint (marl_env.mappo.MAPPOPolicy) or a baseline
policy (DecentralizedFrontierPolicy / RandomPolicy), and publishes
Mission.TYPE_GOTO (frame_id='world_ned') on /uav_N/mission.
"""

from collections import deque
import json
import math
from pathlib import Path
import sys
from types import SimpleNamespace
from typing import Any, Dict, List, Optional, Set, Tuple

import numpy as np
import rclpy
from rclpy.node import Node

from drone_control_interfaces.msg import DroneState, Mission
from nav_msgs.msg import OccupancyGrid, Odometry
from std_msgs.msg import String

from swarm_control.frames import BEST_EFFORT_QOS, MAP_QOS


def _ensure_marl_env_on_path() -> Optional[Path]:
    """Locate repo root containing marl_env and add it to sys.path if needed."""
    here = Path(__file__).resolve()
    for parent in here.parents:
        if (parent / "marl_env").is_dir():
            p_str = str(parent)
            if p_str not in sys.path:
                sys.path.insert(0, p_str)
            return parent
    return None


_REPO_ROOT = _ensure_marl_env_on_path()

from marl_env.baselines import DecentralizedFrontierPolicy, RandomPolicy  # noqa: E402
from marl_env.comm import NetworkSnapshot  # noqa: E402
from marl_env.config import EnvConfig  # noqa: E402
from marl_env.env import DISCRETE_DELTAS_NE  # noqa: E402
from marl_env.grid_map import FREE, OBSTACLE, UNKNOWN, GridMap  # noqa: E402


class PolicyRunner(Node):
    """Bridges live ROS 2 swarm telemetry to marl_env policies."""

    def __init__(self):
        super().__init__("policy_runner")
        self.declare_parameter("n_uav", 3)
        self.declare_parameter("policy_type", "mappo")  # mappo | frontier | random
        default_ckpt = (
            str(_REPO_ROOT / "results" / "checkpoints" / "mappo_comm_aware.pt")
            if _REPO_ROOT is not None
            else "results/checkpoints/mappo_comm_aware.pt"
        )
        self.declare_parameter("checkpoint_path", default_ckpt)
        self.declare_parameter("auto_start", False)
        self.declare_parameter("step_period_sec", 1.0)
        self.declare_parameter("step_size_m", 1.0)
        self.declare_parameter("cruise_alt_m", 2.0)
        self.declare_parameter("width_m", 40.0)
        self.declare_parameter("height_m", 40.0)
        self.declare_parameter("resolution_m", 0.5)
        self.declare_parameter("sensor_radius_m", 4.0)
        self.declare_parameter("obs_patch_size", 15)
        self.declare_parameter("comm_range_m", 18.0)
        self.declare_parameter("rssi_threshold_dbm", -85.0)
        self.declare_parameter("collision_radius_m", 0.6)
        self.declare_parameter("sdf_world", "")

        self.n = int(self.get_parameter("n_uav").value)
        self.policy_type = str(self.get_parameter("policy_type").value).lower()
        self.checkpoint_path = str(self.get_parameter("checkpoint_path").value)
        self.enabled = bool(self.get_parameter("auto_start").value)
        self.step_period_sec = float(self.get_parameter("step_period_sec").value)
        self.step_size_m = float(self.get_parameter("step_size_m").value)
        self.cruise_alt_m = float(self.get_parameter("cruise_alt_m").value)
        self.width_m = float(self.get_parameter("width_m").value)
        self.height_m = float(self.get_parameter("height_m").value)
        self.resolution_m = float(self.get_parameter("resolution_m").value)
        self.sensor_radius_m = float(self.get_parameter("sensor_radius_m").value)
        self.obs_patch_size = int(self.get_parameter("obs_patch_size").value)
        self.comm_range_m = float(self.get_parameter("comm_range_m").value)
        self.rssi_threshold_dbm = float(self.get_parameter("rssi_threshold_dbm").value)
        self.collision_radius_m = float(self.get_parameter("collision_radius_m").value)
        self.sdf_world = str(self.get_parameter("sdf_world").value)

        self.cfg = EnvConfig(
            n_uav=self.n,
            cruise_alt_m=self.cruise_alt_m,
            step_size_m=self.step_size_m,
            width_m=self.width_m,
            height_m=self.height_m,
            resolution_m=self.resolution_m,
            sensor_radius_m=self.sensor_radius_m,
            obs_patch_size=self.obs_patch_size,
            comm_range_m=self.comm_range_m,
            rssi_threshold_dbm=self.rssi_threshold_dbm,
            collision_radius_m=self.collision_radius_m,
        )
        self.grid_map = GridMap(
            width_m=self.width_m,
            height_m=self.height_m,
            resolution_m=self.resolution_m,
        )
        if self.sdf_world:
            self.grid_map.load_sdf_obstacles(self.sdf_world)

        self.positions_ned: Dict[int, np.ndarray] = {}
        self.statuses: Dict[int, Any] = {}
        self.belief_grids: Dict[int, np.ndarray] = {
            i: self.grid_map.new_belief_grid() for i in range(1, self.n + 1)
        }
        self.network_state: Dict[str, Any] = {}
        self.mission_pubs: Dict[int, Any] = {}

        # Minimal env-adapter object compatible with MAPPOPolicy.act / Baseline.act
        self._env_adapter = SimpleNamespace(
            agents=[f"uav_{i}" for i in range(1, self.n + 1)],
            _agent_to_id={f"uav_{i}": i for i in range(1, self.n + 1)},
            cfg=self.cfg,
            grid_map=self.grid_map,
            positions_ned=self.positions_ned,
            belief_grids=self.belief_grids,
            last_snapshot=None,
            action_space=lambda _ag: SimpleNamespace(n=len(DISCRETE_DELTAS_NE)),
        )
        self.policy = self._load_policy()

        for i in range(1, self.n + 1):
            ns = f"/uav_{i}"
            self.create_subscription(
                Odometry, f"{ns}/position", self._make_pos_cb(i), BEST_EFFORT_QOS
            )
            self.create_subscription(
                DroneState, f"{ns}/status", self._make_status_cb(i), BEST_EFFORT_QOS
            )
            self.mission_pubs[i] = self.create_publisher(Mission, f"{ns}/mission", 10)

        self.create_subscription(OccupancyGrid, "/map", self._on_map, MAP_QOS)
        self.create_subscription(String, "/swarm/network_state", self._on_network_state, 10)
        self.create_subscription(String, "/policy_runner/command", self._on_command, 10)
        self.create_timer(self.step_period_sec, self._step)

        self.get_logger().info(
            f"policy_runner up (policy={self.policy_type}, n_uav={self.n}, enabled={self.enabled})"
        )

    def _load_policy(self):
        if self.policy_type == "mappo":
            try:
                from marl_env.mappo import MAPPOPolicy
            except ImportError as exc:
                raise RuntimeError(
                    "policy_type='mappo' requires PyTorch in the runtime environment"
                ) from exc
            return MAPPOPolicy.load(self.checkpoint_path, deterministic=True, device="cpu")
        if self.policy_type == "frontier":
            return DecentralizedFrontierPolicy(seed=0)
        if self.policy_type == "random":
            return RandomPolicy(seed=0)
        raise ValueError(f"Unknown policy_type: {self.policy_type!r}")

    def _make_pos_cb(self, uid: int):
        def cb(msg: Odometry):
            p = msg.pose.pose.position
            pos = np.array([float(p.x), float(p.y), float(p.z)], dtype=np.float64)
            self.positions_ned[uid] = pos
            self.grid_map.observe(pos, self.sensor_radius_m, self.belief_grids[uid])

        return cb

    def _make_status_cb(self, uid: int):
        def cb(msg: DroneState):
            self.statuses[uid] = msg

        return cb

    def _on_map(self, msg: OccupancyGrid):
        data = np.asarray(msg.data, dtype=np.int8)
        expected = self.grid_map.rows * self.grid_map.cols
        if data.size != expected:
            return
        grid_2d = data.reshape((self.grid_map.rows, self.grid_map.cols))
        obs_mask = grid_2d == OBSTACLE
        if np.any(obs_mask):
            self.grid_map.obstacles |= obs_mask
            self.grid_map.grid[obs_mask] = OBSTACLE
            for uid in self.belief_grids:
                self.belief_grids[uid][obs_mask] = OBSTACLE
        free_mask = grid_2d == FREE
        if np.any(free_mask):
            self.grid_map.grid[free_mask] = FREE
            for uid in self.belief_grids:
                # Sync known free cells from /map where belief is still UNKNOWN
                unknown_here = self.belief_grids[uid] == UNKNOWN
                self.belief_grids[uid][free_mask & unknown_here] = FREE

    def _on_network_state(self, msg: String):
        try:
            self.network_state = json.loads(msg.data)
        except json.JSONDecodeError as exc:
            self.get_logger().warn(f"invalid /swarm/network_state JSON: {exc}")

    def _on_command(self, msg: String):
        try:
            cmd = json.loads(msg.data)
        except json.JSONDecodeError as exc:
            self.get_logger().warn(f"invalid /policy_runner/command JSON: {exc}")
            return
        action = str(cmd.get("action", "")).lower()
        if action == "start":
            self.enabled = True
            self.get_logger().info("policy_runner started")
        elif action in ("stop", "pause"):
            self.enabled = False
            self.get_logger().info("policy_runner paused")
        else:
            self.get_logger().warn(f"unknown policy_runner action: {action}")

    def _parse_network_graph(
        self,
    ) -> Tuple[Dict[int, Set[int]], Dict[Tuple[int, int], Dict[str, Any]], Dict[int, int]]:
        adj: Dict[int, Set[int]] = {i: set() for i in range(0, self.n + 1)}
        edge_lookup: Dict[Tuple[int, int], Dict[str, Any]] = {}
        for e in self.network_state.get("edges", []):
            src = int(e.get("src", -1))
            dst = int(e.get("dst", -1))
            edge_lookup[(src, dst)] = e
            edge_lookup[(dst, src)] = e
            if e.get("connected", False) and src in adj and dst in adj:
                adj[src].add(dst)
                adj[dst].add(src)

        hop_counts: Dict[int, int] = {0: 0}
        q = deque([0])
        while q:
            cur = q.popleft()
            for nxt in adj.get(cur, ()):
                if nxt not in hop_counts:
                    hop_counts[nxt] = hop_counts[cur] + 1
                    q.append(nxt)
        return adj, edge_lookup, hop_counts

    def _compute_frontier_radar(self, uid: int) -> np.ndarray:
        radar = np.zeros(11, dtype=np.float32)
        frontiers = GridMap.compute_frontiers(self.belief_grids[uid])
        ys, xs = np.nonzero(frontiers)
        if len(ys) == 0:
            radar[10] = 1.0
            return radar

        pos = self.positions_ned[uid]
        f_e = self.grid_map.origin_x + (xs + 0.5) * self.grid_map.res
        f_n = self.grid_map.origin_y + (ys + 0.5) * self.grid_map.res
        dn = f_n - pos[0]
        de = f_e - pos[1]
        dists = np.hypot(dn, de)

        best = int(np.argmin(dists))
        d_min = float(dists[best])
        if d_min > 1e-6:
            radar[8] = float(dn[best] / d_min)
            radar[9] = float(de[best] / d_min)
        max_diag = math.hypot(self.width_m, self.height_m)
        radar[10] = float(np.clip(d_min / max(1.0, max_diag), 0.0, 1.0))

        angles = np.arctan2(de, dn)
        sectors = (
            np.floor(((angles + math.pi / 8.0) % (2.0 * math.pi)) / (math.pi / 4.0)).astype(int)
            % 8
        )
        weights = 1.0 / (1.0 + dists / max(1.0, self.sensor_radius_m))
        sector_sums = np.bincount(sectors, weights=weights, minlength=8)
        total_w = float(sector_sums.sum())
        if total_w > 1e-6:
            radar[:8] = (sector_sums / total_w).astype(np.float32)
        return radar

    def _compute_action_mask(self, uid: int) -> np.ndarray:
        mask = np.ones(len(DISCRETE_DELTAS_NE), dtype=np.float32)
        pos = self.positions_ned[uid]
        belief = self.belief_grids[uid]
        r_cells = max(0, int(math.ceil((self.collision_radius_m * 0.5) / self.grid_map.res)))
        for idx in range(1, len(DISCRETE_DELTAS_NE)):
            dn, de = DISCRETE_DELTAS_NE[idx]
            cand_n = float(pos[0] + dn * self.step_size_m)
            cand_e = float(pos[1] + de * self.step_size_m)
            if not self.grid_map.is_in_bounds_ned(cand_n, cand_e):
                mask[idx] = 0.0
                continue
            cell = self.grid_map.ned_to_cell(cand_n, cand_e)
            if cell is None:
                mask[idx] = 0.0
                continue
            cc, cr = cell
            r0 = max(0, cr - r_cells)
            r1 = min(self.grid_map.rows - 1, cr + r_cells)
            c0 = max(0, cc - r_cells)
            c1 = min(self.grid_map.cols - 1, cc + r_cells)
            if np.any(belief[r0 : r1 + 1, c0 : c1 + 1] == OBSTACLE):
                mask[idx] = 0.0
        return mask

    def build_observations(self) -> Dict[str, Dict[str, np.ndarray]]:
        """Construct spec-compliant observation dicts for all n UAVs."""
        adj, edge_lookup, hop_counts = self._parse_network_graph()
        gcs_reachable = sorted(u for u in hop_counts if u != 0)
        self._env_adapter.last_snapshot = NetworkSnapshot(
            edges=[],
            adjacency=adj,
            gcs_reachable=gcs_reachable,
            hop_counts=hop_counts,
            fully_connected=(len(gcs_reachable) == self.n),
            relay_uavs=set(),
        )
        n_other = max(1, self.n - 1)
        half_h = max(1.0, self.height_m / 2.0)
        half_w = max(1.0, self.width_m / 2.0)
        max_expected_delay = max(
            1.0,
            float(
                self.cfg.base_latency_steps
                + self.cfg.latency_per_hop_steps * self.n
                + self.cfg.latency_jitter_steps
                + 1
            ),
        )

        obs: Dict[str, Dict[str, np.ndarray]] = {}
        for uid in range(1, self.n + 1):
            pos = self.positions_ned.get(uid, np.zeros(3, dtype=np.float64))
            pose_norm = np.array(
                [
                    pos[0] / half_h,
                    pos[1] / half_w,
                    pos[2] / max(1.0, self.cruise_alt_m * 2.0),
                ],
                dtype=np.float32,
            )
            local_map = self.grid_map.extract_egocentric_patch(
                pos, self.belief_grids[uid], patch_size=self.obs_patch_size
            )
            frontier_radar = self._compute_frontier_radar(uid)

            reachable = uid in hop_counts
            neighbors_connected = [j for j in adj.get(uid, ()) if j != 0]
            pdrs = [
                float(edge_lookup[(uid, j)].get("pdr", 0.0))
                for j in neighbors_connected
                if (uid, j) in edge_lookup
            ]
            if 0 in adj.get(uid, ()) and (uid, 0) in edge_lookup:
                pdrs.append(float(edge_lookup[(uid, 0)].get("pdr", 0.0)))
            avg_pdr = float(np.mean(pdrs)) if pdrs else 0.0

            other_ids = [j for j in range(1, self.n + 1) if j != uid]
            neighbor_rel = np.zeros((n_other, 4), dtype=np.float32)
            min_dist_norm = 1.0
            for idx, j in enumerate(other_ids):
                if j in adj.get(uid, ()) and j in self.positions_ned:
                    d_ne = self.positions_ned[j][:2] - pos[:2]
                    dist = float(np.hypot(d_ne[0], d_ne[1]))
                    min_dist_norm = min(
                        min_dist_norm, min(1.0, dist / max(1.0, self.comm_range_m))
                    )
                    edge = edge_lookup.get((uid, j))
                    rssi_norm = (
                        float(
                            np.clip(
                                (float(edge.get("rssi_dbm", self.rssi_threshold_dbm)) - self.rssi_threshold_dbm)
                                / 40.0,
                                -1.0,
                                1.0,
                            )
                        )
                        if edge is not None
                        else 0.0
                    )
                    neighbor_rel[idx] = np.array(
                        [
                            np.clip(d_ne[0] / max(1.0, self.comm_range_m), -2.0, 2.0),
                            np.clip(d_ne[1] / max(1.0, self.comm_range_m), -2.0, 2.0),
                            1.0,
                            rssi_norm,
                        ],
                        dtype=np.float32,
                    )

            hop_norm = float(hop_counts[uid]) / float(self.n) if reachable else 1.0
            if reachable:
                est_delay = float(
                    self.cfg.base_latency_steps
                    + self.cfg.latency_per_hop_steps * hop_counts[uid]
                )
                if self.cfg.retransmit_delay_on_low_pdr and avg_pdr < 0.7:
                    est_delay += 1.0
                est_latency_norm = float(np.clip(est_delay / max_expected_delay, 0.0, 1.0))
            else:
                est_latency_norm = 1.0

            comm_state = np.array(
                [
                    1.0 if reachable else 0.0,
                    min_dist_norm,
                    len(neighbors_connected) / float(n_other),
                    hop_norm,
                    avg_pdr,
                    est_latency_norm,
                ],
                dtype=np.float32,
            )

            obs[f"uav_{uid}"] = {
                "pose_ned": pose_norm,
                "local_map": local_map,
                "frontier_radar": frontier_radar,
                "comm_state": comm_state,
                "neighbor_rel": neighbor_rel,
                "action_mask": self._compute_action_mask(uid),
            }
        return obs

    def _step(self):
        if not self.enabled:
            return
        if len(self.positions_ned) < self.n:
            return

        obs = self.build_observations()
        actions = self.policy.act(self._env_adapter, obs)

        for uid in range(1, self.n + 1):
            st = self.statuses.get(uid)
            if st is not None and not (getattr(st, "armed", False) and getattr(st, "offboard", False)):
                continue
            act_idx = int(actions.get(f"uav_{uid}", 0))
            if act_idx == 0:
                continue
            dn, de = DISCRETE_DELTAS_NE[act_idx]
            pos = self.positions_ned[uid]
            target_n = float(
                np.clip(
                    pos[0] + dn * self.step_size_m,
                    self.grid_map.origin_y + 0.5,
                    self.grid_map.origin_y + self.height_m - 0.5,
                )
            )
            target_e = float(
                np.clip(
                    pos[1] + de * self.step_size_m,
                    self.grid_map.origin_x + 0.5,
                    self.grid_map.origin_x + self.width_m - 0.5,
                )
            )
            target_d = -self.cruise_alt_m

            m = Mission()
            m.header.stamp = self.get_clock().now().to_msg()
            m.header.frame_id = "world_ned"
            m.drone_id = uid
            m.type = int(Mission.TYPE_GOTO)
            m.altitude_m = self.cruise_alt_m
            m.target_ned = [target_n, target_e, target_d]
            m.name = f"policy_{self.policy_type}"
            self.mission_pubs[uid].publish(m)


def main(args=None):
    rclpy.init(args=args)
    node = PolicyRunner()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
