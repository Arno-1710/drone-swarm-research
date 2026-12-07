"""Wireless communication & multi-hop graph model for multi-UAV swarms.

Mirrors the RF link model in ros2_ws/src/swarm_control/swarm_control/network_monitor.py
(log-distance path loss, logistic PDR, multi-hop BFS from GCS node 0) and extends
it with obstacle attenuation, stochastic packet loss, and relay-bridge detection.
"""

from collections import deque
from dataclasses import dataclass, field
import math
from typing import Any, Callable, Dict, List, Optional, Sequence, Set, Tuple

import numpy as np


@dataclass(frozen=True)
class LinkMetrics:
    src: int
    dst: int
    dist_m: float
    rssi_dbm: float
    pdr: float
    connected: bool
    obstacle_hits: int = 0
    est_latency_ms: float = 0.0


@dataclass
class NetworkSnapshot:
    edges: List[LinkMetrics]
    adjacency: Dict[int, Set[int]]
    gcs_reachable: List[int]
    hop_counts: Dict[int, int]  # node_id -> hops from GCS (0), omitted if unreachable
    fully_connected: bool
    relay_uavs: Set[int]  # UAVs whose removal reduces gcs_reachable
    dropped_edges: List[LinkMetrics] = field(default_factory=list)


@dataclass
class QueuedMessage:
    """In-flight packet delayed by multi-hop latency / retransmissions."""

    src: int
    dst: int
    sent_step: int
    deliver_step: int
    hops: int
    payload: Any


class MessageDelayQueue:
    """Discrete-time delivery queue for delayed UAV<->UAV and UAV<->GCS packets."""

    def __init__(self) -> None:
        self._queue: List[QueuedMessage] = []

    def enqueue(self, msg: QueuedMessage) -> None:
        self._queue.append(msg)

    def pop_due(self, current_step: int) -> List[QueuedMessage]:
        due: List[QueuedMessage] = []
        remaining: List[QueuedMessage] = []
        for msg in self._queue:
            if msg.deliver_step <= current_step:
                due.append(msg)
            else:
                remaining.append(msg)
        self._queue = remaining
        return due

    def pending_count(self) -> int:
        return len(self._queue)

    def clear(self) -> None:
        self._queue.clear()


class CommModel:
    """Log-distance RF propagation + multi-hop connectivity graph."""

    def __init__(
        self,
        comm_range_m: float = 30.0,
        gcs_pos_ned: Sequence[float] = (0.0, 0.0, 0.0),
        tx_power_dbm: float = 20.0,
        path_loss_exp: float = 2.4,
        rssi_threshold_dbm: float = -85.0,
        obstacle_attenuation_db: float = 0.0,
    ):
        self.comm_range_m = float(comm_range_m)
        self.gcs_pos_ned = (float(gcs_pos_ned[0]), float(gcs_pos_ned[1]), float(gcs_pos_ned[2]))
        self.tx_power_dbm = float(tx_power_dbm)
        self.path_loss_exp = float(path_loss_exp)
        self.rssi_threshold_dbm = float(rssi_threshold_dbm)
        self.obstacle_attenuation_db = float(obstacle_attenuation_db)

    def link_metrics(
        self,
        src: int,
        dst: int,
        p1: Sequence[float],
        p2: Sequence[float],
        obstacle_hits: int = 0,
    ) -> LinkMetrics:
        """Compute RF link metrics between two world_ned positions."""
        dist = math.sqrt(
            (p1[0] - p2[0]) ** 2 + (p1[1] - p2[1]) ** 2 + (p1[2] - p2[2]) ** 2
        )
        d_eff = max(dist, 1.0)
        # Log-distance path-loss model (ref loss 40 dB at 1 m for 2.4 GHz),
        # matching network_monitor.py, plus optional obstacle attenuation.
        path_loss = 40.0 + 10.0 * self.path_loss_exp * math.log10(d_eff)
        path_loss += obstacle_hits * self.obstacle_attenuation_db
        rssi = self.tx_power_dbm - path_loss

        in_range = dist <= self.comm_range_m and rssi >= self.rssi_threshold_dbm
        if dist <= self.comm_range_m * 1.25:
            exponent = max(-40.0, min(40.0, -(rssi - self.rssi_threshold_dbm) / 3.0))
            pdr = 1.0 / (1.0 + math.exp(exponent))
        else:
            pdr = 0.0

        # Estimated single-hop RF + MAC/retransmission latency (ms)
        if in_range:
            expected_tx = 1.0 / max(pdr, 0.1)
            est_latency_ms = round(15.0 + 0.25 * dist + 25.0 * (expected_tx - 1.0) + 5.0 * obstacle_hits, 2)
        else:
            est_latency_ms = float("inf")

        return LinkMetrics(
            src=src,
            dst=dst,
            dist_m=round(dist, 3),
            rssi_dbm=round(rssi, 2),
            pdr=round(pdr, 4),
            connected=bool(in_range),
            obstacle_hits=int(obstacle_hits),
            est_latency_ms=est_latency_ms,
        )

    @staticmethod
    def _bfs_from_gcs(
        adj: Dict[int, Set[int]], excluded: Optional[int] = None
    ) -> Dict[int, int]:
        """Return hop counts from GCS (node 0) for all reachable nodes."""
        hops: Dict[int, int] = {0: 0}
        q = deque([0])
        while q:
            cur = q.popleft()
            for nxt in adj.get(cur, ()):
                if nxt == excluded or nxt in hops:
                    continue
                hops[nxt] = hops[cur] + 1
                q.append(nxt)
        return hops

    def evaluate(
        self,
        positions_ned: Dict[int, Sequence[float]],
        obstacle_counter: Optional[Callable[[Sequence[float], Sequence[float]], int]] = None,
        rng: Optional[np.random.Generator] = None,
        stochastic_pdr: bool = False,
    ) -> NetworkSnapshot:
        """Evaluate full pairwise + GCS connectivity graph.

        Args:
            positions_ned: Mapping 1-based UAV ID -> (n, e, d) in world_ned.
            obstacle_counter: Optional callable(p1, p2) -> number of obstacle cells hit.
            rng: Optional numpy Generator for stochastic packet drop sampling.
            stochastic_pdr: If True, sample link availability using PDR.
        """
        uav_ids = sorted(positions_ned.keys())
        adj: Dict[int, Set[int]] = {0: set()}
        for uid in uav_ids:
            adj[uid] = set()

        edges: List[LinkMetrics] = []
        dropped_edges: List[LinkMetrics] = []

        def _is_active(m: LinkMetrics) -> bool:
            if not m.connected:
                return False
            if stochastic_pdr and rng is not None:
                ok = bool(rng.random() < m.pdr)
                if not ok:
                    dropped_edges.append(m)
                return ok
            return True

        # GCS <-> UAV links
        for uid in uav_ids:
            hits = obstacle_counter(self.gcs_pos_ned, positions_ned[uid]) if obstacle_counter else 0
            m = self.link_metrics(0, uid, self.gcs_pos_ned, positions_ned[uid], obstacle_hits=hits)
            if _is_active(m):
                adj[0].add(uid)
                adj[uid].add(0)
            edges.append(m)

        # UAV <-> UAV links
        for idx, i in enumerate(uav_ids):
            for j in uav_ids[idx + 1 :]:
                hits = obstacle_counter(positions_ned[i], positions_ned[j]) if obstacle_counter else 0
                m = self.link_metrics(i, j, positions_ned[i], positions_ned[j], obstacle_hits=hits)
                if _is_active(m):
                    adj[i].add(j)
                    adj[j].add(i)
                edges.append(m)

        hops = self._bfs_from_gcs(adj)
        gcs_reachable = sorted(n for n in hops if n != 0)
        fully_connected = len(uav_ids) > 0 and len(gcs_reachable) == len(uav_ids)

        # Identify relay UAVs: a UAV r is a relay if removing r disconnects at least
        # one OTHER currently reachable UAV from the GCS.
        relay_uavs: Set[int] = set()
        if len(gcs_reachable) >= 2:
            base_set = set(gcs_reachable)
            for candidate in gcs_reachable:
                hops_without = self._bfs_from_gcs(adj, excluded=candidate)
                still_reachable = {n for n in hops_without if n != 0}
                if len(base_set - {candidate} - still_reachable) > 0:
                    relay_uavs.add(candidate)

        return NetworkSnapshot(
            edges=edges,
            adjacency=adj,
            gcs_reachable=gcs_reachable,
            hop_counts=hops,
            fully_connected=fully_connected,
            relay_uavs=relay_uavs,
            dropped_edges=dropped_edges,
        )
