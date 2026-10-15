"""Autopilot-agnostic drone control interface (Milestone 2).

This module defines the CONTRACT between the high-level command layer
(drone_server services) and the specific autopilot that executes it
(PX4 offboard today; ArduPilot/MAVSDK later).

High-level code must ONLY import this base class — never a concrete
backend — so swapping or adding autopilots does not touch command logic.

Coordinate frame: local NED (North-East-Down), metres.  Up is NEGATIVE z,
matching PX4's native convention.  Convenience helpers below hide the
sign flip so callers can think in "positive altitude".
"""

from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from typing import List


@dataclass
class DroneState:
    """Autopilot-agnostic snapshot of vehicle state (mirrors DroneState.msg)."""

    drone_id: int = 0
    armed: bool = False
    offboard: bool = False
    # [x North, y East, z Down] — NED, metres
    position_ned: List[float] = field(default_factory=lambda: [0.0, 0.0, 0.0])
    target_ned: List[float] = field(default_factory=lambda: [0.0, 0.0, 0.0])
    battery_pct: float = -1.0


class DroneInterface(ABC):
    """Abstract flight-control backend.

    Every method returns True if the command was *accepted* (sent), not
    necessarily completed — completion is observable via state().  This
    keeps the interface non-blocking and backend-independent.
    """

    # --- helpers (concrete; shared by all backends) -----------------------
    @staticmethod
    def altitude_to_ned_z(altitude_m: float) -> float:
        """Positive altitude (metres up) -> NED z (negative up)."""
        return -abs(float(altitude_m))

    # --- commands (abstract; each backend implements) ---------------------
    @abstractmethod
    def arm(self, arm: bool = True) -> bool:
        """Arm (True) or disarm (False) the vehicle."""

    @abstractmethod
    def takeoff(self, altitude_m: float = 2.0) -> bool:
        """Arm, enter offboard, and climb to altitude_m (metres, positive up)."""

    @abstractmethod
    def goto_ned(self, x: float, y: float, z: float) -> bool:
        """Fly to absolute local NED position (x, y, z) in metres."""

    @abstractmethod
    def move_ned(self, dx: float, dy: float, dz: float) -> bool:
        """Move relative to current position by (dx, dy, dz) NED metres."""

    @abstractmethod
    def hold(self) -> bool:
        """Hold the current position (hover)."""

    @abstractmethod
    def land(self) -> bool:
        """Descend and land at the current horizontal position."""

    # --- telemetry (abstract) --------------------------------------------
    @abstractmethod
    def state(self) -> DroneState:
        """Return the latest known vehicle state."""

    @property
    def drone_id(self) -> int:
        """Stable identity used to route commands (Milestone 3 swarm)."""
        return self.state().drone_id
