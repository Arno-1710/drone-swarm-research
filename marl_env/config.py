"""Configuration dataclass for the headless communication-aware MARL environment."""

from dataclasses import dataclass, field
from typing import Optional, Tuple


@dataclass
class EnvConfig:
    """Parameters for CommunicationAwareExplorationEnv.

    Defaults mirror swarm_control (network_monitor.py & exploration_map.py)
    so policies trained headlessly align with the Gazebo/PX4 research stack.
    """

    # Swarm & episode
    n_uav: int = 3
    max_steps: int = 200
    cruise_alt_m: float = 2.0
    step_size_m: float = 1.0
    spawn_spacing_m: float = 2.0
    collision_radius_m: float = 0.6
    continuous_actions: bool = False

    # Map & sensing (mirrors exploration_map.py)
    width_m: float = 40.0
    height_m: float = 40.0
    resolution_m: float = 0.5
    sensor_radius_m: float = 4.0
    obs_patch_size: int = 15  # odd integer, egocentric local map patch (cells)
    sdf_world: Optional[str] = None
    procedural_obstacles: int = 6  # used only if sdf_world is None

    # Communication model (mirrors network_monitor.py)
    gcs_pos_ned: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    comm_range_m: float = 18.0
    tx_power_dbm: float = 20.0
    path_loss_exp: float = 2.4
    rssi_threshold_dbm: float = -85.0
    obstacle_attenuation_db: float = 4.0  # extra path loss per obstacle wall hit
    stochastic_pdr: bool = True
    bandwidth_msgs_per_step: int = 64  # max cell updates exchanged per link per step
    base_latency_steps: int = 0  # fixed transmission delay in simulation steps
    latency_per_hop_steps: int = 1  # additional delay steps per routing hop
    latency_jitter_steps: int = 0  # optional uniform random jitter [0, jitter] steps
    retransmit_delay_on_low_pdr: bool = True  # +1 step delay when link PDR < 0.7
    step_dt_ms: float = 200.0  # nominal control step duration for latency_ms reporting

    # Reward weights
    w_explore: float = 0.10
    w_gcs_sync: float = 0.05
    w_connected: float = 0.02
    w_disconnected: float = -0.08
    w_relay: float = 0.05
    w_collision: float = -2.0
    w_step: float = -0.01
    coverage_target_pct: float = 95.0
    w_complete_bonus: float = 20.0

    # Extra options
    render_mode: Optional[str] = None
    extra: dict = field(default_factory=dict)
