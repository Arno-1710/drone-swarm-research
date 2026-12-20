# Swarm Drones — Research Brief for WTA-LAB

> Purpose: a portfolio-grade survey behind the WTA-LAB project — 2–5 simulated drones with a leader–follower formation and a leader that returns home along a remembered path after GPS, C2 radio, and video are lost.
> Written 2026-11-16. Facts about PX4/Gazebo/QGC should be re-verified against the versions you actually run.

---

## 1. Executive summary

- A **swarm** is multiple autonomous vehicles that coordinate through local rules and limited communication, without a single point of failure, to achieve a global goal.
- Three properties define a swarm (Brambilla et al., 2013): **scalability**, **robustness** (to member loss), and **flexibility** (to task change).
- The WTA-LAB v1 design is deliberately simpler than a full swarm: **one leader + 2–5 followers**. That is a *hierarchical leader–follower* architecture — easier to certify, easier to demo, and a legitimate first step toward decentralized control.
- The hard, distinctive part is **resilience of the leader**: when GNSS, telemetry, and video are all denied, the leader must navigate home on a remembered path using onboard sensing and dead reckoning. This maps to the research area of **GPS-denied navigation** and **failsafe autonomy**.
- **PX4 + Gazebo Harmonic + QGC** is a strong choice for this: real flight-stack behavior (EKF2, failsafes, MAVLink), a free ground station for demos, and multi-vehicle SITL support on Linux.
- Main engineering risk: **dead-reckoning drift**. Without GNSS or external aiding, position error grows with time. Your experiment must measure that drift, not hide it.

---

## 2. What makes a drone swarm a swarm

| Property | Meaning | How WTA-LAB expresses it |
|---|---|---|
| Scalability | Adding units does not need centralized re-tuning | Same follower node/params for drones 2..N, only IDs/offsets change |
| Robustness | Mission continues after a unit is lost | Follower re-joins formation; optional leader failover |
| Flexibility | Re-tasking without redesign | Formation geometry and mission as configuration, not code |

Contrast with **single-drone autonomy**: a swarm's value comes from *coordination*, *redundancy*, and *spatial coverage* — not from one drone being smarter.

---

## 3. Control architectures

### 3.1 Centralized
One ground station or leader computes everything; members execute.
- **Pros:** simplest to reason about, globally optimal plans.
- **Cons:** single point of failure, limited radio range, latency.
- **WTA-LAB use:** the pilot + QGC is centralized *supervision*; the leader is centralized *coordination* for followers.

### 3.2 Decentralized / distributed
Each member runs the same local policy; coordination emerges from neighbor information.
- **Pros:** robust, scalable, no single point of failure.
- **Cons:** harder to guarantee formation tightness and collision avoidance; needs reliable local comms.
- **Examples:** flocking, consensus formation control, potential fields.

### 3.3 Hierarchical leader–follower (WTA-LAB v1)
Followers hold a geometric offset relative to the leader's state.

```
        [ F2 ]        [ F3 ]
            \          /
             \        /
              [ LEADER ]  ── commanded by pilot / mission
             /        \
            /          \
        [ F1 ]        [ F4 ]

offset_i(t) = R(ψ_leader(t)) · offset_i^body + leader_position(t)
```

- **Pros:** one control law per follower, predictable geometry, easy to demo in QGC.
- **Cons:** leader is a bottleneck; if the leader is lost the formation has no reference.
- **Mitigation:** **leader failover** — followers run a small leader-election rule (e.g. highest battery above threshold, tie-break by lowest MAVLink system ID), then re-anchor offsets to the new leader. Even a simple rule makes the project's story much stronger.

### 3.4 Virtual structure / rigid graph
The formation is a rigid body; each vehicle tracks its slot. Strong formation accuracy, brittle to member loss unless the graph can reconfigure.

### 3.5 Behavior-based
Each vehicle blends behaviors (goto, avoid, keep-formation, land) with weights. Simple, reactive, but hard to prove; used in many research swarms.

---

## 4. Core algorithms worth citing

### 4.1 Flocking (Reynolds, 1987; Olfati-Saber, 2006)
Three local rules produce emergent group motion:

| Rule | Steering | WTA-LAB relevance |
|---|---|---|
| Separation | Repel from close neighbors | Collision avoidance between 2–5 drones |
| Alignment | Match neighbor velocity | Smooth formation motion |
| Cohesion | Steer toward group centroid | Keeps fleet together |

Olfati-Saber formalizes flocking with a **consensus protocol** on velocity plus a **connectivity-preserving** term.

### 4.2 Consensus and formation control (Ren & Beard; Fax & Murray)
For agents with states `x_i`, the linear consensus law is:

```
u_i = -Σ_j a_ij (x_i - x_j)          (graph Laplacian L, u = -L x)
```

Leader–follower consensus adds a pinned term `-b_i (x_i - x_leader)`. Convergence rate and formation error are set by the graph's eigenvalues — useful if you want a rigorous section in your report.

### 4.3 Potential fields / artificial physics
Attractive field to the goal + repulsive field from obstacles/neighbors. Prone to **local minima**; usually combined with a planner or a tangential escape term.

### 4.4 Task allocation
- **CBBA** (Choi, Brunet & How, 2009): decentralized auction with consensus; scales to many agents and tasks.
- **Hungarian algorithm**: optimal assignment for small N (your N ≤ 5 — entirely feasible centrally).
- WTA-LAB v1 does not need task allocation; mention it as future work (e.g. splitting a search area).

### 4.5 Path planning
A*, Dijkstra, RRT*, Dubins/Reeds–Shepp curves for fixed-wing; Voronoi partitions for area coverage. In simulation, Gazebo worlds (`walls.sdf`, `forest.sdf`, `baylands.sdf`) give ready-made obstacle courses.

### 4.6 GPS-denied navigation (the core of your feature)
| Technique | Sensors | Notes |
|---|---|---|
| Dead reckoning | IMU + barometer (+ compass) | Cheap; drift grows ~linearly/quadratically with time |
| Optical flow + sonar/lidar | Downward camera + range | Good for slow, low-altitude flight; PX4 supports flow fusion |
| Visual-inertial odometry (VIO) | Stereo/mono camera + IMU | ORB-SLAM3, VINS-Fusion, PX4 `x500_vision` model in SITL |
| Visual teach-and-repeat | Camera + keyframes | *Directly matches "remembered path"*: store keyframes/breadcrumbs, replay visually |
| Terrain-relative navigation | Radar/lidar + DEM | Military-grade; out of scope for v1 |
| UWB / ranging anchors | UWB radios | Infrastructure-dependent; good future work |

**Path memory is not magic.** Storing waypoints gives you a *route*, but following it without GNSS still requires an onboard estimate of where you are. The realistic v1 claim is:
> "On loss of GNSS and C2, the leader replays the recorded route in local coordinates using EKF2 dead reckoning (IMU + baro + compass), and returns within X m of home."

Then report drift honestly, and list VIO/flow as the upgrade path.

---

## 5. Communication and denial

### 5.1 Links in a typical UAV swarm
| Link | Typical tech | Carries | Failure mode |
|---|---|---|---|
| C2 / telemetry | SiK 433/915 MHz, Wi-Fi, LTE/5G | MAVLink commands + telemetry | Jamming, range, antenna shadowing |
| Video | 5.8 GHz analog, Wi-Fi, LTE | FPV stream | Same as above; usually first to degrade |
| Inter-agent | Wi-Fi mesh (802.11s), DDS over Wi-Fi, ESP-NOW, LoRa | Formation state, task bids | Partition, latency, packet loss |
| GNSS | GPS/GLONASS/Galileo/BeiDou | Position, time | Jamming, spoofing, urban canyon |

### 5.2 Protocol stacks
- **MAVLink** — lightweight binary protocol used by PX4/ArduPilot and QGC. Telemetry, commands, missions. Not designed for high-rate inter-agent mesh traffic, though MAVLink routing exists.
- **ROS 2 / DDS** — pub-sub with QoS; natural for formation logic and multi-robot namespacing. Bridges to Gazebo via `ros_gz_bridge` and to PX4 via `uxrce-dds-agent`.
- **MAVSDK** — higher-level API (Python/C++) over MAVLink; fastest route to offboard control without ROS 2.

### 5.3 Failure taxonomy for WTA-LAB
```
                 ┌── GNSS loss ────────────► position source lost
Blackout event ──┼── C2 link loss ─────────► pilot/QGC heartbeat lost
                 ├── Video loss ───────────► operator situational awareness lost
                 └── Combined ─────────────► the scenario you actually demo
```
Each has a different *detector* and a different *response*; treat them separately in code and in the report.

---

## 6. PX4 failsafes that matter

PX4 already implements several responses; your path-memory layer sits on top. Key parameters (verify enums in QGC → Vehicle Setup → Parameters):

| Trigger | Parameter(s) | Typical setting |
|---|---|---|
| Data-link (GCS) loss | `COM_DL_LOSS_T`, `NAV_DLL_ACT`, `COM_DLL_EXCEPT` | 10 s timeout; action = Return |
| RC loss | `COM_RC_LOSS_T`, `NAV_RCL_ACT`, `COM_RCL_EXCEPT` | 0.5 s; action = Return |
| GNSS loss | `COM_GNSSLOSS_ACT` (0 warn … 1 Return, 2 Land, 3 Terminate) | Return or Land |
| Position estimate degraded | `COM_POS_FS_EPH`, `COM_POS_FS_ACT` | Descend vs terminate |
| Dead-reckoning limit | `EKF2_NOAID_TOUT` | Bounds how long EKF2 will coast without aiding |
| GPS fusion control | `EKF2_GPS_CTRL` | `0` = do not fuse GPS (useful for testing) |
| RTL behaviour | `RTL_RETURN_ALT`, `RTL_LAND_DELAY` | Altitude and hover-before-land |

**Important subtlety:** PX4's *Return* mode needs a valid position estimate. If GNSS is truly gone and EKF2 has coasted past its limit, PX4 will not magically fly home — it will land or descend. So "leader returns on remembered path" must be **your autonomy layer**, not just `NAV_DLL_ACT=2`. That distinction is a strong point to make in your report and demo.

---

## 7. Designing the resilient leader

### 7.1 State machine
```
        ┌──────────┐  healthy, recording breadcrumbs
        │  MISSION │────────────────────────────┐
        └────┬─────┘                            │
             │ blackout detected                │
             ▼                                  │
     ┌───────────────┐  path valid?  ┌──────────▼─────────┐
     │ RETURN_HOME   │──────────────►│  HOME / LAND       │
     │ (replay path) │               └────────────────────┘
     └───────┬───────┘
             │ estimate invalid / timeout
             ▼
     ┌───────────────┐
     │ HOLD_AND_SCAN │  (hover, try to re-acquire GPS / link)
     └───────────────┘
```

### 7.2 Path memory
- Record at 5–10 Hz while healthy: local NED position, heading, altitude, timestamp, GPS fix quality, link state.
- Store in a ring buffer onboard (and log to CSV/rosbag for analysis).
- On trigger, iterate the buffer **in reverse**, emitting velocity/position setpoints; slow down near home; switch to precision land when within a few metres.
- Add a "confidence" check: if EKF2 innovation or battery indicates the estimate is unusable, stop replay and hold.

### 7.3 What to measure
| Metric | Why |
|---|---|
| Return success rate (n=10) | Headline result |
| Final position error vs. recorded home (m) | Accuracy of memory + drift |
| Time-to-home (s) | Operational relevance |
| Blackout detection latency (s) | Reactivity of your logic |
| Max cross-track deviation during replay (m) | Quality of path following |
| Formation error before blackout (m) | Context for the run |
| RTF (real-time factor) and CPU% | Simulation credibility |

### 7.4 Leader failover (stretch goal)
If the leader is lost, followers elect a new leader (battery, link quality, lowest system ID), re-anchor offsets, and continue. Even simulated, this makes the project read as a *swarm* rather than *one smart drone plus extras*.

---

## 8. Real-world context (for the introduction of your report)

- **Research lineages:** EPFL (Swarm-Intelligence Lab), ULB IRIDIA, Harvard Kilobot, UPenn GRASP (Crazyflie), Sheffield Natural Robotics Lab.
- **Programs:** DARPA OFFSET (swarm tactics, 2017–2021); drone light shows (Intel/SKYMAGIC) as the most visible commercial swarm; agricultural swarms (multi-sprayer coverage); search-and-rescue and wildfire monitoring.
- **Regulation:** FAA Part 107 (US), EASA U-space/SORA (EU), national CAAs elsewhere. Swarm operations are generally *not* covered by routine waivers — a good "limitations and ethics" section.
- **Why simulation first:** repeatability, failure injection, cost, and safety. Real swarms hit RF congestion, GPS multipath, and regulatory limits immediately.

---

## 9. Simulation platform comparison

| Platform | Physics fidelity | Real autopilot | Max practical scale | ROS 2 | Setup effort | Best for |
|---|---|---|---|---|---|---|
| **PX4 SITL + Gazebo Harmonic + QGC** | High (Gazebo physics, sensor models) | Yes (full PX4) | 5–20 (headless) | Yes (`ros_gz_bridge`, uXRCE-DDS) | Medium | WTA-LAB: realism + QGC demo |
| ArduPilot SITL + Gazebo/JSBSim | High | Yes (ArduPilot) | 5–20 | Yes (via MAVROS/ROS 2) | Medium | Same class, different ecosystem |
| **Crazyswarm2** (Crazyflie) | Medium | Real Crazyflie firmware | 10–50+ | Yes | Medium | Research swarms, real-hardware transfer |
| **gym-pybullet-drones** | Medium-low | No | 100s (RL) | Partial | Low | Multi-agent RL, fast experiments |
| **Webots** | Medium | No (custom controllers) | 10–50 | Yes | Low | Teaching, quick multi-robot demos |
| **AirSim / Project AirSim** | High (Unreal) | No | Low | Limited | High | Vision-based, photorealistic |
| **NVIDIA Isaac Sim** | High (GPU, photoreal) | No (custom) | High with GPU | Yes | High | Large-scale RL, synthetic data |
| **RotorS** (ETH) | Medium (Gazebo classic) | No (custom) | 10s | Legacy | Medium | Classic swarm-formation research |
| **Flightmare** | Medium | No | High (RL) | No | Medium | RL with rendering |
| **CoppeliaSim** | Medium | No | 10s | Yes | Low | General robotics teaching |

**Conclusion for WTA-LAB:** stay on PX4 + Gazebo + QGC. It is the only column that combines a *real* flight stack, *real* failsafe semantics, and a ground station you can show on video. If you later need 50+ agents, move the flocking experiments to gym-pybullet-drones and keep the PX4 stack for the blackout demo.

---

## 10. Why the choice is defensible in a portfolio

1. **Real stack, not a toy:** PX4's EKF2, failsafes, and MAVLink behave much like the real aircraft you would fly.
2. **Operator realism:** QGC is the actual GCS used in industry; screenshots and video are immediately legible to reviewers.
3. **Fault injection is honest:** you can drop UDP traffic, disable GNSS fusion, and kill the camera bridge — and show the system's response.
4. **Clear upgrade path:** the same autonomy node can later run on real hardware; the sim-only parts are the world and sensor models.
5. **Measurable claims:** success rate, return error, time-to-home, drift — not just "it flew".

---

## 11. Scope discipline (what to leave out of v1)

- No true decentralized mesh networking (simulate link loss at the host/port level).
- No machine learning (unless as a stretch comparison).
- No custom airframe; use `gz_x500` and its sensor variants.
- No real RF hardware; if added later, treat it as a separate phase.
- No claim of GNSS-denied accuracy beyond what your drift measurements support.

---

## 12. Reading list

**Swarm theory**
- Reynolds, C. W. (1987). *Flocks, herds and schools: A distributed behavioral model.* SIGGRAPH.
- Olfati-Saber, R. (2006). *Flocking for multi-agent dynamic systems: Algorithms and theory.* IEEE Trans. Automatic Control.
- Ren, W., Beard, R. W., & Atkins, E. M. (2007). *Information consensus in multivehicle cooperative control.* IEEE Control Systems Magazine.
- Brambilla, M., Ferrante, E., Birattari, M., & Dorigo, M. (2013). *Swarm robotics: a review from the swarm engineering perspective.* Swarm Intelligence.
- Choi, H.-L., Brunet, L., & How, J. P. (2009). *Consensus-based decentralized auctions for robust task allocation.* IEEE Trans. Robotics (CBBA).
- Mahony, R., Kumar, V., & Corke, P. (2012). *Multirotor aerial vehicles: Modeling, estimation, and control.* IEEE Robotics & Automation Magazine.

**Documentation**
- PX4 multi-vehicle Gazebo: https://docs.px4.io/main/en/sim_gazebo_gz/multi_vehicle_simulation.html
- PX4 safety/failsafes: https://docs.px4.io/main/en/config/safety.html
- Gazebo: https://gazebosim.org/docs
- MAVLink: https://mavlink.io/en/
- QGroundControl: https://docs.qgroundcontrol.com/
- ROS 2: https://docs.ros.org/
- Crazyswarm2: https://github.com/IMRCLab/crazyswarm2
- gym-pybullet-drones: https://github.com/utiasDSL/gym-pybullet-drones
- RotorS: https://github.com/ethz-asl/rotors_simulator
