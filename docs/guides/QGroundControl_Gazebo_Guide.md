# Complete Guide: QGroundControl with Gazebo Simulation
> **Topics Covered:** Ecosystem Architecture, Interface Walkthrough, Simulation Upgrades, Adding Items/Obstacles, and Adding/Switching Drones.

---

## 1. The Big Picture: How the System Works

QGroundControl and Gazebo **do not talk directly to each other**. Instead, they form a three-tier system connected via an Autopilot:

```
┌─────────────────┐       SDF / Actuators & Sensors       ┌──────────────────────┐
│  Gazebo Sim     │ ◄───────────────────────────────────► │  Autopilot (SITL)    │
│  (Harmonic)     │  Sensors (IMU/GPS/Cam) → Motors in 3D │  (PX4 or ArduPilot)  │
└─────────────────┘                                       └──────────┬───────────┘
                                                                     │ MAVLink (UDP 14550)
                                                                     ▼
                                                          ┌──────────────────────┐
                                                          │    QGroundControl    │
                                                          │   (Ground Station)   │
                                                          └──────────────────────┘
```

1. **Gazebo (Harmonic)**:
   - The 3D physics sandbox.
   - Calculates gravity, collisions, wind, aerodynamics, and virtual motors.
   - Generates simulated sensor streams (IMU accelerations, gyros, GPS, camera).

2. **Autopilot SITL (PX4 or ArduPilot)**:
   - The virtual flight computer / brain.
   - Runs flight control algorithms (EKF state estimation, PID attitude loops).
   - Reads Gazebo's simulated sensor data and sends motor commands back to Gazebo.
   - Streams telemetry and receives flight commands via MAVLink.

3. **QGroundControl (QGC)**:
   - The operator interface (Ground Control Station).
   - Only talks to the Autopilot over MAVLink (standard UDP port `14550`).
   - When you click "Takeoff" in QGC, QGC sends a MAVLink packet to the Autopilot &rarr; Autopilot commands motor thrust in Gazebo &rarr; Gazebo moves the model &rarr; Autopilot reports rising altitude back to QGC.

---

## 2. Step-by-Step: How to Launch and Connect QGC with Gazebo

### Step 1: Launch QGroundControl
Open a terminal or use your desktop shortcut:
```bash
/home/os/applications/QGroundControl.AppImage
```
*(By default, QGroundControl automatically opens a UDP listener on port `14550`.)*

### Step 2: Start the Gazebo Simulation
Open a second terminal and navigate to your simulation workspace:
```bash
cd /home/os/drone-sim

# To run PX4 Autopilot + Gazebo:
./sim.sh single

# OR to run ArduPilot SITL:
./sim.sh ardupilot
```

### Step 3: Verification
Within a few seconds after Gazebo opens:
- QGroundControl will audibly announce: **"Connected to vehicle 1"**.
- The drone icon will appear at its home GPS coordinates on the map.
- The top header will turn green and display flight modes (e.g., "Ready", "Hold").

---

## 3. Demystifying the QGroundControl (QGC) Interface

```
┌──────────────────────────────────────────────────────────────────────────────────┐
│ [✈️ Fly] [🗺️ Plan] [⚙️ Setup]  |  DISARMED  |  HOLD  |  GPS: 3D Lock  |  100% 🔋 │
├────────────────────────────────────────────────────────┬─────────────────────────┤
│                                                        │                         │
│   [Action Panel]                                       │    [Primary View]       │
│   - Arm / Disarm                                       │    Map / Satellite      │
│   - Takeoff                                            │    (or Video Stream)    │
│   - Land                                               │    Drone Icon 🚁       │
│   - Return (RTL)                                       │    Flight Path          │
│   - Hold (Pause)                                       │                         │
│                                                        │                         │
├──────────────────────────┬─────────────────────────────┴─────────────────────────┤
│ [HUD: Pitch/Roll/Alt]    │ [Mini PIP Window: click to swap Map ↔ Camera Feed]    │
└──────────────────────────┴───────────────────────────────────────────────────────┘
```

### A. Top Header Bar (Status & Views)
- **Mode Switcher (Top Left Icons)**:
  - ✈️ **Fly View**: Live cockpit for flying, tracking, and executing commands.
  - 🗺️ **Plan View**: Mission planning for creating autonomous GPS waypoints.
  - ⚙️ **Vehicle Setup (Gear icon)**: Calibration, parameters, and safety settings.
  - ☰ **Application Settings (Q logo)**: Video streams, telemetry units, map tiles.
- **Vehicle Status Badges**:
  - **Arming State**: `DISARMED` (safe, motors stopped) or `ARMED` (live motors).
  - **Flight Mode**: Current mode (`Manual`, `Position`, `Hold`, `Mission`, `Offboard`).
  - **GPS Quality**: Satellite lock quality (e.g., `3D Lock`, `RTK`, or `No GPS`).
  - **Battery**: Simulated battery voltage and percentage remaining.
  - **Signal Strength**: Telemetry connection quality (heartbeat packets).

### B. Fly View: HUD & Guided Action Bar
- **Map View (Center)**: Shows live satellite/street map, drone heading arrow, and breadcrumb path. Marker **H** is Home.
- **Instrument Panel / HUD (Bottom Left)**: Artificial Horizon (pitch and roll), Altitude (MSL/AGL), speed, and heading.
- **Picture-in-Picture (PIP) Window**: Bottom-left corner. Click to swap camera feed and map.
- **Guided Actions (Slide-to-Confirm)**:
  - **Takeoff**: Click "Takeoff" &rarr; drag bottom slider &rarr; drone climbs to ~2.5m and holds.
  - **Go-To Location (Fly Here)**: Click anywhere on the map &rarr; select "Go to location" &rarr; slide confirmation &rarr; drone flies there autonomously.
  - **Hold / Pause**: Instantly halts current movement and hovers in place.
  - **RTL (Return to Launch)**: Climbs to safe RTL altitude, returns to Home, and lands.
  - **Land**: Descends straight down from current location.

### C. Plan View: Creating & Running Autonomous Missions
1. Click the **Plan** icon (🗺️).
2. Click **Takeoff** on the left mission panel.
3. Click on the map to place consecutive waypoints (WP 1, WP 2, WP 3...).
4. Configure altitude, flight speed, and dwell time in the right panel.
5. Click **Return to Launch** as the final waypoint.
6. Click **Upload** (top right) to flash the mission to the drone.
7. Switch back to **Fly View** (✈️), switch mode to **Mission**, and slide **"Start Mission"**.

---

## 4. How to Upgrade the Simulation

### A. Changing Worlds and Environments
PX4 Gazebo Harmonic worlds live in:
`/home/os/PX4-Autopilot/Tools/simulation/gz/worlds/`

Available worlds:
- `default.sdf`: Open flat asphalt runway.
- `baylands.sdf`: Coastal bay, rolling hills, water, vegetation.
- `forest.sdf`: Dense forest terrain for obstacle navigation.
- `walls.sdf`: Maze-like walled corridors for indoor/obstacle testing.
- `windy.sdf`: Dynamic wind gusts for stability and disturbance testing.
- `lawn.sdf`: Open grass field with trees.

To launch a specific world:
```bash
export PX4_GZ_WORLD=baylands
cd /home/os/PX4-Autopilot && make px4_sitl gz_x500
```
Or set it inside `/home/os/drone-sim/docker/start_sim.sh`.

### B. Upgrading Graphics & Render Engines
If your machine has a dedicated NVIDIA or AMD GPU, switch from software rendering (`ogre`) to modern physically-based rendering (`ogre2`):
```bash
export PX4_GZ_SIM_RENDER_ENGINE=ogre2
```

### C. Sensor Upgrades & ROS 2 Integration
Gazebo Harmonic streams cameras, depth sensors, and LiDAR directly to ROS 2 Jazzy using `ros_gz_bridge`:

Bridge camera images:
```bash
ros2 run ros_gz_bridge parameter_bridge /camera@sensor_msgs/msg/Image@gz.msgs.Image
```

Bridge LiDAR scans:
```bash
ros2 run ros_gz_bridge parameter_bridge /scan@sensor_msgs/msg/LaserScan@gz.msgs.LaserScan
```

---

## 5. How to Add Items & Obstacles into Gazebo

### Method A: Interactive GUI Spawning (Gazebo Fuel)
1. Launch Gazebo with your sim.
2. Open the **Resource Spawner** panel in the top-right / left menu.
3. Search Fuel Online Assets (e.g. `Construction cone`, `Dumpster`, `Oak tree`, `House`).
4. Drag and drop the asset into the 3D scene.
5. Use Translate (`T`) and Rotate (`R`) tools to position the object.

### Method B: Permanent Objects in SDF World Files
Edit `/home/os/PX4-Autopilot/Tools/simulation/gz/worlds/default.sdf` and add inside `<world name="default">`:

```xml
<!-- Example: Static Obstacle Box -->
<model name="red_obstacle_box">
  <static>true</static>
  <pose>5.0 2.0 0.5 0 0 0</pose>
  <link name="link">
    <collision name="collision">
      <geometry><box><size>1.0 1.0 1.0</size></box></geometry>
    </collision>
    <visual name="visual">
      <geometry><box><size>1.0 1.0 1.0</size></box></geometry>
      <material>
        <ambient>0.9 0.1 0.1 1</ambient>
        <diffuse>0.9 0.1 0.1 1</diffuse>
      </material>
    </visual>
  </link>
</model>

<!-- Example: Fuel Asset -->
<include>
  <uri>https://fuel.gazebosim.org/1.0/OpenRobotics/models/Oak tree</uri>
  <name>oak_tree_1</name>
  <pose>10.0 4.0 0 0 0 0</pose>
</include>
```

---

## 6. How to Switch or Add New Drones

All built-in PX4 Gazebo models live in:
`/home/os/PX4-Autopilot/Tools/simulation/gz/models/`

### A. Switching Built-in Airframe Models
| Target Command | Vehicle Type & Sensors |
|---|---|
| `make px4_sitl gz_x500` | Standard quadcopter (default) |
| `make px4_sitl gz_x500_depth` | Quadcopter with Intel RealSense D435 depth cam |
| `make px4_sitl gz_x500_lidar_2d` | Quadcopter with 360° planar 2D LiDAR |
| `make px4_sitl gz_x500_gimbal` | Quadcopter with controllable 3-axis camera |
| `make px4_sitl gz_standard_vtol` | Hybrid VTOL (vertical takeoff + plane cruise) |
| `make px4_sitl gz_rc_cessna` | Standard fixed-wing airplane |
| `make px4_sitl gz_r1_rover` | 4-wheeled ground rover |

### B. Creating a Custom Drone
1. **Model Directory**: Create `PX4-Autopilot/Tools/simulation/gz/models/<my_drone>/`:
   - `model.config`: Metadata.
   - `model.sdf`: Links, meshes, inertias, joints, motor plugins (`gz-sim-multicopter-motor-model-system`), and sensor plugins.
2. **Airframe Configuration**: Create startup script in:
   `PX4-Autopilot/ROMFS/px4fmu_common/init.d-posix/airframes/<ID>_gz_<my_drone>`
   Define `VEHICLE_TYPE`, mixer geometry, and PID tuning parameters.
3. **Run**: `make px4_sitl gz_<my_drone>`.

### C. Running Multi-Drone Swarms
Your workspace has multi-drone support preconfigured:
```bash
cd /home/os/drone-sim
./sim.sh swarm      # Spawns leader and follower drones in Gazebo
./sim.sh trigger    # Triggers autonomous swarm mission
```
In QGroundControl, a **Vehicle Selector** appears in the top toolbar to switch telemetry and control between Vehicle 1 and Vehicle 2.

---

## 7. Troubleshooting & Common Issues

1. **"Preflight Fail: No connection to GCS"**:
   - In QGC Vehicle Setup &rarr; Parameters, verify `NAV_DLL_ACT` is set to `0` (disabled) if you wish to fly autonomously without requiring an active RC/GCS heartbeat.
2. **QGroundControl not connecting**:
   - Check if port 14550 is in use: `ss -ulnp | grep 14550`.
   - Tear down orphaned simulations: `./sim.sh down` then restart `./sim.sh single`.
3. **Gazebo GUI crashes or displays black window**:
   - Force software rendering:
     ```bash
     export PX4_GZ_SIM_RENDER_ENGINE=ogre
     export LIBGL_ALWAYS_SOFTWARE=1
     ```
