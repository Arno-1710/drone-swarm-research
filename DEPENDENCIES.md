# External Dependencies

This repository tracks **only uncompiled source code, configurations, worlds, scripts, and documentation**. Heavy third-party stacks, cloned dependency repositories, build artifacts (`ros2_ws/build/`, `ros2_ws/install/`, `ros2_ws/log/`), Python virtual environments (`.venv/`), and trained model checkpoints (`results/checkpoints/*.pt`) are excluded.

## 1. System & Container Stack

Defined in [`docker/Dockerfile`](docker/Dockerfile), [`docker/docker-compose.yml`](docker/docker-compose.yml), and [`setup.sh`](setup.sh):

- **Base OS / ROS**: Ubuntu 24.04 (`osrf/ros:jazzy-desktop`)
- **ROS 2 Jazzy**:
  - `ros-jazzy-desktop`
  - `ros-jazzy-ros-gz`
  - `ros-jazzy-ros-gz-bridge`
  - `ros-jazzy-geometry-msgs`
  - `ros-jazzy-nav-msgs`
  - `ros-jazzy-rosidl-default-generators`
  - `ros-jazzy-rosidl-default-runtime`
- **Gazebo Harmonic**: `gz-harmonic` (from `packages.osrfoundation.org`)
- **Container Runtime**: Docker & Docker Compose
- **Build & System Tools**: `python3-colcon-common-extensions`, `build-essential`, `cmake`, `ninja-build`, `git`, `wget`, `lsb-release`, `ca-certificates`, `libasio-dev`, `libtinyxml2-dev`

## 2. External Repositories & Binaries

| Dependency | Source | Notes / Version |
|---|---|---|
| **PX4-Autopilot** | `https://github.com/PX4/PX4-Autopilot.git` | Expected at `~/PX4-Autopilot` (tested at `49b856b5`) |
| **px4_msgs** | `https://github.com/PX4/px4_msgs.git` | Cloned into `ros2_ws/src/px4_msgs/` (tested at `8fb8277`) |
| **Micro XRCE-DDS Agent** | `https://github.com/eProsima/Micro-XRCE-DDS-Agent.git` | Pinned to `v2.4.3` in [`docker/Dockerfile`](docker/Dockerfile) |
| **ArduPilot** *(optional)* | `https://github.com/ArduPilot/ardupilot.git` | Native SITL at `~/ardupilot` (tested at `e8de77a805`) |
| **QGroundControl** *(optional)* | `https://qgroundcontrol.com/` | Ground control station for ArduPilot/PX4 |

## 3. ROS 2 Package Dependencies

Declared in `ros2_ws/src/*/package.xml`:

- **Runtime / Build**: `rclpy`, `std_msgs`, `geometry_msgs`, `nav_msgs`, `px4_msgs`, `ament_cmake`, `rosidl_default_generators`, `rosidl_default_runtime`
- **Test**: `ament_copyright`, `ament_flake8`, `ament_pep257`, `python3-pytest`

## 4. Python Dependencies

### MARL Environment & Training ([`pyproject.toml`](pyproject.toml))

- **Python**: `>=3.10`
- **Core**:
  - `numpy>=1.24`
- **RL (`[rl]`)**:
  - `gymnasium>=0.29`
  - `pettingzoo>=1.24`
  - `torch>=2.3`
  - `matplotlib>=3.8`
- **Dev (`[dev]`)**:
  - `pytest>=7.0`

### PX4 SITL Build ([`docker/px4-requirements.txt`](docker/px4-requirements.txt))

`argcomplete`, `cerberus`, `coverage`, `empy>=3.3,<4`, `future`, `jinja2>=2.8`, `jsonschema`, `kconfiglib`, `lark`, `lxml`, `matplotlib>=3.0`, `numpy>=1.13`, `nunavut>=1.1.0`, `packaging`, `pandas>=0.21`, `pkgconfig`, `psutil`, `pycryptodome`, `pygments`, `pymavlink>=2.4.42`, `pynacl`, `pyros-genmsg`, `pyserial`, `pyulog>=0.5.0`, `pyyaml`, `requests`, `setuptools>=39.2.0,<=81.0.0`, `six>=1.12.0`, `sympy>=1.10.1`, `toml>=0.9`, `wheel>=0.31.1`

### ArduPilot SITL Virtualenv ([`ardupilot/run_ardu.sh`](ardupilot/run_ardu.sh))

`pymavlink`, `mavproxy`, `pexpect`

## 5. Web Visualizer ([`visualizer.html`](visualizer.html))

- Tailwind CSS CDN (`https://www.gstatic.com/antigravity/web/dev/tailwindcss.min.js`)
