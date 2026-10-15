# Drone Simulation Pipeline

A full drone simulation stack on Ubuntu: **ROS 2 (Jazzy) + PX4 + Micro XRCE-DDS Agent + Gazebo**.

```
┌────────────┐   XRCE-DDS   ┌─────────┐   MAVLink   ┌────────────┐
│   PX4      │◄────────────►│  Agent  │◄───────────►│  Gazebo    │
│ (autopilot)│              │ (bridge)│             │ (physics)  │
└─────┬──────┘              └─────────┘             └────────────┘
      │ uXRCE-DDS
      ▼
┌────────────┐
│  ROS 2     │  ← your Python nodes live here
│  (Jazzy)   │
└────────────┘
```

## What works
- Simulated drone takes off and lands
- A Python node reads the drone's live position over ROS 2
- Fly the drone with custom commands: `x 1`, `y 5`, `z -2`
- **Two PX4 drones in one Gazebo world**, with a leader–follower swarm
- **ArduPilot SITL** option, with QGroundControl

## Where to look
| Question | Doc |
|----------|-----|
| What are all the programs? | [docs/CODEMAP.md](docs/CODEMAP.md) |
| How does it all connect? (diagrams) | [docs/DIAGRAMS.md](docs/DIAGRAMS.md) |
| How do I run / extend the sim? | [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) |
| Ports, DDS namespaces, gotchas? | [docs/TOPOLOGY.md](docs/TOPOLOGY.md) |

## Repository layout
```
drone-sim/
├── sim.sh                  # one-command launcher (start here)
├── setup.sh                # one-time environment bootstrap
├── docs/
│   ├── CODEMAP.md          # what every program does
│   ├── DIAGRAMS.md         # how everything connects (visual)
│   ├── ARCHITECTURE.md     # how to run + how to add features
│   └── TOPOLOGY.md         # ports / DDS / process map
├── docker/
│   ├── run.sh              # build + enter the container
│   ├── start_sim.sh        # one drone + interactive CLI
│   └── start_sim_multi.sh  # two drones (+ --swarm)
├── ardupilot/
│   └── run_ardu.sh         # native ArduPilot SITL + QGC
└── ros2_ws/src/
    ├── drone_control_interfaces/   # stable API: services + DroneState msg
    └── drone_control/              # custom nodes + the autopilot seam
        ├── swarm_coordinator.py    # leader-follower swarm
        ├── command_node.py         # interactive CLI
        ├── drone_server.py         # per-drone service façade
        ├── drone_interface.py      # abstract backend contract
        └── px4_interface.py        # the only PX4-specific file
```

## Prerequisites (Ubuntu 24.04)
- ROS 2 Jazzy
- PX4-Autopilot (source, with Gazebo Harmonic tools)
- Micro XRCE-DDS Agent
- Gazebo (Harmonic)

> The heavy third-party components (PX4, ROS 2, Gazebo, XRCE agent) are **not**
> stored in this repo. `setup.sh` installs/pins them so everyone gets the same
> environment.

## Quick start

Everything runs through **`sim.sh`**, which handles the container + Gazebo GUI
wiring for you. Run it from this machine's terminal (not inside Docker).

```bash
# One-time: allow the container to draw the Gazebo GUI
xhost +local:docker

# --- Single drone + interactive CLI -----------------------------------------
./sim.sh single
# then type:  takeoff / x 1 / y 5 / z -2 / land     (Ctrl-C to stop)

# --- Two-drone swarm (leader-follower) --------------------------------------
./sim.sh swarm      # terminal 1: boots 2 drones + coordinator + Gazebo
./sim.sh trigger    # terminal 2: starts the mission

# --- ArduPilot + QGroundControl (native, no Docker) ------------------------
./sim.sh ardupilot

# --- Housekeeping -----------------------------------------------------------
./sim.sh down       # tear down running sim containers
./sim.sh logs       # tail the sim's full debug log
./sim.sh shell      # open a shell inside the running container
```

> First run of a Docker mode builds the `drone-sim:jazzy` image (slow, one-time).
> PX4 is expected at `~/PX4-Autopilot`. No GPU here, so Gazebo uses **software
> rendering** — works, just not silky-smooth.

### B. Collaborate with the team (via GitHub)
Your custom code lives in `ros2_ws/` and is shared through GitHub. CI builds the
ROS 2 package on every push (on Ubuntu 24.04), so the whole team gets automatic
pass/fail without needing a working local sim. See [CONTRIBUTING.md](CONTRIBUTING.md).

```bash
git checkout main && git pull      # start of session
git checkout -b feature/my-task    # work on a branch
git add -A && git commit -m "..."  # save
git push -u origin feature/my-task # open a PR on GitHub
```

### C. Add a new feature
The architecture keeps high-level flight logic separate from the specific
autopilot, so most features slot into one place. Step-by-step recipes for the
four common cases — new flight command, new autopilot backend, new swarm
behaviour, more drones — are in [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md).

Short version: high-level nodes (`swarm_coordinator`, `command_node`) talk to
drones only through the ROS 2 services in `drone_control_interfaces`, and only
`px4_interface.py` knows about PX4. Keep it that way and features stay portable.

### D. Heavy components (not in this repo)
The `setup.sh` bootstrap script documents/pins the third-party stack (PX4, ROS 2,
Gazebo, XRCE-DDS agent) so every machine ends up identical. If you upgrade any of
them, update `setup.sh` and note it in [CONTRIBUTING.md](CONTRIBUTING.md).

## Notes
- This repo tracks **only your custom code** — the sim runtime lives in Docker
  (`docker/`) and PX4 lives outside the repo (`~/PX4-Autopilot`).
- Keep large binary assets (Gazebo models, maps) under **Git LFS**.
- Document any version bumps to PX4 / ROS 2 / Gazebo so all machines stay in sync.
