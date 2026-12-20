# Portable Project Context

> Read this first on any machine or with any assistant. This file travels with the project; assistant memory does not.

## Person

- **Somnang** — Telecom Networking & Engineering student.
- Building **WTA-LAB** as a portfolio project (swarm-drone simulation and resilient navigation).
- Comfortable with networking concepts; wants detailed, step-by-step technical guides with diagrams and copy-paste commands.

## Project: WTA-LAB

**Goal:** 2–5 simulated drones — one leader plus followers — that keep formation, and whose leader returns home along a remembered path after losing GPS, C2 radio, and video.

**Stack:** PX4 SITL · Gazebo Harmonic · QGroundControl · optional ROS 2 Jazzy / MAVSDK.

**Simulation environment:** Ubuntu host, existing workspace `/home/os/drone-sim` with `sim.sh single|swarm|trigger`, QGC at `/home/os/applications/QGroundControl.AppImage`, PX4 at `/home/os/PX4-Autopilot`.

**Key design constraint:** PX4 Return mode requires a position estimate. Real GNSS denial means the path-memory autonomy layer must take over before EKF2 dead-reckoning expires. Do not claim more accuracy than measured drift supports.

**Working docs:**
- `WTA-LAB/README.md` — project overview, milestones, definition of done
- `WTA-LAB/research/Swarm_Drones_Research.md` — literature and platform survey
- `WTA-LAB/guides/Swarm_Simulation_Management.md` — fleet launch, formation, failure injection, metrics
- `WTA-LAB/guides/Ubuntu_Migration_Guide.md` — moving between Windows and Ubuntu

## Conventions

- Markdown, detailed, with ASCII architecture diagrams and tables.
- Commands must be copy-pasteable; mark version-specific values with "verify".
- Portability: LF line endings, relative paths, forward slashes, `$HOME` instead of hardcoded home paths.
- Simulation-only fault injection. Never suggest GNSS/RF denial on real aircraft or spectrum without authorization.

## Current status (2026-11-16)

Research docs and simulation-management guide written. Next: implement `sim.sh` fleet wrapper, breadcrumb recorder, reverse-replay return logic, and a 10-run blackout experiment.
