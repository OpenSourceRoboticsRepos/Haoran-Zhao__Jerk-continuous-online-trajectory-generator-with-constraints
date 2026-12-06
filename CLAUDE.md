# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Overview

Code for "Jerk-continuous Online Trajectory Generation for Robot Manipulator with Arbitrary Initial State and Kinematic Constraints" (IROS 2022). The method is an online trajectory generator (OTG) with a **sinusoidal jerk profile**: given initial acceleration/velocity/position (arbitrary, e.g. the robot is already moving) and a goal position, it computes closed-form time factors for a multi-segment, jerk-continuous trajectory under jerk/acceleration/velocity limits, synchronised across DoF. Derived in Mathematica (`Mathematica/*.nb`), implemented in C++ and demonstrated on a simulated UR3 (ROS 1 Melodic, Gazebo 9, MoveIt, a modified `moveit_servo`).

## Layout

```
Mathematica/                        derivation notebooks (not needed to build)
ROS/robot_controller/src/OTG/       THE METHOD: TrigonometricOTG.{h,cpp} (time factors, case types I-VIII, brake case,
                                    trajGenerator / trajGeneratorS / minimumTime), profileSegments.{h,cpp} (8 analytic segments)
ROS/robot_controller/               ROS node `robot_controller`: keyboard -> moves Gazebo 'targetCylinder';
                                    _path_computation_thread_func runs OTG (Utilities::OTGCalculationS) at 33 Hz on EE position
                                    and RPY, publishes TwistStamped to /servo_server/delta_twist_cmds. Also links Ruckig (only in
                                    commented-out alternatives) and ignition-transport4/msgs1 (GazeboMarker).
ROS/moveit_servo/                   vendored/modified MoveIt Servo (servo_server), config ur_simulated_config.yaml
ROS/rosparam_shortcuts/             vendored dependency of moveit_servo
ROS/description/ur_description, ROS/robot_moveit_config/ur3_moveit_config, ROS/simulation/ur3_gazebo   UR3 model/config/world
ROS/gazebo_pose_publisher/          small helper node
ROS/script/*.sh                     upstream start/kill scripts (interactive, GUI)
```

OTG API: `TrigonometricOTG(num_dof, J, A, V, a0, v0, p0, pG, alpha, dt)`; `trajGenerator()` returns `[dof][k] = {t, jerk, acc, vel, pos}` sampled every `dt` up to `minT_` (common duration); `minimumTime()` + `trajGeneratorS()` gives the sample at `idx_*dt` (what the controller uses online). `alpha` is the time-factor ratio of the sinusoidal part (0.01 / 1e-5 in the controller).

## Build (native, upstream)

Ubuntu 18.04 + ROS Melodic, MoveIt, ros-control/controllers, Eigen3, OpenCV, Ruckig installed system-wide, then `catkin build` in a workspace with this repo under `src/`. Note `ur3_gazebo.launch` hardcodes `gui:=true` and the controller is keyboard driven (`Main.cpp`, `automated_input=false`).

## Docker (replication)

- `Dockerfile` (root): `osrf/ros:melodic-desktop-full-bionic`, refreshes the expired ROS apt key, installs MoveIt/ros-controllers/ignition, builds Ruckig v0.6.3 from source (CMake 3.10: no `-S/-B`), `catkin build` of all packages in `ROS/`, then compiles `docker/otg_demo.cpp` against the upstream OTG sources.
- `docker/run_demo.bash [all|otg|sim]` (default CMD):
  1. `otg`: `docker/otg_demo` - 5 representative + N random 3-DoF problems with arbitrary initial state; checks goal reached, |j|,|a|,|v| within limits, finite-difference consistency (continuity), reports duration vs Ruckig and compute time. Prints `[otg] RESULT`.
  2. `sim`: roscore on `$ROS_MASTER_URI` port, headless Gazebo (`docker/launch/ur3_gazebo_headless.launch`), MoveIt `custom.launch`, `robot_controller` with stdin from a FIFO, controller switch + servo server (as `start_servo.sh`), then `docker/sim_check.py` sends key presses through the FIFO and checks the UR3 tool0 reaches each target within 4 mm. Prints `[sim] RESULT`.
  Final line `[demo] RESULT: PASS|FAIL`. Logs in `/tmp/demo_logs` inside the container.

```bash
docker build -t osrr/haoran-zhao__jerk-continuous-online-trajectory-generator-with-constraints:demo .
docker run --rm --name osrr_jerkotg -e ROS_MASTER_URI=http://localhost:11353 osrr/haoran-zhao__jerk-continuous-online-trajectory-generator-with-constraints:demo
```

CPU only; no GPU needed.

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/haoran-zhao__jerk-continuous-online-trajectory-generator-with-constraints:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/haoran-zhao__jerk-continuous-online-trajectory-generator-with-constraints:demo osrr/haoran-zhao__jerk-continuous-online-trajectory-generator-with-constraints:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
