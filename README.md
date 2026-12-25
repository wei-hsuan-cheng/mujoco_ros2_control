# mujoco_ros2_control

[![License](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)

## Overview

This repository contains a ROS2 control package for Mujoco simulation, offering the `MujocoSystem` plugin to integrate `ros2_control` with Mujoco. Additionally, it includes a node responsible for initializing the plugin, Mujoco rendering, and the simulation.

## Installation Guide

Follow these steps to install and run the project locally.

### Prerequisites

Make sure you have [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation.html) installed. This branch targets ros2_control 4.x; ROS 2 Humble is on the `humble` branch.

### Package Install

```bash
git clone https://github.com/wei-hsuan-cheng/mujoco_ros2_control.git

cd <workspace_dir>
source /opt/ros/${ROS_DISTRO}/setup.bash
NUM_JOBS=2 && \
  export CMAKE_BUILD_PARALLEL_LEVEL=${NUM_JOBS} && \
  export MAKEFLAGS=-j${NUM_JOBS} && \
  export NINJAFLAGS=-j${NUM_JOBS} && \
  colcon build --symlink-install \
    --packages-up-to mujoco_ros2_control mujoco_ros2_control_demos \
    --executor sequential --parallel-workers ${NUM_JOBS} \
    --cmake-force-configure \
    --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release && \
    . install/setup.bash
```

(Optional) To pin a different prebuilt version pass `-DMUJOCO_VERSION=3.x.x` in `--cmake-args` (**3.11.0 or newer**; `mjv_moveCamera` changed signature in 3.11.0).

Run demos:

```bash
# diff_drive demo launch
ros2 launch mujoco_ros2_control_demos diff_drive.launch.py
# Open another terminal and run
ros2 run mujoco_ros2_control_demos example_diff_drive
```

### Troubleshooting

- **DO NOT** use `mujoco_vendor`. It will conflit with the way we configure the environment. Run this to make sure the mujoco env is correct
  ```bash
  # Terminal command
  ldd install/mujoco_ros2_control/lib/mujoco_ros2_control/mujoco_ros2_control | grep mujoco
  # It should returns this (e.g., for mujoco-3.13.0)
  libmujoco.so.3.13.0 => <your_mujoco_path>/mujoco-3.13.0/lib/libmujoco.so.3.13.0 (0x0000709b0f376000)
  ```

## Usage

See the [documentation](doc/index.rst) for usage.


### Floating-Base Feedback Frames

Body-state hardware interfaces and ground-truth odometry report pose at the regular link origin, with twist expressed in that link's local axes.
Both paths use `mj_objectVelocity(..., mjOBJ_XBODY, ..., 1)` to match the published `xpos/xquat` pose.
MuJoCo's `mjOBJ_BODY` instead uses the center of mass and principal-inertia axes for local velocity output, which can differ substantially from the robot link frame.
Using BODY twist with link pose can therefore corrupt angular feedback even when the rendered model and positions look correct.
See the [MuJoCo source](https://github.com/google-deepmind/mujoco/blob/3.3.2/src/engine/engine_support.c#L1166) and the regression test in `mujoco_ros2_control/tests/test_body_twist_frames.py`.
With Python MuJoCo and NumPy installed, run `python3 -m unittest discover -s mujoco_ros2_control/tests -v` from this repository.


### Position PID Between Controller Ticks

The position PID (`position_pid` command interface) runs every physics step, the controllers once per controller
period, so with a physics step shorter than the period (e.g. 0.2 ms physics, 1 kHz controllers) the PID sees several
steps per command.

- **Reported effort**: the joint `effort` state is the mean of the generalized force applied over the physics steps
  since the previous read, i.e. the torque the plant integrated over the period. The force of the last step alone
  aliases: a stepped setpoint gives the PID's derivative a kick at each tick and -kd*qvel on the steps between.
- **Setpoint interpolation** (hardware parameter `position_command_interpolation`, default `false`): when `true`, the
  setpoint ramps linearly from the previous tick's command to the latest one across the period, as a drive interpolates
  CSP setpoints, at the cost of one controller period of setpoint latency. Without it the per-tick derivative kick makes
  a light joint dither within the period, which also cancels its dry friction (`frictionloss`): the plant then does
  not show the friction it is given, which matters for anything that identifies or compensates it.

```xml
<hardware>
  <plugin>mujoco_ros2_control/MujocoSystem</plugin>
  <param name="position_command_interpolation">true</param>
</hardware>
```


### Plant Modeling Errors

For controller robustness studies, the node can perturb the simulated robot without any extra model files: it loads the
nominal MJCF, then applies a YAML `model_error` map to the compiled model in memory and recomputes the derived
constants (`mj_setConst`) before the simulation starts.
The controller keeps its own nominal model, so the difference is a modeling error.

| Node parameter | Meaning |
| --- | --- |
| `model_error_file` | YAML with a `model_error` map; empty: the nominal plant |
| `model_error_seed` | Seed for the random draws; overrides the file's `seed` when >= 0 |
| `model_error_report` | Optional JSON path for every realized value (per body, joint and geom, before and after) |

The map can perturb body mass, CoM and principal inertia (`inertia`), joint Coulomb friction, damping and armature
(`joint_friction`), the sliding friction of every geom (`contact_friction`), replace the floor's friction by a grid of
patches with their own friction (`ground_regions`, added through MuJoCo's `mjSpec` while loading) and delay what the
hardware plugin reports and applies (`delay: {sensing, actuation}`, in seconds; the joint servo keeps the live state).
Each value is a fixed relative change, `{uniform: [lo, hi]}` drawn per element from the seed, or `{value: v}`; the
format is documented in `include/mujoco_ros2_control/model_error.hpp`.
With `onset: request` (and `ramp: <seconds>`) in the map, the simulation starts on the nominal plant and the
`~/apply_model_error` service (`std_srvs/Trigger`) switches the error on, blended in over the ramp between physics
steps (masses, CoM, inertias, frictions and delays; the derived constants are recomputed each step of the blend), so a
start-up phase can run on the nominal plant.


### Lidar Returns in the Viewer

A lidar sensor (`mujoco_ros2_control_demos/urdf/test_lidar.xacro.urdf`) also draws its latest frame in the MuJoCo window as small spheres, as robot learning papers show a scan in Isaac or MuJoCo: only what its `viewer_*` params select (crop boxes in a body's heading frame, one return per voxel, a cap), so the picture shows what a controller uses without hiding the scene.
The published cloud is unaffected, and a headless simulation does no viewer work.
The demo's Mid-360 (`ros2 launch mujoco_ros2_control_demos lidar_example.launch.py`) is the real one: Livox's CAD housing (`mujoco_ros2_control_demos/meshes/mid360`) firing Livox's own scan pattern (`mujoco_ros2_control/lidar_patterns`).

| Key | Action |
| --- | --- |
| `L` | show or hide the returns |
| `Shift+L` | color them by world height (turbo, the frame's 2-98 % span), the ray's elevation in the sensor (which part of the scan), its firing time in the frame, or its laser line |
| `T` | camera follows the robot (`viewer_camera.mode`) |
| `C` | next fixed camera |
| `F` | body frames |
| `Backspace` | reset the simulation |

The node parameters `viewer_overlay.lidar_points` (default true) and `viewer_overlay.lidar_color` (`height`, `elevation`, `time` or `line`) set what the window starts with.


## Docker

A basic containerized workflow is provided to test this package in isolation.
For more information refer to the [docker documentation](docker/RUNNING_IN_DOCKER.md).

## Future Work

Here are several potential areas for future improvement:

1. **Sensors:** Implement IMU sensors, and range sensors.

2. **Loading Model From URDF:** Implement direct loading of models from URDF, eliminating the need to convert URDF files to XML.

Feel free to suggest ideas for new features or improvements.
