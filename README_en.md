# Lightweight Cobot

<p align="center">
  <a href="README.md">Русский</a> · <strong>English</strong>
</p>

**Lightweight Cobot (LWC)** is an open control system for the **KUKA LBR iiwa 7 R800** collaborative robot built on ROS 2. It combines physical robot control through FRI and `ros2_control`, a Gazebo digital twin, MoveIt 2 motion planning, RViz and Foxglove visualization, plus REST and MCP interfaces for external applications and AI agents.

<table>
  <tr>
    <th align="center">LBR iiwa 7 R800</th>
  </tr>
  <tr>
    <td align="center">
      <img src="https://raw.githubusercontent.com/lbr-stack/lbr_fri_ros2_stack/jazzy/lbr_fri_ros2_stack/doc/img/foxglove/iiwa7_r800.png" alt="LBR iiwa 7 R800" width="300">
    </td>
  </tr>
</table>

## Problems solved by the project

- Provides one software stack for both the physical robot and simulation without duplicating control code.
- Connects KUKA Sunrise Cabinet to ROS 2 through FRI and exposes standard `ros2_control` interfaces.
- Executes joint-space and Cartesian motions using MoveIt 2, OMPL, and Pilz.
- Simplifies installation, configuration, builds, and startup through the `cobot` CLI.
- Keeps the main robot, tool, and service parameters in one `cobot-setting.yaml` file.
- Provides monitoring and integration through RViz, Foxglove, HTTP/WebSocket APIs, and MCP.

## Features

| Component | Purpose |
|---|---|
| Physical robot | KUKA LBR iiwa 7 R800 control through FRI and `ServerFriRos2` |
| Digital twin | Robot, tool, and environment simulation in Gazebo |
| Motion planning | Joint-space and Cartesian trajectories through MoveIt 2 |
| Control | `ros2_control`, ROS 2 actions/services, REST API, and MCP |
| Monitoring | RViz, Foxglove, and system state through the web interface |
| Infrastructure | Native or Docker environment, a unified CLI, and centralized configuration |

## Compatibility

| Component | Supported version |
|---|---|
| Operating system | **Ubuntu 24.04 LTS** — verified for native installation |
| ROS 2 | Jazzy |
| Gazebo | Harmonic |
| CLI Python | 3.11 |
| KUKA Sunrise OS | 1.16 |
| KUKA FRI | 1.16 |

Docker is available as an alternative environment on a compatible Linux host. Full Windows and macOS support is not claimed. Sunrise Workbench is used separately to prepare and synchronize the KUKA controller project.

## Repositories and documentation

| Resource | Link |
|---|---|
| Primary repository | [GitVerse](https://gitverse.ru/daniel-robotics/lightweight-cobot) |
| Mirror | [GitHub](https://github.com/Daniel-Robotic/lightweight-cobot) |
| Online documentation | [GitVerse Pages](https://daniel-robotics.gitverse.site/lightweight-cobot/) |
| Documentation mirror | [GitHub Pages](https://daniel-robotic.github.io/lightweight-cobot/) |

The detailed guide starts on the [Overview](doc/lwc-doc/docs/getting-started/index.en.md) page. Documentation sources are stored under `doc/lwc-doc/docs`.

## Quick start

### Requirements

- Ubuntu 24.04 LTS;
- internet access;
- `sudo` privileges;
- a physical KUKA LBR iiwa 7 R800, or a computer if only the simulator will be used.

### Install the CLI

Run the installer:

```bash
curl -fsSL https://gitverse.ru/api/repos/daniel-robotics/lightweight-cobot/raw/branch/master/install.sh | bash
```

The installer checks the basic tools, installs Docker, `uv`, and Python 3.11 when required, clones the project into `~/.lwc`, and installs the `cobot` CLI. Set `COBOT_INSTALL_DIR` to use a different location.

Open a new terminal or reload the shell environment, then start the first-time setup wizard:

```bash
cobot setup
```

The wizard offers to start the local documentation, configure `cobot-setting.yaml`, and prepare either a native ROS 2 or Docker build environment.

### Simulation only

In terminal one, start the simulation without windows:

```bash
cobot run local --simulate
```

In another terminal under the same account, attach either or both clients:

```bash
cobot gazebo
cobot rviz
cobot status
```

For automatic startup use `cobot run --gui`, `cobot run --rviz`, or both flags. The flags replace the configured selection. For Docker use `cobot run docker --simulate --gui --rviz` with authorized X11/XWayland. Each client runs in a separate container. Closing a window leaves the server running. `--headless` disables automatic windows only; `--no-api` does not affect windows. Replace `--web`, `viewer: web` and `visualization` with `runtime.viewer: headless` and `runtime.rviz: false`. Keep `web.*` for the API. Use Gazebo for the world and RViz for TF, MoveIt and cameras. Use the scene and trajectory APIs instead of the former browser panels. Arbitrary GUI edits do not synchronize with MoveIt. [Detailed guide and measurements (Russian)](tests/performance/replace-browser-viewer/README.md).

### Physical robot

Before the first run, prepare the controller and `ServerFriRos2` as described in [Sunrise Workbench setup](doc/lwc-doc/docs/getting-started/sunrise-setup.en.md). Verify the KONI/KLI network, IP addresses, FRI period, selected tool, and its Load Data.

Then run:

```bash
cobot run --real
```

RViz is available in this mode; Gazebo GUI is not. See the [ServerFriRos2](doc/lwc-doc/docs/sunrise/kuka/programs/server-fri-ros2.en.md) page for details about the controller-side application.

## Main commands

| Command | Purpose |
|---|---|
| `cobot setup` | Configure documentation, robot parameters, and the build environment |
| `cobot robot-setup` | Edit `cobot-setting.yaml` interactively |
| `cobot local-setup` | Install ROS 2 Jazzy and build the workspace natively |
| `cobot docker-setup` | Pull or build the Docker images |
| `cobot run` | Use configured defaults; add `--interactive` for a menu |
| `cobot gazebo`, `cobot rviz` | Attach a window to the running instance |
| `cobot status`, `cobot doctor`, `cobot logs --window gazebo` | Inspect clients, dependencies and logs |
| `cobot restart`, `cobot stop` | Restore startup options or stop the instance |
| `cobot rebuild` | Rebuild the ROS 2 workspace |
| `cobot clean` | Remove the `build`, `install`, and `log` artifacts |
| `cobot update` | Update the project and reinstall the CLI |
| `cobot --help` | Show every available command |

## REST API /api/v1

In simulation, `cobot run local --simulate` starts Motion Manager (`motion_manager:=true`) and the REST API on `http://127.0.0.1:8007` (configured by `web.host` and `web.port`). All quantities are in SI units: metres, radians, seconds. TCP orientation uses KUKA ABC (ZYX: A — yaw, B — pitch, C — roll) in radians. Spatial goals require `frame_id` (`base_link` or `world`). Every motion request requires explicit `pipeline` and `planner`; automatic selection is forbidden. Valid IDs in this project are `pilz_industrial_motion_planner/PTP`, `pilz_industrial_motion_planner/LIN`, `pilz_industrial_motion_planner/CIRC`, `pilz_industrial_motion_planner/SEQUENCE`, `ompl/RRTConnect`, `chomp/CHOMP`, and `stomp/STOMP`. Query `GET /api/v1/planners` or `GET /api/v1/planners/pipelines` for the current list; the full schema is at `/openapi.json` and `/docs`.

```bash
BASE=http://127.0.0.1:8007
```

### State, joints, pose and planners

```bash
curl -s "$BASE/api/v1/system/health"
curl -s "$BASE/api/v1/motion/status"
curl -s "$BASE/api/v1/robot/joints"
curl -s "$BASE/api/v1/robot/pose?frame_id=base_link"
curl -s "$BASE/api/v1/planners/pipelines"
```

### Joint motion

Required fields: `joints` (seven `joint1…joint7` positions in radians in fixed order), `pipeline`, `planner`, and `mode`. `velocity_scale` and `acceleration_scale` are in `(0, 1]`. The example plans and executes motion to the `work` configuration:

```bash
curl -s -X POST "$BASE/api/v1/motion/joints" \
  -H 'Content-Type: application/json' \
  -d '{
    "joints": [0.0, 0.0, 0.0, -1.57, 0.0, 1.57, 0.0],
    "pipeline": "pilz_industrial_motion_planner",
    "planner": "PTP",
    "velocity_scale": 0.2,
    "acceleration_scale": 0.1,
    "mode": "plan_and_execute"
  }'
```

The response is HTTP 202: `{"task_id":"task-...","state":"queued"}`. With `mode: "plan_only"` the robot does not move and the result contains `plan_id` and `trajectory_id`; with `mode: "plan_and_execute"` motion is executed only by Motion Manager.

### Cartesian TCP pose

`target` contains `x`, `y`, `z` in metres and `a`, `b`, `c` in KUKA ABC (ZYX) radians; `frame_id` is required. The example validates reachability with OMPL without motion (`plan_only`):

```bash
curl -s -X POST "$BASE/api/v1/motion/pose" \
  -H 'Content-Type: application/json' \
  -d '{
    "target": {"x": 0.05, "y": 0.0, "z": 1.2, "a": 0.0, "b": 0.0, "c": 0.0},
    "frame_id": "base_link",
    "pipeline": "ompl",
    "planner": "RRTConnect",
    "velocity_scale": 0.2,
    "acceleration_scale": 0.1,
    "mode": "plan_only"
  }'
```

For a linear move to a reachable pose use `pipeline: "pilz_industrial_motion_planner"` and `planner: "LIN"`; for obstacle avoidance use `ompl/RRTConnect`.

### Waiting for a task

`POST /api/v1/motion/*` returns HTTP 202 with `task_id`; this means queued, not finished. Poll the task and read its separate result:

```bash
TASK_ID=task-0123456789ab
curl -s "$BASE/api/v1/tasks/$TASK_ID"
curl -s "$BASE/api/v1/tasks/$TASK_ID/result"
```

Task states are `queued`, `running`, `stopping`, `cancel_requested`, followed by terminal `succeeded`, `failed`, or `canceled`. Until the task finishes, `/result` returns HTTP 409 `TASK_NOT_FINISHED`. A successful result contains `plan_id` and `trajectory_id`; a failed result contains a machine `code` and a Russian `message`.

### Stop and lock

```bash
curl -s -X POST "$BASE/api/v1/motion/stop" -H 'Content-Type: application/json' -d '{"reason": "Останов оператором"}'
curl -s -X POST "$BASE/api/v1/motion/stop-and-lock" -H 'Content-Type: application/json' -d '{"reason": "Блокировка движения"}'
curl -s -X POST "$BASE/api/v1/motion/reset" -H 'Content-Type: application/json' -d '{"reason": "Снятие блокировки после проверки"}'
```

`stop` performs a controlled stop, `stop-and-lock` enters `LOCKED`, and `reset` clears `LOCKED`/`FAULT` only after controller and rest checks. In `LOCKED`, all motion requests, including MoveIt and the Foxglove topic, are rejected with a Russian reason.

## MoveIt, RViz and Foxglove

Table, control cabinet, and top D455 collision geometry is drawn in RViz as translucent green scene geometry. In the RViz window keep `MotionPlanning` enabled and expand `Scene Geometry`: `Show Scene Geometry` must be on, while `Scene Color` and `Scene Alpha` control its color and transparency. `Show Robot Collision` under `Scene Robot` additionally shows the robot's own link collisions; the MotionPlanning panel's `Scene Objects` tab adds and removes scene objects. When RViz connects, the simulation node publishes a full world snapshot, so static geometry is visible even in a late-opened window.

In simulation, `cobot run local --simulate` (or an explicit `motion_manager:=true`) keeps `iiwa_arm_controller` inside the isolated drive domain. MoveIt `MoveItSimpleControllerManager` is configured in `src/iiwa_config/config/moveit/moveit_controllers.yaml` to use the high-level `control_msgs/action/FollowJointTrajectory` action `/motion/follow_joint_trajectory`. Therefore `/move_action` (Plan & Execute in RViz) and `/execute_trajectory` (Execute in RViz) run through Motion Manager: ownership, lock, limits, start state, scene, collisions, and tool checks are enforced, and commands reach the controller only through the internal gateway. Cancellation and stop use the controlled stop. The profile without Motion Manager (physical FRI and simulation with `motion_manager:=false`) keeps the direct `moveit_controllers_direct.yaml` profile.

The low-level topic `/iiwa_arm_controller/joint_trajectory` and direct action `/iiwa_arm_controller/follow_joint_trajectory` are intentionally absent from the public graph: publishing to the old Foxglove topic does nothing because it has no subscriber, and the controller is isolated. This preserves Motion Manager's single-owner motion invariant.

To control the robot from Foxglove Studio, connect to `ws://127.0.0.1:8765` (`foxglove.port`) and publish `trajectory_msgs/msg/JointTrajectory` on the high-level Motion Manager topic `/motion/joint_trajectory`. A single point is treated as a joint goal: Motion Manager plans it with its standard planner (`pilz_industrial_motion_planner/PTP` with Ruckig, limit, start, scene, and collision checks) and executes it through the gateway. The single-point `time_from_start` is checked for finite non-negative time, but the planner chooses the actual duration. Minimal single-point JSON (positions in radians):

```json
{
  "header": {"frame_id": "", "stamp": {"sec": 0, "nanosec": 0}},
  "joint_names": ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6", "joint7"],
  "points": [
    {
      "positions": [0.0, 0.0, 0.0, -1.57, 0.0, 1.57, 0.0],
      "time_from_start": {"sec": 4, "nanosec": 0}
    }
  ]
}
```

For an explicit trajectory, publish at least two points with strictly increasing `time_from_start`; the first point must match the current joint state, and each point must contain seven `joint1…joint7` positions in radians. The trajectory is validated for structure, timing, limits, start state, scene, and collisions (`/planning/trajectory_validate`) and is executed only through Motion Manager. For trajectories without `velocities`/`accelerations`, the interval between points must fit safe velocity and acceleration estimates; otherwise the request is rejected with a Russian reason. Non-zero `velocities`/`accelerations` in a single-point message are rejected. Rejections and lock state never move the robot; the reason is logged by Motion Manager as `Траектория /motion/joint_trajectory отклонена [КОД]: причина`, and state is available in `/motion/state`.

## Local documentation

Docker is required for the local documentation server.

```bash
cobot doc-setup
```

By default, the site is available at [http://localhost:8000](http://localhost:8000). Markdown source changes are watched automatically.

| Command | Purpose |
|---|---|
| `cobot doc-setup` | Start the local documentation server |
| `cobot doc-setup build` | Build the static site and combined PDF under `doc/lwc-doc/site` |
| `cobot doc-setup rebuild` | Rebuild the Docker image and restart the server |
| `cobot doc-setup down` | Stop the local server |

The online documentation is hosted on [GitVerse Pages](https://daniel-robotics.gitverse.site/lightweight-cobot/), with a mirror on [GitHub Pages](https://daniel-robotic.github.io/lightweight-cobot/).

## Packages

| Package | Description |
|---|---|
| `iiwa_bringup` | Launch files for Gazebo, the physical FRI robot, MoveIt, and RViz |
| `iiwa_config` | MoveIt, `ros2_control`, kinematics, and shared configuration files |
| `iiwa_controller` | Real-time FRI hardware interface for `ros2_control` |
| `iiwa_description` | URDF/Xacro robot description, meshes, tools, and Gazebo worlds |
| `iiwa_msgs` | ROS 2 actions and services for joint, Cartesian, and named-pose motions |
| `iiwa_planning` | C++ and Python motion nodes based on MoveIt 2, OMPL, Pilz, and `moveit_py` |
| `iiwa_utils` | Configuration loading, data conversion, and Gazebo object/camera utilities |
| `iiwa_web` | REST API, WebSocket, and MCP interfaces for monitoring and external control |

Java applications for KUKA Sunrise Cabinet live separately under `src/iiwa_sunrise` and are not part of the colcon build.

## Safety

Before commanding the physical robot, verify the work area, joint limits, active tool, load model, and selected control mode. LWC does not replace KUKA safety functions, a robotic-cell risk assessment, or operator supervision.

## License

This project is available under the [Apache License 2.0](LICENSE).

## Citation

If you use the project in research or development, cite the repository:

```bibtex
@software{lightweight_cobot_2026,
  author  = {Hrabar, Daniil},
  title   = {Lightweight Cobot: ROS 2 stack for KUKA LBR IIWA 7},
  year    = {2026},
  url     = {https://gitverse.ru/daniel-robotics/lightweight-cobot}
}
```

## Acknowledgements

| Organization | Notes |
|---|---|
| [Komsomolsk-on-Amur State University (KnAGU)](https://knastu.ru/) | Research was conducted at KnAGU |
| [Russian Science Foundation (RSF)](https://rscf.ru/) | Work supported by the Russian Science Foundation |
