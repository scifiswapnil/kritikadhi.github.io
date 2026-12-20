---
id: navigation-and-manipulation-stacks
title: "Navigation and manipulation stacks"
summary: "How Nav2, MoveIt 2 and ros2_control assemble the algorithms on this site into working robots: costmaps and inflation, planner and controller plugins, behaviour trees, planning scenes, IK solvers, time parameterisation and real-time controllers."
difficulty: intermediate
status: draft
order: 2
prerequisites: ["ros-2-basics"]
also_in: []
tags: [nav2, navigation, costmap, inflation, amcl, planner server, controller server, mppi, regulated pure pursuit, behavior tree, moveit, moveit 2, ompl, planning scene, inverse kinematics, time parameterization, ros2_control, controller manager]
resources: [nav2-docs, moveit2-docs, ros2-control-docs]
added: 2026-12-20
---

# Navigation and manipulation stacks

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="intermediate">●●○</span> intermediate &nbsp;·&nbsp; **Before this:** [ROS 2 basics](../ros-2-basics/index.md)</p>

<!-- /kb:meta -->

## The idea

Most lessons on this site teach one algorithm: a filter, a planner, a controller. A working robot needs dozens of
them wired together, configured, monitored and restarted when they fail. In ROS 2 that wiring already exists in
three big open-source stacks:

- **Nav2** moves a mobile robot from A to B through a changing world.
- **MoveIt 2** moves an arm from one pose to another without hitting anything.
- **ros2_control** turns their commands into motor commands in a tight real-time loop, the same way on a simulator and on real hardware.

The most useful way to learn them is to see each box in their diagrams as a lesson you already know. This page does that,
then goes deeper on the one concept that confuses everyone at first: the costmap.

| Part | You will be able to… |
|---|---|
| [1. Nav2 architecture](#1-nav2-the-big-picture) | name each server and what it does |
| [2. Costmaps](#2-costmaps-and-inflation) | tune layers, footprint and inflation |
| [3. Planners and controllers](#3-planners-controllers-and-behaviour-trees) | choose plugins and understand behaviour trees |
| [4. MoveIt 2 architecture](#4-moveit-2-the-big-picture) | follow a motion request from goal to trajectory |
| [5. ros2_control](#5-ros2_control-from-command-to-motor) | connect controllers to hardware |
| [6. Bringing a robot up](#6-bringing-a-robot-up) | plan the order of work for a new robot |

## 1. Nav2: the big picture

```text
           sensors ──► costmaps (global, local) ◄── map server
              │                 │
     localisation (AMCL,        ▼
     SLAM Toolbox,      planner server ──► smoother ──► controller server ──► /cmd_vel ──► base
     robot_localization)        ▲                              ▲
              │                 └────── BT navigator ──────────┘
              └──► map → odom → base_link (tf)       behaviours: spin, back up, wait, docking
```

| Nav2 piece | What it does | The lesson behind it |
|---|---|---|
| map server, SLAM Toolbox | load or build the 2-D map | [Occupancy grid mapping](../../../sensing/localization-and-mapping/occupancy-grid-mapping/index.md), [Graph-based SLAM](../../../sensing/localization-and-mapping/graph-based-slam/index.md), [Scan matching](../../../sensing/localization-and-mapping/scan-matching/index.md) |
| AMCL | localise in a known map with a particle filter | [Particle filter](../../../sensing/state-estimation/particle-filter/index.md) |
| robot_localization | fuse wheel odometry, IMU and GNSS | [Extended Kalman filter](../../../sensing/state-estimation/extended-kalman-filter/index.md), [Sensor fusion](../../../sensing/state-estimation/sensor-fusion/index.md) |
| costmaps | turn sensor data into "how bad is it to be here" | [Occupancy grid mapping](../../../sensing/localization-and-mapping/occupancy-grid-mapping/index.md), [Configuration space](../../../thinking/motion-planning/configuration-space/index.md) |
| planner server | global path on the costmap | [Grid search: A*](../../../thinking/motion-planning/a-star-search/index.md), [Hybrid A* and state lattices](../../../thinking/motion-planning/hybrid-a-star/index.md) |
| smoother server | smooth the jagged grid path | [Splines and smooth curves](../../../thinking/motion-planning/splines-and-curves/index.md) |
| controller server | follow the path while avoiding new obstacles | [Path tracking](../../../acting/control/path-tracking/index.md), [Dynamic window approach](../../../thinking/motion-planning/local-planners/index.md), [Model predictive control](../../../acting/control/model-predictive-control/index.md) |
| BT navigator | decide what to do next, including recoveries | [State machines and behaviour trees](../../../thinking/decision-making/state-machines-and-behaviour-trees/index.md) |
| collision monitor | last-moment safety stop on raw sensor data | [Lidar and radar](../../../sensing/sensors/lidar-and-radar/index.md), [Ultrasonic and proximity sensors](../../../sensing/sensors/ultrasonic-and-proximity/index.md) |
| velocity smoother | limit acceleration of `/cmd_vel` | [Mobile robot kinematics](../../../acting/kinematics/mobile-robot-kinematics/index.md) |

Each server loads **plugins** chosen in a YAML parameter file, so swapping A* for Hybrid A*, or Pure Pursuit for MPPI, is a
configuration change. All servers are **lifecycle nodes**, brought up in order by a lifecycle manager
([ROS 2 basics](../ros-2-basics/index.md#4-services-actions-and-parameters)).

## 2. Costmaps and inflation

A **costmap** is an occupancy grid where every cell holds a cost from 0 (free) to 254 (lethal). It is built from **layers**:

| Layer | Fills cells from |
|---|---|
| static layer | the saved map |
| obstacle layer | live 2-D lidar and other sensors: marks obstacles, clears cells that beams pass through |
| voxel layer | 3-D sensors (depth cameras, 3-D lidar), projected down |
| inflation layer | spreads cost outward from obstacles |
| keepout, speed filters | "do not go here" and "go slowly here" zones drawn by people |

There are two costmaps: a large **global** one for planning the whole route, and a small, fast-updating **local** one that
rolls with the robot for the controller.

**Why inflate?** Planners treat the robot as a point. Growing every obstacle by the robot's radius turns "can the robot body
fit?" into "is this cell free?", which is the [configuration space](../../../thinking/motion-planning/configuration-space/index.md)
idea. Nav2 marks cells within the **inscribed radius** (half the robot's width) as 253, "certainly in collision", and adds a
cost that decays exponentially beyond it, so paths prefer to stay away from walls:

$$
\text{cost}(d) = 252\;e^{-k\,(d - r_{\text{inscribed}})}, \qquad r_{\text{inscribed}} < d \le r_{\text{inflation}}
$$

### See it

<div class="kb-widget" data-widget="costmap-inflation"></div>

Raise the **cost scaling factor** $k$ and the cost drops off quickly: the yellow path hugs walls and takes the shortest
route. Lower it and the cost spreads wide: the path keeps to the middle of corridors, which is safer and smoother but
longer. The **inflation radius** sets how far the cost reaches. Make the robot wider and watch narrow gaps close
completely. Typical tuning: inflation radius a bit larger than the robot, and a scaling factor low enough that the cost
reaches the middle of your usual corridors.

## 3. Planners, controllers and behaviour trees

**Planner plugins** (global path):

| Plugin | Method | Good for |
|---|---|---|
| NavFn | Dijkstra / A* on the costmap | round, holonomic or differential robots |
| Smac 2-D | A* with cost-aware smoothing | the same, with better paths |
| Smac Hybrid-A* | Hybrid A* with Dubins or Reeds–Shepp motions | car-like robots that cannot turn on the spot |
| Smac State Lattice | precomputed feasible motion primitives | any kinematics, including legged and omni |
| Theta* | any-angle A* | straight, natural paths in open spaces |

**Controller plugins** (local path following at 10–50 Hz):

| Plugin | Method | Lesson |
|---|---|---|
| Regulated Pure Pursuit | pure pursuit that slows near obstacles and in tight turns | [Path tracking](../../../acting/control/path-tracking/index.md) |
| DWB | dynamic window: sample velocities, score trajectories | [Dynamic window approach](../../../thinking/motion-planning/local-planners/index.md) |
| MPPI | sampling-based model predictive control, thousands of rollouts per cycle | [Model predictive control](../../../acting/control/model-predictive-control/index.md) |
| Rotation shim | turn in place toward the path first, then hand over | — |

**Behaviour trees.** The BT navigator runs an XML behaviour tree: "compute a path, follow it; if following fails, clear the local
costmap and retry; if that fails, back up, spin, wait, then try again". Trees make the logic visible and editable without code. The
[behaviour trees lesson](../../../thinking/decision-making/state-machines-and-behaviour-trees/index.md) explains the node types
(sequence, fallback, decorator) Nav2 uses.

## 4. MoveIt 2: the big picture

```text
 goal (pose or joint values) ─► move_group / MoveItPy
                                  ├── robot model (URDF + SRDF: groups, end effectors, disabled collision pairs)
                                  ├── planning scene (robot state + world objects + octomap from depth sensors)
                                  ├── kinematics plugin (IK: KDL, TRAC-IK, pick_ik)
                                  ├── planning pipeline (OMPL / Pilz / STOMP / CHOMP) + request adapters
                                  ├── time parameterisation (TOTG, Ruckig)
                                  └──► trajectory ─► ros2_control joint_trajectory_controller ─► arm
```

| MoveIt piece | What it does | The lesson behind it |
|---|---|---|
| robot model, kinematics | joint values ↔ tool pose | [Forward kinematics](../../../acting/kinematics/forward-kinematics/index.md), [Inverse kinematics](../../../acting/kinematics/inverse-kinematics/index.md), [Jacobians](../../../acting/kinematics/jacobians/index.md) |
| planning scene, collision checking (FCL) | is this configuration in collision? | [Configuration space](../../../thinking/motion-planning/configuration-space/index.md), [Point cloud processing](../../../sensing/computer-vision/point-cloud-processing/index.md) |
| OMPL planners (RRTConnect, RRT*, PRM…) | collision-free joint-space path | [RRT and RRT*](../../../thinking/motion-planning/rrt/index.md), [Roadmaps: PRM](../../../thinking/motion-planning/roadmap-planners/index.md) |
| Pilz industrial planner | straight lines and arcs in Cartesian space | [Trajectory generation](../../../thinking/motion-planning/trajectory-generation/index.md) |
| STOMP, CHOMP | optimise a path for smoothness and clearance | [Optimization basics](../../mathematics/optimization-basics/index.md) |
| time parameterisation | add timing within velocity, acceleration (and jerk) limits | [Trajectory generation](../../../thinking/motion-planning/trajectory-generation/index.md) |
| MoveIt Servo | real-time jogging and teleoperation using the Jacobian | [Jacobians](../../../acting/kinematics/jacobians/index.md) |
| MoveIt Task Constructor | multi-step tasks such as pick and place | [State machines and behaviour trees](../../../thinking/decision-making/state-machines-and-behaviour-trees/index.md) |

A sampling planner returns a jerky but collision-free path in joint space; **request adapters** then shortcut and smooth it, and
**time parameterisation** turns the geometric path into a trajectory with timestamps the controller can follow. The **SRDF** lists
which link pairs can never collide (adjacent links), which saves most of the collision-checking time.

## 5. ros2_control: from command to motor

```text
 Nav2 /cmd_vel ─► diff_drive_controller ─┐                      ┌─► motor drivers / EtherCAT / CAN
 MoveIt trajectory ─► joint_trajectory_controller ─► controller manager (real-time loop) ─► hardware interface (plugin)
 teleop ─► forward_command_controller ───┘   read() → update() → write()   └─◄ encoders, F/T sensors
```

- A **hardware interface** plugin talks to the real robot (or to the simulator) and exposes **state interfaces** (position, velocity,
  effort) and **command interfaces**.
- **Controllers** are plugins that read states and write commands: `diff_drive_controller` (wheel speeds from `/cmd_vel`, and
  odometry from encoders, see [Mobile robot kinematics](../../../acting/kinematics/mobile-robot-kinematics/index.md)),
  `joint_trajectory_controller` (interpolates and tracks MoveIt trajectories with [PID](../../../acting/control/pid-control/index.md)
  or feed-forward), admittance and force controllers using [force-torque sensors](../../../sensing/sensors/force-torque-sensors/index.md).
- The **controller manager** runs `read → update → write` at a fixed rate in a real-time thread
  ([Real-time systems](../../electronics-and-embedded/real-time-systems/index.md#7-real-time-in-ros-2)) and lets you load, switch and
  chain controllers at runtime.

Because Gazebo and Isaac Sim provide ros2_control hardware plugins too, the same controllers and the same Nav2 or MoveIt configuration
run in [simulation](../simulation/index.md) and on the real robot.

## 6. Bringing a robot up

1. **Describe it**: URDF/xacro with links, joints, inertias, sensors and collision meshes; check it in RViz.
2. **Drive it**: a ros2_control hardware interface and controllers; test with teleop. Check odometry against a tape measure.
3. **Sense it**: sensor drivers with correct frames and timestamps; check with tf2 and RViz ([ROS 2 basics](../ros-2-basics/index.md#5-frames-and-time-tf2)).
4. **Fuse it**: robot_localization for odometry + IMU; tune covariances.
5. **Map it**: SLAM Toolbox to build and save a map.
6. **Navigate**: Nav2 with your footprint, costmap layers, planner and controller; tune inflation and speeds in simulation first.
7. **Manipulate**: run the MoveIt Setup Assistant on the URDF to generate the SRDF and config, then plan in RViz before scripting with MoveItPy.

## Worked example

A 0.5 m wide differential-drive robot keeps scraping door frames in Nav2, and sometimes refuses to go through 0.8 m doors.

1. **Footprint**: check `robot_radius` or the footprint polygon. A 0.5 m wide robot has an inscribed radius of 0.25 m. If it was set to 0.2 m,
   the planner thinks the robot is thinner than it is: scraping.
2. **Doors**: a 0.8 m door leaves $0.8 - 2\times0.25 = 0.3$ m of free cells for the centre. With map resolution 0.05 m that is 6 cells, fine.
   If the inflation scaling factor is very low, those cells all carry high cost and the planner prefers a long detour; raise $k$ a bit.
3. **Controller**: Regulated Pure Pursuit slows down near high-cost cells; enable that so the robot creeps through doors instead of cutting corners.
4. **Local costmap**: make sure the obstacle layer's clearing works (beams that pass through a doorway must clear it), or ghost obstacles block the door.
5. Test the change on a recorded bag or in simulation before driving the real robot.

## Try it yourself

1. In the widget, find the smallest inflation radius that still keeps the path at least 0.3 m from every wall.
2. Increase the inscribed radius until no path exists. Which gap closed first?
3. Set the planner cost weight to 0. What does the path do, and why is that dangerous for a real robot even though it is "collision-free"?
4. Which Nav2 planner would you use for a forklift that cannot turn on the spot, and which controller for a fast outdoor robot? Why?
5. In MoveIt, why plan in joint space with OMPL and then time-parameterise, instead of planning a timed trajectory directly?

## Key takeaways

- Nav2, MoveIt 2 and ros2_control assemble the algorithms on this site into complete robots; each box is a lesson you can study.
- Costmaps combine static, obstacle and inflation layers; inflation turns the robot's size and a safety margin into cell costs.
- Planners and controllers are plugins chosen by configuration: match them to the robot's kinematics and environment.
- MoveIt plans collision-free joint paths, smooths them and adds timing; ros2_control executes them in a real-time loop.
- The same configuration runs in simulation and on hardware, so tune in simulation first.

## Learn more

<!-- kb:resources -->
- :material-book-open-variant: [Nav2](https://docs.nav2.org/) <span class="kb-summary">· Open Navigation · docs · free</span><br><span class="kb-summary">The ROS 2 navigation stack.</span>
- :material-book-open-variant: [MoveIt 2](https://moveit.picknik.ai/main/index.html) <span class="kb-summary">· PickNik · docs · free</span><br><span class="kb-summary">The ROS 2 motion planning and manipulation framework.</span>
- :material-book-open-variant: [ros2_control](https://control.ros.org/) <span class="kb-summary">· ros-controls · docs · free</span><br><span class="kb-summary">The framework that connects controllers to robot hardware in ROS 2.</span>

<!-- /kb:resources -->
