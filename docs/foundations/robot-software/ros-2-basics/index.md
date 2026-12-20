---
id: ros-2-basics
title: "ROS 2 basics"
summary: "What ROS 2 is and how its pieces fit: nodes, topics, services, actions and parameters; QoS and DDS; tf2 frames, time and launch files; workspaces, bags and tools, with a minimal Python node."
difficulty: beginner
status: draft
order: 1
prerequisites: []
also_in: []
tags: [ros, ros 2, ros2, rclpy, rclcpp, node, topic, service, action, parameter, qos, dds, rmw, zenoh, tf2, launch, colcon, rosbag2, mcap, rviz, micro-ros, jazzy, lyrical]
resources: [ros2-docs, ros-rep-103, ros-rep-105, articulated-robotics]
added: 2026-12-20
---

# ROS 2 basics

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="beginner">●○○</span> beginner &nbsp;·&nbsp; **Leads to:** [Navigation and manipulation stacks](../navigation-and-manipulation-stacks/index.md), [Simulation](../simulation/index.md), [Accelerated robotics with GPUs](../accelerated-robotics-with-gpus/index.md)</p>

<!-- /kb:meta -->

## The idea

A real robot runs dozens of programs at once: a lidar driver, a camera driver, a localiser, a planner, a controller,
a visualiser on someone's laptop. They are written by different people, in different languages, and some run on
different computers. **ROS 2** (Robot Operating System 2) is not an operating system. It is the plumbing and the
conventions that let those programs find each other and exchange data, plus a large ecosystem of drivers and
algorithms that already speak the same language.

Once you know five ideas (nodes, topics, services, actions, parameters) and two supporting systems (tf2 for frames
and launch for starting everything), any ROS 2 robot becomes readable. Every lesson on this site that ends with "in
ROS, this is…" is pointing at one of them.

| Part | You will be able to… |
|---|---|
| [1. The graph](#1-the-ros-2-graph) | read a robot as nodes connected by topics |
| [2. Topics and messages](#2-topics-and-messages) | publish and subscribe, and read message types |
| [3. Quality of service](#3-quality-of-service-and-the-middleware) | pick QoS settings, and know what DDS and Zenoh do |
| [4. Services, actions, parameters](#4-services-actions-and-parameters) | choose the right way to ask a node for something |
| [5. Frames and time](#5-frames-and-time-tf2) | use tf2 and timestamps correctly |
| [6. A first node](#6-a-first-node-in-python) | write a publisher and a subscriber |
| [7. Workspaces, packages, launch](#7-workspaces-packages-and-launch) | build and start a system |
| [8. Recording and tools](#8-recording-replaying-and-looking-inside) | debug with the CLI, RViz and bags |
| [9. The ecosystem](#9-the-ecosystem-and-distributions) | know the distributions and the big stacks |

## 1. The ROS 2 graph

- A **node** is one process (or one component in a process) with one job: `lidar_driver`, `slam`, `controller`.
- Nodes talk over **topics** (streams), **services** (request/response) and **actions** (long tasks with feedback).
- Nodes **discover each other automatically** on the network; there is no central master as in ROS 1.
- The whole set of nodes and connections is the **graph**. `ros2 node list`, `ros2 topic list` and `rqt_graph` show it.

### See it

<div class="kb-widget" data-widget="ros-graph"></div>

The blue dots flow over wired links inside the robot. The amber link goes to a laptop over Wi-Fi. With **best effort**,
lost messages are simply gone but the ones that arrive are fresh. With **reliable**, every loss is resent, so nothing
is lost in the air, but messages queue up and arrive late; once the history depth is full, the oldest are dropped anyway.
For a 10 Hz laser scan you want the newest one, not every one: best effort.

## 2. Topics and messages

A **topic** is a named channel, such as `/scan` or `/cmd_vel`, carrying messages of one **type**. Any number of nodes can
publish to it and any number can subscribe; publishers do not know who is listening. Message types are defined in small
`.msg` files and compiled to C++ and Python classes:

| Type | Carries | Produced by |
|---|---|---|
| `sensor_msgs/Imu` | orientation, angular velocity, linear acceleration, and their covariances | [IMU](../../../sensing/sensors/imu/index.md) drivers |
| `sensor_msgs/LaserScan` | ranges at evenly spaced angles | 2-D [lidar](../../../sensing/sensors/lidar-and-radar/index.md) |
| `sensor_msgs/PointCloud2` | packed binary point clouds | 3-D lidar, [depth cameras](../../../sensing/sensors/depth-cameras/index.md) |
| `sensor_msgs/Image`, `CameraInfo` | pixels; intrinsics and distortion | [cameras](../../../sensing/sensors/cameras/index.md) |
| `sensor_msgs/NavSatFix` | latitude, longitude, altitude, covariance | [GNSS](../../../sensing/sensors/gnss/index.md) |
| `sensor_msgs/JointState` | joint positions, velocities, efforts | arm and [encoder](../../../sensing/sensors/encoders/index.md) drivers |
| `geometry_msgs/WrenchStamped` | force and torque | [force-torque sensors](../../../sensing/sensors/force-torque-sensors/index.md) |
| `nav_msgs/Odometry` | pose and twist with covariance | wheel odometry, [state estimators](../../../sensing/state-estimation/sensor-fusion/index.md) |
| `nav_msgs/OccupancyGrid` | a 2-D map | [occupancy grid mapping](../../../sensing/localization-and-mapping/occupancy-grid-mapping/index.md), SLAM |
| `geometry_msgs/Twist` | linear and angular velocity commands | planners, teleop |

Every sensor message starts with a `std_msgs/Header`: a **timestamp** (when the data was measured) and a **frame_id** (which
coordinate frame it is expressed in). Both matter (part 5). The covariance fields are how a driver tells a filter how much to
trust it ([Probability and Gaussians](../../mathematics/probability-and-gaussians/index.md#10-noise-models-sensors-use)).

## 3. Quality of service and the middleware

Each publisher and subscriber declares a **QoS profile**. The main settings:

| Setting | Options | When |
|---|---|---|
| reliability | reliable / best effort | commands and maps: reliable. High-rate sensor data: best effort |
| history | keep last $N$ / keep all | almost always keep last, with a small depth |
| durability | volatile / transient local | transient local lets late joiners get the last message (maps, robot description) |
| deadline, lifespan, liveliness | time limits | detect a silent publisher; discard stale data |

A publisher and subscriber only connect if their profiles are compatible (a reliable subscriber will not hear a best-effort
publisher). `ros2 topic info -v` shows the profiles; mismatched QoS is the most common "my node gets nothing" bug.
`rclpy.qos.qos_profile_sensor_data` is the standard best-effort profile for sensors.

Underneath, ROS 2 uses a pluggable **middleware** (RMW layer). The default family is **DDS** (Data Distribution Service), with
several vendors (Fast DDS, Cyclone DDS, Connext). **Zenoh** (`rmw_zenoh`) is a newer option that is often easier over Wi-Fi and
across networks. Nodes in the same process can use **intra-process** communication, passing pointers instead of copying large
images and point clouds. Separate robots on one network are kept apart with `ROS_DOMAIN_ID`.

## 4. Services, actions and parameters

| Pattern | Shape | Example |
|---|---|---|
| topic | continuous one-way stream | `/scan`, `/odom`, `/cmd_vel` |
| service | request → one response, quick | "reset the odometry", "get the current map" |
| action | goal → stream of feedback → result, cancellable | "navigate to the kitchen", "move the arm to this pose" |
| parameter | named setting on a node, changeable at runtime | controller gains, sensor frame names, rates |

Services should finish quickly; anything that takes seconds is an **action** (Nav2's `NavigateToPose`, MoveIt's `MoveGroup`).
Parameters are usually loaded from YAML files at launch, and nodes can react when they change.

**Lifecycle (managed) nodes** add states (unconfigured, inactive, active, finalized) so a system can bring drivers up in order and
restart one without restarting everything. Nav2 uses them throughout.

## 5. Frames and time: tf2

A robot has many coordinate frames, and ROS keeps them in a tree published on `/tf` (moving, such as wheels and joints) and
`/tf_static` (fixed, such as sensor mounts). The **tf2** library answers "where is frame B relative to frame A, at time $t$?" by chaining
the transforms along the tree ([Rotations and transforms](../../mathematics/rotations-and-transforms/index.md#7-homogeneous-transforms)).

The standard mobile-robot tree (REP 105) is `map` → `odom` → `base_link` → sensor frames:

- `odom` → `base_link` is smooth but drifts (wheel odometry, IMU).
- `map` → `odom` is published by the localiser to correct that drift, so it can jump.
- `base_link` → `laser`, `camera_link`, `imu_link` come from the robot's URDF description via `robot_state_publisher`.

Axes follow REP 103: $x$ forward, $y$ left, $z$ up for bodies; camera optical frames are $z$ forward, $x$ right, $y$ down.

**Time.** Messages carry the time the data was measured. Transform lookups at that time let a scan taken 50 ms ago be placed where the
robot *was* 50 ms ago. In simulation and when replaying bags, nodes use **sim time** from the `/clock` topic (`use_sim_time: true`).
Late or mis-stamped data is a classic source of smeared maps ([Communication buses](../../electronics-and-embedded/communication-buses/index.md#8-time-synchronisation)).

## 6. A first node in Python

```python
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist


class StopIfClose(Node):
    """Drive forward; stop when anything in front is closer than a parameter."""

    def __init__(self):
        super().__init__("stop_if_close")
        self.declare_parameter("min_range", 0.5)
        self.cmd = self.create_publisher(Twist, "cmd_vel", 10)
        self.create_subscription(LaserScan, "scan", self.on_scan, qos_profile_sensor_data)

    def on_scan(self, scan: LaserScan):
        n = len(scan.ranges)
        front = [r for r in scan.ranges[n // 2 - 10 : n // 2 + 10] if scan.range_min < r < scan.range_max]
        closest = min(front, default=float("inf"))
        msg = Twist()
        msg.linear.x = 0.0 if closest < self.get_parameter("min_range").value else 0.2
        self.cmd.publish(msg)


def main():
    rclpy.init()
    rclpy.spin(StopIfClose())


if __name__ == "__main__":
    main()
```

`rclpy.spin` hands the node to an **executor**, which calls `on_scan` whenever a message arrives. The same node in C++ uses
`rclcpp` with the same concepts. Which "front" index is correct depends on the scanner's `angle_min`; check it rather than assume.

## 7. Workspaces, packages and launch

- A **package** is a folder with a `package.xml` (name, dependencies) and either a `CMakeLists.txt` (C++, `ament_cmake`) or a
  `setup.py` (Python, `ament_python`). Create one with `ros2 pkg create`.
- A **workspace** has a `src/` folder of packages. `colcon build` builds them all; `source install/setup.bash` makes them visible.
  `rosdep install --from-paths src -y --ignore-src` installs their system dependencies.
- **Launch files** (Python, XML or YAML) start many nodes with their parameters, remappings and namespaces in one command:
  `ros2 launch my_robot bringup.launch.py`.
- **URDF** (or xacro) files describe the robot's links, joints, sensors and meshes; RViz, tf2, MoveIt and simulators all read them.
- **Components** let several nodes share one process for zero-copy messaging, chosen at launch time.

## 8. Recording, replaying and looking inside

| Tool | What it does |
|---|---|
| `ros2 topic echo / hz / bw / info -v` | print messages, measure rate and bandwidth, show QoS |
| `ros2 node info`, `ros2 param get/set` | inspect a node's connections and settings |
| `ros2 bag record -a` / `ros2 bag play` | record topics to disk (MCAP format by default) and replay them later |
| RViz 2 | 3-D view of frames, scans, clouds, maps, paths and markers |
| rqt (`rqt_graph`, `rqt_plot`, `rqt_console`) | graph view, live plots, log messages |
| `ros2 run tf2_tools view_frames` | draw the current tf tree as a PDF |
| Foxglove, PlotJuggler | web and desktop visualisation and plotting of live data and bags |
| `ros2 doctor` | check the setup and network |

Recording bags is the most useful habit in robotics: you can re-run your [filters](../../../sensing/state-estimation/kalman-filter/index.md)
and [SLAM](../../../sensing/localization-and-mapping/slam/index.md) offline on exactly the data the robot saw, as many times as you like.

## 9. The ecosystem and distributions

ROS 2 is released as named **distributions** every May. Even-year releases are **long-term support** (five years): **Jazzy Jalisco**
(2024, supported to 2029) and **Lyrical Luth** (2026, supported to 2031). Odd-year releases are supported for 18 months. **Rolling** is
the continuously updated development distribution. Each distribution targets a specific Ubuntu LTS; Docker images make it easy to run any of them.

Big stacks built on top:

| Stack | Does | See |
|---|---|---|
| Nav2 | mobile robot navigation: localisation, costmaps, planners, controllers, behaviour trees | [Navigation and manipulation stacks](../navigation-and-manipulation-stacks/index.md) |
| MoveIt 2 | arm motion planning, kinematics, collision checking, grasping | [Navigation and manipulation stacks](../navigation-and-manipulation-stacks/index.md) |
| ros2_control | hardware abstraction and real-time controller loops | [Real-time systems](../../electronics-and-embedded/real-time-systems/index.md#7-real-time-in-ros-2) |
| robot_localization, SLAM Toolbox, Cartographer | sensor fusion and 2-D/3-D mapping | [Sensor fusion](../../../sensing/state-estimation/sensor-fusion/index.md), [SLAM](../../../sensing/localization-and-mapping/slam/index.md) |
| Gazebo, Isaac Sim, Webots, MuJoCo | simulators with ROS 2 bridges | [Simulation](../simulation/index.md) |
| Isaac ROS | GPU-accelerated perception packages | [Accelerated robotics with GPUs](../accelerated-robotics-with-gpus/index.md) |
| micro-ROS | ROS 2 client for microcontrollers | [Microcontrollers](../../electronics-and-embedded/microcontrollers/index.md#9-microcontroller-or-computer) |

**Coming back from ROS 1?** The big changes: no `roscore` (discovery is automatic), DDS/Zenoh middleware with QoS, `colcon` instead of
`catkin_make`, Python launch files, lifecycle nodes, actions as first-class citizens, and real-time-friendly executors. `ros1_bridge` exists
for migration, but ROS 1 itself reached end of life with Noetic in 2025.

## Worked example

Bring up a robot that has a lidar and wheel encoders, and check it.

1. `ros2 launch my_robot bringup.launch.py` starts `robot_state_publisher` (URDF → `/tf_static`), the lidar driver (`/scan`), the base
   driver (`/odom`, `odom`→`base_link` on `/tf`, subscribes `/cmd_vel`).
2. `ros2 topic hz /scan` shows about 10 Hz; `ros2 topic info -v /scan` shows best effort, keep last 5.
3. `ros2 run tf2_ros tf2_echo odom laser` prints the laser's pose in `odom` and changes as you push the robot.
4. In RViz set the fixed frame to `odom` and add LaserScan and TF displays. Drive in a circle: if the walls smear, the timestamps or the
   `base_link`→`laser` transform are wrong.
5. `ros2 bag record /scan /odom /tf /tf_static` for a minute, then replay it into SLAM Toolbox offline to build a map.

## Try it yourself

1. In the widget, set loss to 40% and compare the mean age on arrival with best effort and with reliable. Why does reliable get worse
   as you raise the scan rate?
2. Set history depth to 1 with reliable QoS. What happens to the dropped count, and what does that mean for a slow subscriber?
3. Which pattern (topic, service, action, parameter) fits: "dock to the charger", "current battery voltage", "maximum speed", "save the map"?
4. A subscriber uses reliable QoS and the camera driver publishes best effort. What happens, and how do you find out?
5. Draw the tf tree for a robot with a base, a lidar, an IMU and a camera, and say which node publishes each transform.

## Key takeaways

- ROS 2 is middleware plus conventions plus an ecosystem: nodes exchange typed messages and discover each other automatically.
- Topics stream, services answer quickly, actions run long tasks with feedback, parameters configure nodes.
- QoS must match between publisher and subscriber; sensor data is usually best effort, commands and maps reliable.
- tf2 keeps the frame tree; every message carries a timestamp and a frame, and both must be right.
- colcon builds workspaces, launch files start systems, bags record data you can replay forever.
- Use an LTS distribution (Jazzy or Lyrical) and build on Nav2, MoveIt 2 and ros2_control rather than from scratch.

## Learn more

<!-- kb:resources -->
- :material-book-open-variant: [ROS 2 documentation](https://docs.ros.org/en/rolling/) <span class="kb-summary">· Open Robotics · docs · free</span>
- :material-book-open-variant: [REP 103: Standard units of measure and coordinate conventions](https://www.ros.org/reps/rep-0103.html) <span class="kb-summary">· Open Robotics · docs · free</span><br><span class="kb-summary">SI units and the x-forward, y-left, z-up convention used across ROS.</span>
- :material-book-open-variant: [REP 105: Coordinate frames for mobile platforms](https://www.ros.org/reps/rep-0105.html) <span class="kb-summary">· Open Robotics · docs · free</span><br><span class="kb-summary">What map, odom and base_link mean and who publishes each transform.</span>
- :material-school-outline: [Articulated Robotics](https://articulatedrobotics.xyz/) <span class="kb-summary">· Josh Newans · course · free</span><br><span class="kb-summary">Friendly tutorials and videos for building a real ROS 2 robot from scratch.</span>
- :material-book-open-variant: [micro-ROS](https://micro.ros.org/) <span class="kb-summary">· micro-ROS project · docs · free</span><br><span class="kb-summary">ROS 2 on microcontrollers, so firmware can publish and subscribe directly.</span>

<!-- /kb:resources -->
