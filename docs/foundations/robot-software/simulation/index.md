---
id: simulation
title: "Simulation"
summary: "What is inside a robot simulator (rigid-body dynamics, collision and contact, integrators, sensor models, rendering), how to describe robots and worlds, which simulator fits which job, and how to cross the sim-to-real gap with system identification and domain randomisation."
difficulty: intermediate
status: draft
order: 3
prerequisites: ["ros-2-basics", "differential-equations"]
also_in: []
tags: [simulation, physics engine, contact, time step, real-time factor, gazebo, isaac sim, mujoco, webots, urdf, sdf, mjcf, usd, sensor simulation, sim-to-real, domain randomization, system identification, synthetic data, software in the loop]
resources: [nvidia-physical-ai-learning, gazebo-docs, mujoco-docs, isaac-sim-docs]
added: 2026-12-20
---

# Simulation

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="intermediate">●●○</span> intermediate &nbsp;·&nbsp; **Before this:** [ROS 2 basics](../ros-2-basics/index.md), [Differential equations](../../mathematics/differential-equations/index.md)</p>

<!-- /kb:meta -->

## The idea

Real robots are slow to test, expensive to crash and hard to repeat. A **simulator** is a virtual world where the
robot's software runs unchanged against fake sensors and a physics engine instead of real ones. You can crash it a
thousand times a minute, replay the exact same situation after a code change, run tests on every commit, and train
learning policies on years of experience overnight.

The catch is that a simulator is a model, and every model is wrong somewhere. Knowing what is inside one (a
differential-equation solver, a collision checker, sensor noise models, a renderer) tells you what it gets right,
where it lies, and how to make what you learn there survive contact with reality.

| Part | You will be able to… |
|---|---|
| [1. What is inside](#1-what-is-inside-a-simulator) | name the parts of a simulator |
| [2. The physics step](#2-the-physics-step) | choose a time step and read the real-time factor |
| [3. Contact and friction](#3-contact-and-friction-the-hard-part) | know why contact is the hard part, and tune it |
| [4. Sensors](#4-simulating-sensors) | simulate lidar, cameras and IMUs with realistic noise |
| [5. Describing robots and worlds](#5-describing-robots-and-worlds) | pick URDF, SDF, MJCF or USD |
| [6. Choosing a simulator](#6-choosing-a-simulator) | match a simulator to a job |
| [7. Sim-to-real](#7-crossing-the-sim-to-real-gap) | narrow the gap with identification and randomisation |
| [8. Simulation in the workflow](#8-simulation-in-the-workflow) | use simulation for testing, data and learning |

## 1. What is inside a simulator

| Part | What it does | Related lesson |
|---|---|---|
| world and robot description | geometry, masses, inertias, joints, sensors, materials | [Rotations and transforms](../../mathematics/rotations-and-transforms/index.md) |
| rigid-body dynamics | forces and torques → accelerations (Newton–Euler or articulated-body algorithms) | [Quadrotor dynamics](../../../acting/dynamics/quadrotor-dynamics/index.md) |
| collision detection | which shapes touch, where, how deep | [Configuration space](../../../thinking/motion-planning/configuration-space/index.md) |
| contact solver | contact and friction forces that stop interpenetration | part 3 |
| integrator | steps the state forward in time | [Differential equations](../../mathematics/differential-equations/index.md#7-numerical-solvers) |
| sensor models | turn the world state into fake sensor readings, with noise | part 4 |
| renderer | images for cameras and for you | [Cameras](../../../sensing/sensors/cameras/index.md) |
| middleware bridge | publishes sensors and accepts commands as ROS 2 topics | [ROS 2 basics](../ros-2-basics/index.md) |

## 2. The physics step

A simulator advances in fixed **physics steps** $\Delta t$ (typically 1–4 ms; 0.1–1 ms for stiff contact or fast motors). Each step:
detect collisions, compute contact and joint forces, compute accelerations, integrate velocities and positions. Most engines use
**semi-implicit Euler** or similar symplectic schemes because they keep energy bounded
([Differential equations, part 7](../../mathematics/differential-equations/index.md#7-numerical-solvers)).

The **real-time factor** (RTF) is simulated seconds per wall-clock second. RTF 1 means the simulation keeps pace with reality, which you
need for hardware-in-the-loop and human teleop. Below 1 is fine for testing if your nodes use **sim time** from `/clock` rather than the
computer's clock ([ROS 2 basics](../ros-2-basics/index.md#5-frames-and-time-tf2)). Learning setups run far above 1, often thousands
of environments in parallel on a GPU.

## 3. Contact and friction: the hard part

Free flight is easy; touching things is hard. Contact is nearly instantaneous and extremely stiff, friction switches between sticking and
sliding, and many contacts happen at once (a gripper, a foot, a box on a table). Engines take one of two approaches:

- **Penalty (soft) contact**: let shapes overlap slightly and push them apart with a spring-damper proportional to the overlap. Simple, but
  stiff springs need tiny steps and soft ones make objects sink and jitter.
- **Constraint-based (hard) contact**: solve, each step, for contact forces that exactly prevent penetration and obey a friction cone (a
  complementarity problem, an [optimisation](../../mathematics/optimization-basics/index.md#7-constraints-lagrange-kkt-and-quadratic-programs) in disguise).
  Most game-derived engines and PhysX do this; MuJoCo uses a convex soft-constraint formulation that is smooth and fast.

### See it

<div class="kb-widget" data-widget="sim-timestep"></div>

The floor here is a penalty spring. A stiff floor rings with a period of a few milliseconds; if the physics step is too large to follow it, the
ball gains energy, bounces higher than it was dropped, and finally explodes. Explicit Euler blows up much sooner than semi-implicit Euler.
Softening the contact helps stability at the cost of the ball sinking into the floor. Every simulator makes this trade somewhere, which is
why grasping and walking are the behaviours that transfer worst from simulation to reality.

Tuning tips: use simple collision shapes (boxes, capsules, convex hulls) instead of detailed meshes; give every link a realistic mass and inertia
(tiny or zero inertias cause instability); set friction coefficients deliberately; lower the step size before you reach for exotic settings.

## 4. Simulating sensors

A simulated sensor should lie in the same ways as the real one, otherwise software that works in simulation fails on the robot.

| Sensor | How it is simulated | Errors worth adding | Real-sensor lesson |
|---|---|---|---|
| lidar | ray casting against collision or visual geometry | range noise, dropouts on dark or shiny surfaces, motion distortion | [Lidar and radar](../../../sensing/sensors/lidar-and-radar/index.md) |
| camera | GPU rendering, ideally physically based | lens distortion, exposure, motion blur, rolling shutter, noise | [Cameras](../../../sensing/sensors/cameras/index.md), [Image sensors](../../../sensing/sensors/image-sensors/index.md) |
| depth camera | rendered depth buffer | edge artefacts, missing data on glass, depth-dependent noise | [Depth cameras](../../../sensing/sensors/depth-cameras/index.md) |
| IMU | differentiate the body's true motion, rotate gravity into the body frame | bias, bias random walk, white noise, scale errors | [IMU](../../../sensing/sensors/imu/index.md) |
| GNSS | true position converted to latitude/longitude | metres of noise, multipath jumps, outages under bridges | [GNSS](../../../sensing/sensors/gnss/index.md) |
| wheel encoders | joint angles quantised to counts | slip, quantisation | [Encoders](../../../sensing/sensors/encoders/index.md) |
| contact, force-torque | solver contact forces | noise, and the solver's own artefacts | [Force-torque sensors](../../../sensing/sensors/force-torque-sensors/index.md), [Tactile sensors](../../../sensing/sensors/tactile-sensors/index.md) |

Use the noise models from the sensor lessons (for example the IMU's noise density and bias instability) as simulator parameters. A perfect,
noiseless simulated IMU will make any [Kalman filter](../../../sensing/state-estimation/kalman-filter/index.md) look brilliant.

## 5. Describing robots and worlds

| Format | From | Strengths | Used by |
|---|---|---|---|
| URDF (+ xacro) | ROS | the standard robot description: links, joints, inertias, meshes; one tree, no closed loops | ROS tools, MoveIt, most simulators via import |
| SDF | Gazebo | whole worlds, multiple robots, sensors, physics and plugins | Gazebo |
| MJCF | MuJoCo | compact XML for articulated bodies, tendons, actuators, contact settings | MuJoCo |
| USD (OpenUSD) | Pixar, now an industry standard | large composable scenes, physically based materials, layers | Isaac Sim and Omniverse |

The robot's URDF is the single source of truth for frames in ROS; simulator-specific files usually import or extend it.

## 6. Choosing a simulator

| Simulator | Physics | Strengths | Typical use |
|---|---|---|---|
| Gazebo (formerly Ignition) | DART, Bullet and others via plugins | tight ROS 2 integration, ros2_control, sensors, open source | mobile robots and arms with Nav2 and MoveIt |
| NVIDIA Isaac Sim (+ Isaac Lab) | PhysX on GPU | photorealistic RTX rendering, synthetic data, massively parallel RL | perception data, robot learning, digital twins |
| MuJoCo (+ MJX on accelerators) | MuJoCo | fast, accurate contact for articulated bodies, great for control and RL | legged robots, manipulation research |
| Webots | ODE | easy to start, many robot models, education | teaching, prototyping |
| PyBullet | Bullet | simple Python API | quick experiments, older RL work |
| Drake | multiple, with rigorous contact | model-based design, optimisation and verification | control and planning research |
| Autopilot SITL (PX4, ArduPilot) | own models + Gazebo | runs the real flight firmware against a simulated vehicle | drones and other vehicles |

Pick by the question you are asking: navigation logic needs fast, roughly right physics and good ROS integration; perception needs
realistic images; learning needs speed and parallelism; contact-rich control needs the best contact model you can get.

## 7. Crossing the sim-to-real gap

The **reality gap** comes from wrong masses and friction, unmodelled motor dynamics and delays, idealised sensors, and rendering that does not
look like the real world. Three tools close it:

1. **System identification**: measure the real robot (masses, inertias, motor constants, friction, latency) and put those numbers in the
   model. Even fitting a simple first-order motor response ([Differential equations](../../mathematics/differential-equations/index.md#2-first-order-systems-and-the-time-constant))
   helps a lot. This is [optimisation](../../mathematics/optimization-basics/index.md): find parameters that make simulated logs match real ones.
2. **Domain randomisation**: instead of one perfect model, vary masses, friction, delays, sensor noise, lighting and textures randomly in every
   episode. A controller or perception network that works across all of them treats the real world as one more variation.
3. **Realistic sensors and actuators**: model latency, rate limits, saturation and noise; run the real control software (software-in-the-loop)
   at the real rate.

Even then, validate on hardware: simulation finds most bugs cheaply, the real robot finds the rest.

## 8. Simulation in the workflow

- **Development**: run the whole stack against a simulated robot on a laptop. Tune Nav2 costmaps
  ([Navigation and manipulation stacks](../navigation-and-manipulation-stacks/index.md)) or MPC weights without risk.
- **Regression testing**: launch scenarios in headless simulation in CI on every commit; fail the build if the robot no longer reaches its goals.
- **Software- and hardware-in-the-loop**: run the real firmware or the real compute board against simulated physics and sensors.
- **Synthetic data**: render labelled images, depth and segmentation with perfect ground truth to train perception models.
- **Robot learning**: train reinforcement-learning or imitation policies in thousands of parallel environments, then transfer them.
- **Digital twins**: keep a simulated copy of a factory or warehouse in sync with reality to plan and test changes.

## Worked example

You are simulating a 2 kg arm link that hits a table, and the gripper jitters and slowly sinks.

1. The contact is a penalty spring with $k = 10^5$ N/m on a 0.5 kg gripper: $\omega = \sqrt{k/m} \approx 447$ rad/s, period about 14 ms.
2. With a 10 ms physics step there is less than one step per contact oscillation: unstable jitter. A 1 ms step gives 14 steps: stable.
3. Sinking: the static penetration is $mg/k = 0.5\times9.81/10^5 \approx 0.05$ mm, which is fine; visible sinking means the solver's iteration count
   or the step is too coarse, or the collision mesh is a thin, detailed shell. Replace it with a box or convex hull.
4. Check the link's inertia tensor is realistic; a near-zero inertia on a small link is a classic cause of explosions.
5. Re-run and compare a simulated tap against a real one recorded with a [force-torque sensor](../../../sensing/sensors/force-torque-sensors/index.md).

## Try it yourself

1. In the widget, with semi-implicit Euler, find the largest step that does not gain energy at $k = 50\,000$. How many steps per contact period is that?
2. Switch to explicit Euler at the same step. What happens, and why?
3. Lower the stiffness to 5000 N/m. Is a 10 ms step now stable? How deep does the ball sink?
4. Which simulator would you pick to (a) tune Nav2 for a warehouse robot, (b) train a quadruped to walk, (c) make 100 000 labelled images of parts on a conveyor?
5. List five parameters you would randomise to make a learned grasping policy robust.

## Key takeaways

- A simulator is a world description, a rigid-body dynamics solver, collision and contact handling, an integrator, sensor models and a renderer.
- Physics steps must be small enough for the stiffest thing in the scene, usually contact; semi-implicit integrators keep energy bounded.
- Simulated sensors need realistic noise and delays, or software that works in simulation fails on the robot.
- URDF describes robots for ROS; SDF, MJCF and USD describe worlds for particular simulators.
- Choose the simulator by the question: ROS integration, contact accuracy, photorealism or parallel speed.
- Close the sim-to-real gap with system identification, domain randomisation and validation on real hardware.

## Learn more

<!-- kb:resources -->
- :material-school-outline: [Physical AI Learning](https://docs.nvidia.com/learning/physical-ai/) <span class="kb-summary">· NVIDIA · course · free</span><br><span class="kb-summary">Self-paced courses on Isaac Sim, Isaac Lab, Isaac ROS and robot learning, from first robot to sim-to-real.</span>
- :material-book-open-variant: [Gazebo documentation](https://gazebosim.org/docs) <span class="kb-summary">· Open Robotics · docs · free</span><br><span class="kb-summary">The open-source robot simulator most used with ROS 2.</span>
- :material-book-open-variant: [MuJoCo documentation](https://mujoco.readthedocs.io/) <span class="kb-summary">· Google DeepMind · docs · free</span><br><span class="kb-summary">A fast, accurate physics engine for contact-rich control and learning.</span>
- :material-wrench-outline: [Isaac Sim](https://developer.nvidia.com/isaac/sim) <span class="kb-summary">· NVIDIA · tool · free</span><br><span class="kb-summary">GPU-accelerated, photorealistic robot simulation built on Omniverse.</span>

<!-- /kb:resources -->
