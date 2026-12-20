---
id: odometry
title: "Odometry"
summary: "Estimating motion by adding up small steps measured on board: wheel turns, camera frames, lidar scans, IMU or leg kinematics. Cheap and smooth, but the errors add up too, which is why SLAM exists."
difficulty: beginner
status: draft
order: 5
prerequisites: ["encoders", "mobile-robot-kinematics"]
also_in: []
tags: [odometry, dead-reckoning, wheel-odometry, visual-odometry, lidar-odometry, drift, slam-handbook]
resources: []
added: 2026-12-20
---

# Odometry

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="beginner">●○○</span> beginner &nbsp;·&nbsp; **Before this:** [Encoders](../../sensors/encoders/index.md), [Mobile robot kinematics](../../../acting/kinematics/mobile-robot-kinematics/index.md) &nbsp;·&nbsp; **Leads to:** [SLAM](../slam/index.md), [Loop closure and place recognition](../loop-closure/index.md)</p>

<!-- /kb:meta -->

## The idea

Close your eyes, take ten steps forward, turn right, take five more. You still have a rough idea where
you are, because you counted. That is **odometry** (from the Greek for "measuring the way"): estimating
your motion by summing many small measured steps, with no outside reference.

Robots count steps with whatever they have:

- **Wheel odometry**: [encoders](../../sensors/encoders/index.md) count wheel turns; the
  [kinematics](../../../acting/kinematics/mobile-robot-kinematics/index.md) turn that into forward motion and turning.
- **Visual odometry**: track features between camera frames and solve for the camera motion.
- **Lidar odometry**: align each scan with the previous one or a local map using [scan matching](../scan-matching/index.md).
- **Inertial odometry**: integrate gyro and accelerometer readings, usually fused with a camera ([IMU preintegration](../imu-preintegration/index.md)).
- **Leg odometry**: for walking robots, joint angles plus which feet are on the ground.

Every one of them has the same flaw. Each step is measured with a tiny error, and the next step starts
from the slightly wrong pose. Errors never cancel out completely, so the estimate **drifts**: fine over a
few metres, wrong over a kilometre. A heading error is the worst kind, because every later step is
then taken in the wrong direction. Odometry is the motion backbone of every
[SLAM](../slam/index.md) system; loop closures and maps are what pull the drift back.

## The equation

Differential-drive wheel odometry over one time step, with left and right wheel travel $\Delta s_L, \Delta s_R$ and wheelbase $B$:

$$
\Delta s = \frac{\Delta s_R + \Delta s_L}{2},\qquad
\Delta\theta = \frac{\Delta s_R - \Delta s_L}{B}
$$

$$
x_{k+1} = x_k + \Delta s\cos\!\big(\theta_k + \tfrac{\Delta\theta}{2}\big),\quad
y_{k+1} = y_k + \Delta s\sin\!\big(\theta_k + \tfrac{\Delta\theta}{2}\big),\quad
\theta_{k+1} = \theta_k + \Delta\theta
$$

In general, any odometry chains relative poses: $\mathbf T_{k+1} = \mathbf T_k \,\Delta\mathbf T_{k,k+1}$.

## The equation in plain words

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| $\Delta s_R,\ \Delta s_L$ | wheel travel | encoder ticks × wheel circumference ÷ ticks per turn |
| $\Delta s$ | forward motion | the average of the two wheels |
| $\Delta\theta$ | turn | the difference between the wheels, divided by how far apart they are |
| $\theta_k + \Delta\theta/2$ | mid-step heading | move along the average heading of the step, a better approximation than the start heading |
| $\Delta\mathbf T_{k,k+1}$ | relative pose | "since last time I moved this much", from any odometry source |

</div>

Add up the steps and you have the path. A 1 % error in wheelbase becomes a 1 % error in every turn, and
after a few laps that adds up to tens of degrees.

## See it

The robot drives three laps of a rounded square. The odometry uses slightly wrong wheel radius and
wheelbase values plus random slip. The right-hand plot shows how the position error grows with distance.

<div class="kb-widget" data-widget="odometry-drift"></div>

## Worked example

Wheelbase $B = 0.40$ m, but the robot believes it is $0.404$ m (a 1 % error). In one 90° turn the wheels
differ by $\Delta s_R - \Delta s_L = 0.40 \cdot \pi/2 = 0.628$ m. The robot computes
$0.628 / 0.404 = 1.555$ rad $= 89.1°$, so 0.9° short. After 12 turns (three laps) the heading is about
11° off, and the next metre driven puts the robot about 19 cm sideways. No single step looked wrong.

## Try it yourself

1. Set every error to zero, then add only random error. Does the path still close? How does the error grow?
2. Now add only a wheelbase error. Why does the drift look like a slow rotation of the whole path?
3. Find a wheel radius error that partly cancels the wheelbase error. Why is calibrating these two values worth the effort?
4. Switch to visual odometry. Which kind of error does it suffer from, and which does it avoid?

## Key takeaways

- Odometry sums small on-board motion measurements: wheels, cameras, lidar, IMU or legs.
- Errors compound: drift grows without bound, and heading errors are the most damaging.
- Systematic errors (calibration) bend the path consistently; random errors make it wander.
- SLAM uses odometry as its motion backbone and corrects the drift with loop closures and maps.

!!! abstract "Go deeper in the SLAM Handbook"
    **Part II Prelude**, §II.1–II.2 (key front-end modules and how each sensor becomes factors), then the
    odometry sections of each sensor chapter: visual odometry front ends in **Chapter 7** (§7.2.1), lidar
    odometry in **Chapter 8** (§8.2), radar odometry in **Chapter 9** (§9.2), inertial odometry in
    **Chapter 11** and leg odometry in **Chapter 12**.
    [Open the book (PDF page 201)](https://github.com/SLAM-Handbook-contributors/slam-handbook-public-release/blob/main/main.pdf){ target="_blank" }

## Learn more

<!-- kb:resources -->
- :material-bookshelf: [SLAM Handbook: From Localization and Mapping to Spatial Intelligence](https://github.com/SLAM-Handbook-contributors/slam-handbook-public-release) <span class="kb-summary">· Carlone, Kim, Barfoot, Cremers, Dellaert (eds.), Cambridge University Press · book · free</span><br><span class="kb-summary">The community reference on SLAM, free as a PDF. Factor graphs, Lie groups, robustness, dense maps, visual/lidar/radar/inertial SLAM and spatial AI. Each SLAM lesson here names the chapter to read next.</span>
- :material-code-braces: [Awesome-SLAM](https://github.com/SilenceOverflow/Awesome-SLAM) <span class="kb-summary">· Youjie Xia and contributors · code · free</span><br><span class="kb-summary">Curated list of open-source SLAM systems (visual, visual-inertial, lidar, learning-based), datasets and tutorials on Lie groups, optimisation and calibration. Last updated 2021, so newer systems are missing.</span>

<!-- /kb:resources -->
