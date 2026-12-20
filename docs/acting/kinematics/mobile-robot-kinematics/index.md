---
id: mobile-robot-kinematics
title: "Mobile robot kinematics"
summary: "How wheel speeds become motion for a differential-drive robot (the unicycle model), why it can't slide sideways, and a classic controller that drives it to any position and heading."
difficulty: beginner
status: draft
prerequisites: ["rotations-and-transforms"]
also_in: []
tags: [kinematics, differential-drive, unicycle, nonholonomic, move-to-pose, pythonrobotics]
resources: []
added: 2026-12-20
---

# Mobile robot kinematics

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="beginner">●○○</span> beginner &nbsp;·&nbsp; **Before this:** [Rotations and transforms](../../../foundations/mathematics/rotations-and-transforms/index.md) &nbsp;·&nbsp; **Leads to:** [Odometry](../../../sensing/localization-and-mapping/odometry/index.md), [Bicycle model](../../dynamics/bicycle-model/index.md), [Dubins and Reeds-Shepp paths](../../../thinking/motion-planning/dubins-and-reeds-shepp-paths/index.md), [Dynamic window approach and elastic bands](../../../thinking/motion-planning/local-planners/index.md), [Extended Kalman filter](../../../sensing/state-estimation/extended-kalman-filter/index.md)</p>

<!-- /kb:meta -->

## The idea

A robot vacuum has two driven wheels and a caster. Spin both wheels forward at the same speed: it drives
straight. Spin them at different speeds: it curves. Spin them in opposite directions: it turns on the spot.
What it can **never** do is slide sideways: the wheels would have to skid. That restriction (a
*nonholonomic* constraint) is what makes parking hard and planning for wheeled robots interesting.

The **unicycle model** captures all of this with two inputs: forward speed $v$ and turn rate $\omega$.

Driving to a pose (a position *and* a heading) is harder than it looks. The classic trick (from *Robotics,
Vision and Control* by Peter Corke, used in PythonRobotics) is to describe the goal in polar coordinates seen
from the robot, then use three simple gains.

## The equation

Differential drive with wheel radius $r$, track width $b$, wheel speeds $\omega_r, \omega_l$:

$$
v = \frac{r(\omega_r + \omega_l)}{2},\qquad \omega = \frac{r(\omega_r - \omega_l)}{b},\qquad
\dot x = v\cos\theta,\quad \dot y = v\sin\theta,\quad \dot\theta = \omega
$$

Move-to-pose controller, with $\rho$ the distance to the goal, $\alpha$ the bearing of the goal relative to the robot's heading and $\beta$ the remaining heading error:

$$
v = K_\rho\,\rho,\qquad \omega = K_\alpha\,\alpha + K_\beta\,\beta,\qquad
\text{stable if } K_\rho > 0,\ K_\beta < 0,\ K_\alpha > K_\rho
$$

## The equation in plain words

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| $v$ | forward speed | the average of the two wheel speeds |
| $\omega$ | turn rate | their difference, divided by how far apart the wheels are |
| $\dot x, \dot y$ | velocity in the world | always along the heading: no sideways component |
| $\rho$ | distance to goal | drive faster when far away |
| $\alpha$ | bearing error | turn to face the goal |
| $\beta$ | final heading error | gently bias the approach so you arrive facing the right way |

</div>

## See it

Eight robots start around the goal facing different ways; each runs the same controller.

<div class="kb-widget" data-widget="move-to-pose"></div>

## Worked example

$r = 0.05$ m, $b = 0.3$ m, right wheel at 10 rad/s, left at 6 rad/s. Then $v = 0.05 \cdot 16 / 2 = 0.4$ m/s and
$\omega = 0.05 \cdot 4 / 0.3 = 0.67$ rad/s, so it drives a circle of radius $v/\omega = 0.6$ m. With the wheels at
+8 and −8 rad/s: $v = 0$, $\omega = 2.67$ rad/s, turning on the spot.

## Try it yourself

1. Set $K_\beta = 0$. Robots reach the goal position but not the heading. Why?
2. Make $K_\alpha$ smaller than $K_\rho$. What happens to the paths? (The stability condition fails.)
3. Set $K_\beta$ positive. Describe the failure.
4. Why does the controller sometimes drive backwards (look at robots that start facing away)?

## Key takeaways

- A differential-drive robot is a unicycle: forward speed and turn rate, no sideways motion.
- Wheel speeds map linearly to $(v, \omega)$ through the wheel radius and track width.
- The nonholonomic constraint means reaching a pose needs a curved path or manoeuvres.
- The polar-coordinate move-to-pose controller is simple and provably stable for the right gains.

<p class="kb-credit">Controller adapted from <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/PathTracking/move_to_pose">PythonRobotics · PathTracking/move_to_pose</a> by Atsushi Sakai and contributors (MIT License). The widget is a browser re-implementation.</p>

## Learn more

<!-- kb:resources -->
- :material-code-braces: [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics) <span class="kb-summary">· Atsushi Sakai and contributors · code · free</span><br><span class="kb-summary">Python sample code for robotics algorithms (MIT License). Many Kritikadhi lessons and widgets are adapted from it; each one links to the exact source folder.</span>

<!-- /kb:resources -->
