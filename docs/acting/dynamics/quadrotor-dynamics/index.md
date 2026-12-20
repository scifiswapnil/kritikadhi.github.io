---
id: quadrotor-dynamics
title: "Quadrotor dynamics"
summary: "A quadrotor can only push along its own up-axis, so to move sideways it must tilt first. Newton's and Euler's equations plus a cascaded controller (position loop outside, attitude loop inside) let it follow a smooth trajectory."
difficulty: intermediate
status: draft
prerequisites: ["rigid-body-dynamics", "pid-control", "rotations-and-transforms"]
also_in: []
tags: [dynamics, drone, quadrotor, underactuated, cascaded-control, pythonrobotics]
resources: []
added: 2026-12-20
---

# Quadrotor dynamics

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="intermediate">●●○</span> intermediate &nbsp;·&nbsp; **Before this:** <span class="kb-missing" title="not written yet">rigid body dynamics</span>, [PID control](../../control/pid-control/index.md), [Rotations and transforms](../../../foundations/mathematics/rotations-and-transforms/index.md)</p>

<!-- /kb:meta -->

## The idea

Four propellers each make thrust straight up, relative to the drone. Spin them all faster and it climbs.
Spin one side faster and it tilts. Spin diagonal pairs faster and it yaws (the props' drag torques no longer cancel).

The catch: the total thrust always points along the body's up-axis. To fly sideways the drone must
**tilt**, so that part of the thrust points sideways. It has 6 degrees of freedom but only 4 motor inputs: it
is **underactuated**, and horizontal motion goes *through* attitude.

That suggests a **cascaded controller** (as in PX4 and ArduPilot):

1. Outer loop, slow: position error → desired acceleration → total thrust and desired tilt.
2. Inner loop, fast: tilt error → torques → motor speeds.

The trajectory itself comes from smooth [polynomials](../../../thinking/motion-planning/trajectory-generation/index.md)
between waypoints, which also give the feed-forward accelerations.

## The equation

Planar (side view) quadrotor with mass $m$, inertia $I$, roll angle $\phi$, total thrust $F$ and torque $\tau$:

$$
m\ddot y = -F\sin\phi,\qquad m\ddot z = F\cos\phi - m g,\qquad I\ddot\phi = \tau
$$

Cascaded control with errors $e = r - $ (state) and reference accelerations $\ddot r$:

$$
F = m\big(g + \ddot r_z + K_p e_z + K_d \dot e_z\big),\qquad
\phi_c = -\frac{\ddot r_y + K_p e_y + K_d \dot e_y}{g},\qquad
\tau = I\big(K_\phi(\phi_c - \phi) - K_\omega\dot\phi\big)
$$

In 3D the same structure holds with a rotation matrix: $m\ddot{\mathbf p} = R\,[0, 0, F]^\top - m g\,\mathbf e_z$ and $I\dot{\boldsymbol\omega} + \boldsymbol\omega \times I\boldsymbol\omega = \boldsymbol\tau$.

## The equation in plain words

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| $F$ | total thrust | the sum of the four propellers; always along the body's up-axis |
| $\phi$ | roll (tilt) | lean left or right |
| $-F\sin\phi$ | sideways force | the part of the thrust that points sideways when tilted |
| $F\cos\phi - mg$ | vertical force | the part that holds the drone up, minus gravity |
| $\tau$ | torque | from the thrust difference between left and right motors |
| $\phi_c$ | commanded tilt | "lean this much to get the sideways acceleration I want" |
| $K_p, K_d, K_\phi, K_\omega$ | gains | stiffness and damping of the outer and inner loops |

</div>

## See it

The drone flies a square of waypoints using quintic segments. Orange arrows show thrust.

<div class="kb-widget" data-widget="quadrotor"></div>

## Worked example

Hovering 0.5 kg drone: $F = mg = 4.9$ N. To accelerate sideways at $2$ m/s² while holding height, it needs
$\tan\phi = 2 / 9.81$, so $\phi = 11.5°$, and the thrust must rise to $F = mg/\cos\phi = 5.0$ N to keep the vertical part
equal to the weight.

## Try it yourself

1. Shorten the legs to 1 s. Where does the drone lag behind the reference, and why?
2. Lower the attitude gain to 20. The outer loop now asks for tilts the inner loop can't deliver fast enough. What do you see?
3. Set the true mass 1.5× what the controller assumes. Why does the drone sag, and which term would fix it?
4. Show that for small angles $\ddot y \approx -g\phi$, so the sideways motion is a double integrator driven by tilt.

## Key takeaways

- A quadrotor's thrust is fixed to its body; it must tilt to accelerate horizontally (underactuated).
- Newton's law for translation and Euler's law for rotation give its dynamics.
- Cascaded control: a slow position loop commands thrust and attitude; a fast attitude loop tracks it.
- Smooth reference trajectories provide feed-forward accelerations and keep tilts small.

<p class="kb-credit">Based on <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/AerialNavigation/drone_3d_trajectory_following">PythonRobotics · AerialNavigation/drone_3d_trajectory_following</a> by Atsushi Sakai and contributors (MIT License). The widget is a planar (2D) browser re-implementation.</p>

## Learn more

<!-- kb:resources -->
- :material-code-braces: [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics) <span class="kb-summary">· Atsushi Sakai and contributors · code · free</span><br><span class="kb-summary">Python sample code for robotics algorithms (MIT License). Many Kritikadhi lessons and widgets are adapted from it; each one links to the exact source folder.</span>

<!-- /kb:resources -->
