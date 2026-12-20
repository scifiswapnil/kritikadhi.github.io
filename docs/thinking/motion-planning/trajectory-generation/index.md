---
id: trajectory-generation
title: "Trajectory generation: polynomials and optimisation"
summary: "Turn 'go from here to there' into a smooth motion in time: a quintic polynomial matches position, velocity and acceleration at both ends and minimises jerk. Pick the duration to respect limits, or optimise a model's inputs to hit a target state."
difficulty: intermediate
status: draft
prerequisites: ["optimization-basics"]
also_in: []
tags: [planning, trajectory, polynomial, minimum-jerk, optimisation, pythonrobotics]
resources: []
added: 2026-12-20
---

# Trajectory generation: polynomials and optimisation

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="intermediate">●●○</span> intermediate &nbsp;·&nbsp; **Before this:** [Optimization basics](../../../foundations/mathematics/optimization-basics/index.md) &nbsp;·&nbsp; **Leads to:** [Frenet optimal trajectory](../frenet-optimal-trajectory/index.md)</p>

<!-- /kb:meta -->

## The idea

A path says *where*; a trajectory says *where and when*. A robot that teleports its speed from 0 to 2 m/s
breaks things and spills coffee, so trajectories must be smooth in velocity and acceleration.

The workhorse is the **quintic (fifth-order) polynomial**. You know six things: position, velocity and
acceleration at the start and at the end. A fifth-order polynomial has exactly six coefficients, so one
linear solve gives the unique curve that meets all six. It is also the **minimum-jerk** motion between them,
which is what human arm movements look like.

Duration is the knob. Shorter is faster but needs more acceleration; the planner tries durations until the
peak acceleration and jerk fit the robot's limits. Do $x(t)$ and $y(t)$ separately and you have a 2D planner.

When the motion must follow a vehicle model exactly, use **optimisation** instead: guess a steering profile,
simulate the car, measure how far the end pose misses the target, and adjust the guess with Newton steps
(model-predictive trajectory generation, which builds [state lattice](../hybrid-a-star/index.md) primitives).
The [LQR planner](../../../acting/control/lqr/index.md) is another route: steer a linear model optimally to the goal.

## The equation

$$
x(t) = a_0 + a_1 t + a_2 t^2 + a_3 t^3 + a_4 t^4 + a_5 t^5
$$

With $x(0) = x_0$, $\dot x(0) = v_0$, $\ddot x(0) = a_0^\star$: $\;a_0 = x_0$, $a_1 = v_0$, $a_2 = a_0^\star/2$, and the rest from

$$
\begin{bmatrix} T^3 & T^4 & T^5 \\ 3T^2 & 4T^3 & 5T^4 \\ 6T & 12T^2 & 20T^3 \end{bmatrix}
\begin{bmatrix} a_3 \\ a_4 \\ a_5 \end{bmatrix}
=
\begin{bmatrix} x_T - a_0 - a_1 T - a_2 T^2 \\ v_T - a_1 - 2a_2 T \\ a_T - 2a_2 \end{bmatrix}
$$

## The equation in plain words

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| $a_0, a_1, a_2$ | start coefficients | fixed directly by where we start, how fast, and how hard we're accelerating |
| $a_3, a_4, a_5$ | shaping coefficients | chosen so we arrive at the right place, speed and acceleration |
| $T$ | duration | how long the move takes; the main tuning knob |
| $\overset{\dots}{x}$ | jerk | how fast acceleration changes; the thing a quintic keeps smallest |
| matrix | boundary conditions at $T$ | three equations, three unknowns: one small linear solve |

</div>

## See it

Four stacked plots: position, velocity, acceleration (red lines are the limit) and jerk.

<div class="kb-widget" data-widget="quintic"></div>

**A speed profile along a path.** Given a geometric path (here four η³ spline segments), choose speed over time
with limits on speed, acceleration *and* jerk. The result is the classic S-curve: jerk switches between
$\pm j_\text{max}$ and zero, so acceleration ramps instead of jumping.

<div class="kb-widget" data-widget="eta3-trajectory"></div>

## Worked example

Rest to rest ($v_0 = v_T = 0$, zero accelerations), 10 m in $T = 4$ s. The solution is the classic minimum-jerk
profile $x(t) = 10\,(10\tau^3 - 15\tau^4 + 6\tau^5)$ with $\tau = t/T$. Peak velocity is at mid-move:
$\dot x = 10 \cdot 30\tau^2(1-\tau)^2 / T = 1.875 \cdot 10/4 = 4.69$ m/s. Peak acceleration $\approx 5.77 \cdot 10/16 = 3.61$ m/s², which is what the widget shows.

## Try it yourself

1. With a 3 m/s² limit, press "Shortest T within the limit". What duration does it find?
2. Halve $T$. By how much does peak acceleration grow? (Prediction: ×4. Why?)
3. Give a non-zero start velocity of −3 m/s. What shape does the position curve take, and why?
4. Write the 2D planner: two quintics, $x(t)$ and $y(t)$, sharing the same $T$. What is the heading at time $t$?

## Key takeaways

- A quintic polynomial matches position, velocity and acceleration at both ends and minimises jerk.
- Duration trades speed for peak acceleration (∝ $1/T^2$) and jerk (∝ $1/T^3$).
- Planners search over $T$ (and end states) to respect limits; see [Frenet planning](../frenet-optimal-trajectory/index.md).
- Optimisation-based generation adjusts a model's inputs until the simulated motion hits a target state.

<p class="kb-credit">Covers PythonRobotics <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/PathPlanning/QuinticPolynomialsPlanner">QuinticPolynomialsPlanner</a>, <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/PathPlanning/ModelPredictiveTrajectoryGenerator">ModelPredictiveTrajectoryGenerator</a>, <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/PathPlanning/LQRPlanner">LQRPlanner</a> and <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/PathPlanning/Eta3SplineTrajectory">Eta3SplineTrajectory</a> by Atsushi Sakai and contributors (MIT License). The widgets are browser re-implementations.</p>

## Learn more

<!-- kb:resources -->
- :material-code-braces: [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics) <span class="kb-summary">· Atsushi Sakai and contributors · code · free</span><br><span class="kb-summary">Python sample code for robotics algorithms (MIT License). Many Kritikadhi lessons and widgets are adapted from it; each one links to the exact source folder.</span>

<!-- /kb:resources -->
