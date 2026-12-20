---
id: splines-and-curves
title: "Splines and smooth curves"
summary: "Turn a few waypoints into a smooth, drivable curve. Cubic splines and Catmull-Rom pass through every point, B-splines and Bézier curves stay near them, and clothoids grow curvature steadily as roads do."
difficulty: beginner
status: draft
prerequisites: ["linear-algebra-essentials"]
also_in: []
tags: [planning, spline, bezier, b-spline, catmull-rom, clothoid, curvature, pythonrobotics]
resources: []
added: 2026-12-20
---

# Splines and smooth curves

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="beginner">●○○</span> beginner &nbsp;·&nbsp; **Before this:** [Linear algebra essentials](../../../foundations/mathematics/linear-algebra-essentials/index.md) &nbsp;·&nbsp; **Leads to:** [Frenet optimal trajectory](../frenet-optimal-trajectory/index.md)</p>

<!-- /kb:meta -->

## The idea

Planners usually output corners: a list of waypoints joined by straight lines. A wheeled robot can't turn on
the spot at full speed, so we replace the corners with a smooth curve. Which curve depends on what you need:

| Curve | Through the points? | Smoothness | Change one point and… |
|---|---|---|---|
| **Cubic spline** | yes, all of them | continuous curvature (C²) | the whole curve shifts a little |
| **Catmull-Rom** | yes, all of them | continuous tangent (C¹) | only the two nearby pieces move |
| **B-spline** | no, it stays near them | C² | only nearby pieces move |
| **Bézier** | only the two ends | as smooth as you like | the whole curve moves |
| **Clothoid** (Euler spiral) | built from heading and curvature | curvature changes linearly | used for roads and rails |
| **η³ spline** | through the ends with set heading and curvature | continuous curvature *and* its rate | used for smooth vehicle paths |

The **curvature** $\kappa$ (one over the turning radius) is the number to watch: a car needs steering angle
$\delta = \arctan(L\kappa)$, so a curvature spike means a steering spike.

## The equation

Bézier curve of degree $n$ and the curvature of any curve $(x(t), y(t))$:

$$
\mathbf B(t) = \sum_{i=0}^{n} \binom{n}{i} (1-t)^{n-i}\, t^{i}\, \mathbf P_i,\qquad
\kappa(t) = \frac{x'y'' - y'x''}{\left(x'^2 + y'^2\right)^{3/2}}
$$

Cubic spline: on each interval $[s_i, s_{i+1}]$, $\;x(s) = a_i + b_i (s - s_i) + c_i (s - s_i)^2 + d_i (s - s_i)^3$,
with value, slope and second derivative continuous at every knot (a tridiagonal linear system).
Clothoid: $\kappa(s) = \kappa_0 + c\,s$.

## The equation in plain words

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| $\mathbf P_i$ | control points | the dots you drag |
| $\binom{n}{i}(1-t)^{n-i}t^i$ | Bernstein weights | how much each control point pulls the curve at parameter $t$; they add to 1 |
| $a_i..d_i$ | spline coefficients | one small cubic per gap between waypoints, glued smoothly |
| $\kappa$ | curvature | how sharply the curve bends; $1/\kappa$ is the radius of the circle that fits it |
| $\kappa_0 + c\,s$ | clothoid | curvature that grows steadily with distance, like turning a steering wheel at a constant rate |

</div>

## See it

Drag the violet points. The pink comb sticks out by the curvature: long teeth mean tight turns.

<div class="kb-widget" data-widget="splines"></div>

A clothoid joins two poses with curvature that changes at a constant rate, $\kappa(s) = \kappa_0 + c\,s$. Newton's
method finds $\kappa_0$, $c$ and the length that land exactly on the goal pose.

<div class="kb-widget" data-widget="clothoid"></div>

**η³ splines.** A 7th-order polynomial between two poses where you also set the curvature at each end, so
segments join with continuous curvature and curvature rate. The η values shape how strongly each end "pulls".

<div class="kb-widget" data-widget="eta3-spline"></div>

## Worked example

Quadratic Bézier with $\mathbf P_0 = (0,0)$, $\mathbf P_1 = (1,2)$, $\mathbf P_2 = (2,0)$ at $t = 0.5$:
weights $(0.25, 0.5, 0.25)$, so $\mathbf B = 0.25(0,0) + 0.5(1,2) + 0.25(2,0) = (1, 1)$. The curve only gets halfway to
the middle control point: Bézier curves are pulled toward control points but rarely touch them.

## Try it yourself

1. Drag one middle point far away with each curve type. Which ones change everywhere, which only locally?
2. Find the curve type with the smallest maximum curvature for the default points. Why does that one win?
3. Make two points nearly coincide. Which curve type produces a curvature spike or a loop?
4. In the clothoid widget, set start and goal headings equal. Why does the curvature have to cross zero?
5. A car has wheelbase 2.7 m and max steering 35°. What is the largest curvature it can follow?

## Key takeaways

- Splines replace corner-to-corner paths with smooth curves a vehicle can follow.
- Interpolating curves (cubic spline, Catmull-Rom) pass through waypoints; approximating ones (B-spline, Bézier) stay near them.
- Curvature determines steering; keep it continuous and bounded.
- Clothoids and η³ splines control how curvature changes, which matters for comfort at speed.

<p class="kb-credit">Covers PythonRobotics <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/PathPlanning/CubicSpline">CubicSpline</a>, <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/PathPlanning/Catmull_RomSplinePath">Catmull_RomSplinePath</a>, <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/PathPlanning/BSplinePath">BSplinePath</a>, <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/PathPlanning/BezierPath">BezierPath</a>, <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/PathPlanning/ClothoidPath">ClothoidPath</a> and <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/PathPlanning/Eta3SplinePath">Eta3SplinePath</a> by Atsushi Sakai and contributors (MIT License). The widgets are browser re-implementations.</p>

## Learn more

<!-- kb:resources -->
- :material-code-braces: [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics) <span class="kb-summary">· Atsushi Sakai and contributors · code · free</span><br><span class="kb-summary">Python sample code for robotics algorithms (MIT License). Many Kritikadhi lessons and widgets are adapted from it; each one links to the exact source folder.</span>

<!-- /kb:resources -->
