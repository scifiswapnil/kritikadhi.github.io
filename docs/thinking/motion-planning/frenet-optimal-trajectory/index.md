---
id: frenet-optimal-trajectory
title: "Frenet optimal trajectory"
summary: "Plan in road coordinates (distance along the lane, offset across it): sample many polynomial manoeuvres, drop the unsafe ones, and pick the cheapest. A standard way for self-driving cars to change lanes and swerve around obstacles."
difficulty: advanced
status: draft
prerequisites: ["trajectory-generation", "splines-and-curves"]
also_in: []
tags: [planning, frenet, autonomous-driving, lane-change, polynomial, pythonrobotics]
resources: []
added: 2026-12-20
---

# Frenet optimal trajectory

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="advanced">●●●</span> advanced &nbsp;·&nbsp; **Before this:** [Trajectory generation: polynomials and optimisation](../trajectory-generation/index.md), [Splines and smooth curves](../splines-and-curves/index.md)</p>

<!-- /kb:meta -->

## The idea

On a winding road, $x$ and $y$ are an awkward language. Drivers think in **road coordinates**: how far along
the road ($s$) and how far from the lane centre ($d$). That is the Frenet frame.

In those coordinates a lane change is just "$d$ goes from 0 to 3.5 m", whatever the road's shape. The Frenet
planner (Werling et al., 2010) uses this each cycle:

1. **Sample** end conditions: lateral offsets $d_T$ (stay, swerve left a bit, change lane…), durations $T$, target speeds.
2. **Connect** the current state to each with [polynomials](../trajectory-generation/index.md): a quintic for $d(t)$, a quartic for $s(t)$ when we only care about reaching a speed.
3. **Convert** each candidate to $(x, y)$ along the reference line and **reject** those that collide or exceed acceleration or curvature limits.
4. **Pick** the cheapest by a cost that punishes jerk, time, offset from the lane centre and speed error.

Replanning from the *planned* state every cycle keeps the motion smooth.

## The equation

$$
d(t) = \text{quintic}\big(d_0, \dot d_0, \ddot d_0 \;\to\; d_T, 0, 0;\ T\big),\qquad
s(t) = \text{quartic}\big(s_0, \dot s_0, \ddot s_0 \;\to\; \dot s_T = v_\text{target}, \ddot s_T = 0;\ T\big)
$$

$$
J = k_j \int_0^T \left(\overset{\dots}{d}^{\,2} + \overset{\dots}{s}^{\,2}\right) dt \;+\; k_t\,T \;+\; k_d\,d_T^2 \;+\; k_v\,(v_\text{target} - \dot s_T)^2
$$

## The equation in plain words

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| $s,\ d$ | Frenet coordinates | distance along the lane, and sideways offset from its centre line |
| quintic $d(t)$ | lateral motion | a smooth sideways move ending straight (zero lateral speed and acceleration) |
| quartic $s(t)$ | longitudinal motion | a smooth speed change; where exactly we end up along the road is free |
| $\int \overset{\dots}{d}^{\,2}$ | jerk cost | penalise uncomfortable, jerky motion |
| $k_d\,d_T^2$ | offset cost | prefer ending near the lane centre |
| $k_v(\cdot)^2$ | speed cost | prefer reaching the speed we want |

</div>

## See it

The car drives a winding two-way road with parked obstacles (red). Violet: safe candidates; red lines:
rejected; green: the chosen one.

<div class="kb-widget" data-widget="frenet"></div>

## Worked example

Lane change $d: 0 \to 3.5$ m in $T = 4$ s from straight driving. The quintic is the minimum-jerk profile
$d(t) = 3.5\,(10\tau^3 - 15\tau^4 + 6\tau^5)$, peak lateral speed $1.875 \cdot 3.5/4 = 1.64$ m/s, peak lateral
acceleration $5.77 \cdot 3.5/16 = 1.26$ m/s². In $T = 2$ s that becomes 5.05 m/s²: legal but very uncomfortable,
which the jerk term penalises.

## Try it yourself

1. Raise the lateral offset cost $k_d$ to 5. Does the car still pass the obstacles? How does it hug the centre?
2. Set the jerk cost to 0. What changes in the chosen manoeuvres?
3. Raise the target speed to 20 m/s. Where does the planner start rejecting candidates, and why?
4. How would you handle a *moving* obstacle? (Hint: check collisions at the matching time $t$, not just position.)

## Key takeaways

- Frenet coordinates make road-following manoeuvres simple to describe.
- Sample end states, connect with quintic/quartic polynomials, convert to the world frame, filter, and pick the cheapest.
- Cost terms trade comfort (jerk), speed, time and lane keeping.
- Replanning every cycle from the planned state gives smooth, reactive behaviour.

<p class="kb-credit">Algorithm and demo adapted from <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/PathPlanning/FrenetOptimalTrajectory">PythonRobotics · PathPlanning/FrenetOptimalTrajectory</a> by Atsushi Sakai and contributors (MIT License). The widget is a browser re-implementation.</p>

## Learn more

<!-- kb:resources -->
- :material-code-braces: [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics) <span class="kb-summary">· Atsushi Sakai and contributors · code · free</span><br><span class="kb-summary">Python sample code for robotics algorithms (MIT License). Many Kritikadhi lessons and widgets are adapted from it; each one links to the exact source folder.</span>

<!-- /kb:resources -->
