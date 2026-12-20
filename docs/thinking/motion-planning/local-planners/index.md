---
id: local-planners
title: "Dynamic window approach and elastic bands"
summary: "Local planners decide the next velocity command in real time. The dynamic window approach tries every speed the robot can reach in the next instant and scores where each would lead; elastic bands bend a global path like a rubber band around obstacles."
difficulty: intermediate
status: draft
prerequisites: ["mobile-robot-kinematics"]
also_in: ["acting"]
tags: [planning, local-planner, dwa, elastic-band, obstacle-avoidance, nav2, pythonrobotics]
resources: []
added: 2026-12-20
---

# Dynamic window approach and elastic bands

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="intermediate">●●○</span> intermediate &nbsp;·&nbsp; **Before this:** [Mobile robot kinematics](../../../acting/kinematics/mobile-robot-kinematics/index.md) &nbsp;·&nbsp; **Also in:** [Acting](../../../acting/index.md)</p>

<!-- /kb:meta -->

## The idea

A global planner draws the route; a **local planner** drives it, many times a second, reacting to whatever
the sensors see right now. Two classics:

**Dynamic window approach (DWA).** A robot can't change speed instantly. In the next 0.1 s its linear speed $v$
and turn rate $\omega$ can only move a little: that small rectangle of reachable $(v, \omega)$ is the
*dynamic window*. Try a grid of commands inside it, simulate each for a couple of seconds (an arc), throw out
arcs that hit something, and score the rest: point toward the goal, stay away from obstacles, go fast. Send
the winner, then do it all again. The ROS navigation stack's DWB controller is this idea.

**Elastic bands.** Treat the global path as a rubber band made of bubbles. Internal tension pulls it short and
smooth; obstacles push bubbles away. When something moves, the band deforms instead of being re-planned.
(The TEB planner in ROS adds time to the band.)

## The equation

Dynamic window (reachable and admissible velocities):

$$
V_d = \big\{ (v, \omega) : v \in [v_c - a_v\Delta t,\ v_c + a_v\Delta t],\ \omega \in [\omega_c - a_\omega\Delta t,\ \omega_c + a_\omega\Delta t] \big\}
\cap V_\text{limits}
$$

Score of each candidate after rolling out the unicycle model for a horizon:

$$
J(v, \omega) = \alpha\,\big|\theta_\text{goal} - \theta_\text{end}\big| + \beta\,\frac{1}{d_\text{min}} + \gamma\,(v_{\max} - v),
\qquad (v^*, \omega^*) = \arg\min_{V_d \cap V_\text{safe}} J
$$

## The equation in plain words

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| $v_c,\ \omega_c$ | current speeds | how fast we drive and turn right now |
| $a_v,\ a_\omega$ | acceleration limits | how quickly the motors can change them |
| $V_d$ | dynamic window | every command we could actually be doing one cycle from now |
| $\theta_\text{goal} - \theta_\text{end}$ | heading error | at the end of the arc, how far off are we pointing from the goal? |
| $d_\text{min}$ | clearance | closest approach to an obstacle along the arc |
| $\alpha, \beta, \gamma$ | weights | how much we care about aiming, safety and speed |

</div>

## See it

Each cycle the violet arcs are the candidates, red ones would collide, the green one wins.

<div class="kb-widget" data-widget="dwa"></div>

The elastic band works on the whole path instead. Each bubble's radius is its clearance; contraction pulls
neighbours together, repulsion $k_r(\rho_0 - \rho)\nabla\rho$ pushes bubbles away from obstacles closer than $\rho_0$.
Drag an obstacle into the band.

<div class="kb-widget" data-widget="elastic-band"></div>

## Worked example

$v_c = 0.5$ m/s, $a_v = 0.4$ m/s², $\Delta t = 0.1$ s: next cycle's $v$ lies in $[0.46, 0.54]$ m/s. Even if a wall
appears 0.2 m ahead, the robot cannot stop this cycle; it needs $v^2/(2a_v) = 0.31$ m. That is why DWA rejects
arcs that come too close *within the horizon*, not just at the next step.

## Try it yourself

1. Set the clearance weight $\beta$ to 0.1. What goes wrong, and why does the robot end up stuck?
2. Set the heading weight to 1. The robot aims hard at the goal. Where does that hurt?
3. Set the speed weight to 0. Does it still reach the goal? How long does it take?
4. In the elastic band, set the repulsion gain to 0. What happens to the clearance, and why is the band still useful as a smoother?
5. A DWA robot facing a U-shaped wall with the goal behind it gets stuck. Why does a global planner fix this?

## Key takeaways

- Local planners turn a route into velocity commands, reacting to obstacles in real time.
- DWA samples only dynamically reachable velocities, simulates each briefly and picks the best score.
- Elastic bands deform a path smoothly under internal tension and obstacle repulsion.
- Both can get stuck in local minima; pair them with a global planner.

<p class="kb-credit">Covers PythonRobotics <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/PathPlanning/DynamicWindowApproach">DynamicWindowApproach</a> and <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/PathPlanning/ElasticBands">ElasticBands</a> by Atsushi Sakai and contributors (MIT License). Both widgets are browser re-implementations.</p>

## Learn more

<!-- kb:resources -->
- :material-code-braces: [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics) <span class="kb-summary">· Atsushi Sakai and contributors · code · free</span><br><span class="kb-summary">Python sample code for robotics algorithms (MIT License). Many Kritikadhi lessons and widgets are adapted from it; each one links to the exact source folder.</span>

<!-- /kb:resources -->
