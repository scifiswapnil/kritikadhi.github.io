---
id: dubins-and-reeds-shepp-paths
title: "Dubins and Reeds-Shepp paths"
summary: "The shortest way for a car with a minimum turning radius to get from one pose to another is always a few circular arcs and a straight line. Dubins (forward only) has six patterns; Reeds-Shepp (forward and reverse) has 48."
difficulty: intermediate
status: draft
prerequisites: ["mobile-robot-kinematics"]
also_in: []
tags: [planning, dubins, reeds-shepp, car, shortest-path, pythonrobotics]
resources: []
added: 2026-12-20
---

# Dubins and Reeds-Shepp paths

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="intermediate">●●○</span> intermediate &nbsp;·&nbsp; **Before this:** [Mobile robot kinematics](../../../acting/kinematics/mobile-robot-kinematics/index.md) &nbsp;·&nbsp; **Leads to:** [Hybrid A* and state lattices](../hybrid-a-star/index.md)</p>

<!-- /kb:meta -->

## The idea

A car at a pose $(x, y, \theta)$ wants to reach another pose. It can't turn tighter than radius $\rho$. What is
the shortest way?

In 1957 Lester Dubins proved a beautiful answer for a car that only drives **forward**: the shortest path is
always made of at most three pieces, each a **L**eft turn at full lock, a **R**ight turn at full lock, or a
**S**traight line, and only six "words" can win: **LSL, RSR, LSR, RSL, RLR, LRL**. So you just compute all
six in closed form and take the shortest.

Reeds and Shepp (1990) allowed **reverse** too. Then the shortest path has at most five pieces with up to two
direction changes (cusps), from 48 possible words. Both are used as exact steering functions inside
[RRT](../rrt/index.md) and [Hybrid A\*](../hybrid-a-star/index.md), and as their heuristic.

## The equation

Normalise by the turning radius: $d = D/\rho$ (distance between the poses), $\alpha = \theta_0 - \phi$, $\beta = \theta_1 - \phi$ where $\phi$ is the direction from start to goal. For example, LSL:

$$
p = \sqrt{2 + d^2 - 2\cos(\alpha - \beta) + 2d(\sin\alpha - \sin\beta)},\qquad
t = -\alpha + \operatorname{atan2}(\cos\beta - \cos\alpha,\ d + \sin\alpha - \sin\beta),\qquad
q = \beta - \operatorname{atan2}(\cdots)
$$

(angles wrapped to $[0, 2\pi)$) and

$$
L = \rho\,(t + p + q)
$$

## The equation in plain words

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| $\rho$ | minimum turning radius | the tightest circle the car can drive |
| $d$ | normalised distance | how many turning radii apart the two poses are |
| $\alpha, \beta$ | relative headings | start and goal headings measured from the line joining them |
| $t, q$ | arc angles | how far round the first and last circles we drive |
| $p$ | middle segment | the straight bit (or the middle arc for RLR and LRL) |
| $L$ | path length | add the pieces up and scale back by $\rho$ |

</div>

Each word has its own formula like this; some words don't exist for some poses (the square root goes negative), which is fine: they simply aren't candidates.

## See it

Drag the green start or red goal car; sliders set headings and turning radius. Dashed violet paths are
the other candidate words; dotted circles are the tightest turns at each end.

<div class="kb-widget" data-widget="dubins"></div>

Now allow reverse. The Reeds-Shepp planner tries a dozen base word families, plus their mirror images and
time-reversed versions, and keeps the shortest. Blue segments drive forward, orange ones reverse; the dashed
violet path is the best forward-only candidate for comparison.

<div class="kb-widget" data-widget="reeds-shepp"></div>

## Worked example

Start $(0,0)$ heading east, goal $(0, 2\rho)$ heading west. Driving half a circle to the left (L for $\pi$ radians)
gets there exactly: the word is L alone, with $t = \pi$, $p = q = 0$, length $\pi\rho$. Any LSL or LRL candidate
is longer or degenerates to this one.

## Try it yourself

1. Put the goal right next to the start, facing the same way. Why is the shortest Dubins path so long?
2. Increase the turning radius until the winning word changes. Which word takes over?
3. Find a pose pair where RLR or LRL wins. What do they have in common (hint: how far apart are the poses)?
4. Repeat exercise 1 in the Reeds-Shepp widget. Which word wins, and how much shorter is it than the forward-only path?
5. Put the goal directly beside the start (a sideways shift of 2 m). Count the cusps (direction changes) in the shortest path.

## Key takeaways

- A forward-only car's shortest path is one of six Dubins words built from full-lock arcs and straights.
- Reeds-Shepp adds reverse: up to five segments, 48 words, much shorter paths for nearby poses.
- Both are closed-form, which makes them fast steering functions and heuristics for planners.
- They ignore obstacles: planners must check the resulting path for collisions.

<p class="kb-credit">Covers PythonRobotics <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/PathPlanning/DubinsPath">DubinsPath</a> and <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/PathPlanning/ReedsSheppPath">ReedsSheppPath</a> by Atsushi Sakai and contributors (MIT License). The Dubins widget is a browser re-implementation; the Reeds-Shepp widget is a JavaScript port of the PythonRobotics planner.</p>

## Learn more

<!-- kb:resources -->
- :material-code-braces: [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics) <span class="kb-summary">· Atsushi Sakai and contributors · code · free</span><br><span class="kb-summary">Python sample code for robotics algorithms (MIT License). Many Kritikadhi lessons and widgets are adapted from it; each one links to the exact source folder.</span>

<!-- /kb:resources -->
