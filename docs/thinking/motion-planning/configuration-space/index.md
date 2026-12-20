---
id: configuration-space
title: "Configuration space"
summary: "Describe the whole robot by one point (its joint angles or pose), mark every point where it would collide, and planning for a complicated body becomes planning for a dot."
difficulty: beginner
status: draft
prerequisites: ["forward-kinematics"]
also_in: ["acting"]
tags: [planning, c-space, collision, arm, pythonrobotics]
resources: []
added: 2026-12-20
---

# Configuration space

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="beginner">●○○</span> beginner &nbsp;·&nbsp; **Before this:** [Forward kinematics](../../../acting/kinematics/forward-kinematics/index.md) &nbsp;·&nbsp; **Also in:** [Acting](../../../acting/index.md) &nbsp;·&nbsp; **Leads to:** [Grid search: BFS, Dijkstra and A*](../a-star-search/index.md), [Potential fields, bug algorithms and particle swarms](../potential-fields/index.md), [Roadmaps: PRM, Voronoi and visibility graphs](../roadmap-planners/index.md), [RRT and RRT*](../rrt/index.md)</p>

<!-- /kb:meta -->

## The idea

Planning a path for a robot arm in the room it works in is awkward: it is a chain of links, and every link
can hit something. The trick is to change what you plan *in*.

A **configuration** $\mathbf q$ is a list of numbers that fixes where every part of the robot is. For a
two-link arm that is $(\theta_1, \theta_2)$; for a car it is $(x, y, \theta)$. Every possible configuration
is a point in **configuration space** (C-space). Mark each point where the robot would hit an obstacle: that
set is $\mathcal C_\text{obs}$. Everything else is $\mathcal C_\text{free}$.

Now the arm is a single **point** moving through C-space, and a collision-free motion is just a path
through the free part. Every planner on this site ([grid search](../a-star-search/index.md),
[RRT](../rrt/index.md), [roadmaps](../roadmap-planners/index.md)) works on that point.

## The equation

For a planar two-link arm with link lengths $l_1, l_2$:

$$
\mathbf p_\text{elbow}(\mathbf q) = l_1 \begin{bmatrix}\cos\theta_1 \\ \sin\theta_1\end{bmatrix},\qquad
\mathbf p_\text{hand}(\mathbf q) = \mathbf p_\text{elbow} + l_2 \begin{bmatrix}\cos(\theta_1+\theta_2) \\ \sin(\theta_1+\theta_2)\end{bmatrix}
$$

$$
\mathcal C_\text{obs} = \{\, \mathbf q \;:\; \text{link}_1(\mathbf q) \cup \text{link}_2(\mathbf q) \text{ intersects an obstacle} \,\},\qquad
\mathcal C_\text{free} = \mathcal C \setminus \mathcal C_\text{obs}
$$

## The equation in plain words

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| $\mathbf q = (\theta_1, \theta_2)$ | configuration | the joint angles: one dot that says where the whole arm is |
| $\mathcal C$ | configuration space | every possible pair of angles; a square from −180° to 180° that wraps around at the edges (a torus) |
| $\mathbf p(\mathbf q)$ | forward kinematics | where the elbow and hand end up for those angles |
| $\mathcal C_\text{obs}$ | C-space obstacle | all angle pairs where some part of the arm touches something |
| $\mathcal C_\text{free}$ | free space | where the dot is allowed to go |

</div>

A small round obstacle in the room becomes a big curved blob in C-space, because many different arm
poses touch it. Shapes change completely; that is why you cannot just "look" at the room to plan.

## See it

Left: the arm in its room. Right: its C-space, with grey for configurations that collide. Drag the dot on
the right and the arm follows. "Plan" runs A* in C-space (wrapping at ±180°).

<div class="kb-widget" data-widget="cspace-arm"></div>

## Worked example

$l_1 = l_2 = 1$, $\mathbf q = (90°, -90°)$. Elbow at $(0, 1)$, hand at $(0,1) + (\cos 0°, \sin 0°) = (1, 1)$.
An obstacle centred at $(0.5, 1)$ with radius 0.2 touches link 2 (which runs from $(0,1)$ to $(1,1)$), so
$(90°, -90°) \in \mathcal C_\text{obs}$. Change $\theta_2$ to $-45°$ and the hand moves to $(0.71, 1.71)$; link 2
now passes 0.35 m from the obstacle centre, so that configuration is free.

## Try it yourself

1. Drag the C-space dot along a straight horizontal line. What does the arm do? (Only $\theta_1$ changes.)
2. Grow the obstacle radius. Watch the grey blobs merge. When does the goal become unreachable?
3. Why does a path that leaves the right edge of the C-space square come back on the left?
4. A car's C-space is $(x, y, \theta)$. How would you draw its obstacles? (Hint: a stack of 2D slices, one per heading.)

## Key takeaways

- A configuration fixes every part of the robot; C-space is the set of all of them.
- Obstacles become C-space obstacles, often with very different shapes; the robot becomes a point.
- Planning means finding a path for that point through free space.
- Building $\mathcal C_\text{obs}$ explicitly is only practical in low dimensions; sampling planners such as
  [RRT](../rrt/index.md) instead check collisions one configuration at a time.

<p class="kb-credit">Demo adapted from <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/ArmNavigation/arm_obstacle_navigation">PythonRobotics · ArmNavigation/arm_obstacle_navigation</a> by Atsushi Sakai and contributors (MIT License). The widget is a browser re-implementation.</p>

## Learn more

<!-- kb:resources -->
- :material-code-braces: [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics) <span class="kb-summary">· Atsushi Sakai and contributors · code · free</span><br><span class="kb-summary">Python sample code for robotics algorithms (MIT License). Many Kritikadhi lessons and widgets are adapted from it; each one links to the exact source folder.</span>

<!-- /kb:resources -->
