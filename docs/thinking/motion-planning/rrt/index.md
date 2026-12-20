---
id: rrt
title: "RRT and RRT*"
summary: "Grow a tree of random collision-free branches from the start until one reaches the goal. RRT finds a path fast; RRT* keeps rewiring the tree so the path approaches the shortest one."
difficulty: intermediate
status: draft
prerequisites: ["configuration-space"]
also_in: []
tags: [planning, sampling, rrt, rrt-star, informed-rrt, pythonrobotics]
resources: []
added: 2026-12-20
---

# RRT and RRT\*

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="intermediate">●●○</span> intermediate &nbsp;·&nbsp; **Before this:** [Configuration space](../configuration-space/index.md)</p>

<!-- /kb:meta -->

## The idea

Grids explode in high dimensions: a 7-joint arm at 100 steps per joint has $10^{14}$ cells. Sampling
planners skip the grid. They only ever ask "is *this one* configuration free?", which is cheap.

**RRT (rapidly-exploring random tree):** pick a random point. Find the nearest node in the tree. Take one
step of length $\eta$ toward the random point. If that step is collision-free, add it. Repeat. Random points
fall mostly in big unexplored regions, so the tree is pulled outward fast, like frost spreading on glass.

**RRT\*** adds two steps so the tree keeps improving: connect the new node to whichever nearby node gives
it the **cheapest** path from the start, then **rewire** nearby nodes through the new one if that makes them
cheaper. With more samples its path converges to the optimum.

**Informed RRT\*:** once a path of cost $c_\text{best}$ exists, any better path must stay inside an ellipse
with the start and goal as foci, so only sample there. *Batch informed RRT\** samples in batches and searches
them in order of promise. Variants swap the straight-line step for a vehicle model: RRT with
[Dubins or Reeds-Shepp](../dubins-and-reeds-shepp-paths/index.md) steering, closed-loop RRT\* (simulate a
controller), or LQR-RRT\* (steer with an [LQR](../../../acting/control/lqr/index.md) controller).

## The equation

$$
\mathbf x_\text{new} = \mathbf x_\text{near} + \min\!\big(\eta,\ \lVert \mathbf x_\text{rand} - \mathbf x_\text{near} \rVert\big)\,
\frac{\mathbf x_\text{rand} - \mathbf x_\text{near}}{\lVert \mathbf x_\text{rand} - \mathbf x_\text{near} \rVert}
$$

RRT\* neighbourhood and rewiring:

$$
r_n = \min\!\left\{ \gamma \left(\frac{\log n}{n}\right)^{1/d},\ \eta' \right\},\qquad
\text{parent}(\mathbf x_\text{new}) = \arg\min_{\mathbf x \in \mathcal N} \big(c(\mathbf x) + \lVert \mathbf x - \mathbf x_\text{new}\rVert\big)
$$

Informed sampling region: $\{\, \mathbf x : \lVert \mathbf x - \mathbf x_\text{start}\rVert + \lVert \mathbf x - \mathbf x_\text{goal}\rVert \le c_\text{best} \,\}$.

## The equation in plain words

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| $\mathbf x_\text{rand}$ | random sample | a random spot to grow toward |
| $\mathbf x_\text{near}$ | nearest node | the closest point already in the tree |
| $\eta$ | step size | how far one branch grows per sample |
| $r_n$ | rewiring radius | how far RRT\* looks for better parents; shrinks slowly as the tree fills up |
| $c(\mathbf x)$ | cost-to-come | path length from the start to node $\mathbf x$ through the tree |
| $c_\text{best}$ | best path so far | defines the ellipse Informed RRT\* samples from |

</div>

## See it

<div class="kb-widget" data-widget="rrt"></div>

**Same tree, different edges.** The variants below change only how two nodes are joined (the *steer* step) or
how samples are used: Dubins curves for a forward-only car, LQR-controller paths (the PythonRobotics LQR
planner as the steer function), a closed-loop check that simulates a pure-pursuit car on each candidate path,
and batch informed sampling, which grows a graph from batches of samples that shrink into the informed ellipse.

<div class="kb-widget" data-widget="rrt-steering"></div>

**High-dimensional: a 7-joint arm.** The same RRT\* works in joint space, where a node is a vector of seven
angles. Each edge is checked by sampling the arm's links against the obstacles. The PythonRobotics version is a
3D arm; this one is planar so it fits on screen.

<div class="kb-widget" data-widget="arm-rrt"></div>

## Worked example

Tree node at $(2, 2)$, random sample at $(6, 5)$, $\eta = 1$. Direction $(4, 3)/5 = (0.8, 0.6)$, so
$\mathbf x_\text{new} = (2.8, 2.6)$. With RRT\*, if another node at $(2.5, 3.2)$ has cost 3.0 and the first has cost
3.5, the new node's candidate costs are $3.5 + 1 = 4.5$ and $3.0 + \lVert(0.3, -0.6)\rVert = 3.67$, so it attaches to the second.

## Try it yourself

1. Run plain RRT a few times ("Grow tree" re-seeds). How much does the path length vary?
2. Run RRT\* with 3000 samples. How close does it get to the straight-line distance?
3. Compare RRT\* and Informed RRT\* at 1500 samples. Where does Informed RRT\* stop wasting samples?
4. Set goal bias to 0.5. What happens with obstacles in the way, and why is a little bias good but a lot bad?

## Key takeaways

- Sampling planners only need a collision checker, so they scale to high-dimensional C-spaces.
- RRT is probabilistically complete and fast but its paths are jagged and far from optimal.
- RRT\* chooses parents and rewires, giving asymptotically optimal paths.
- Informed and batch-informed variants focus samples once a solution exists; kinodynamic variants use real vehicle steering.

<p class="kb-credit">Covers PythonRobotics <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/PathPlanning/RRT">RRT</a>, <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/PathPlanning/RRTStar">RRTStar</a>, <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/PathPlanning/InformedRRTStar">InformedRRTStar</a>, <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/PathPlanning/BatchInformedRRTStar">BatchInformedRRTStar</a>, <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/PathPlanning/RRTDubins">RRTDubins</a>, <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/PathPlanning/RRTStarDubins">RRTStarDubins</a>, <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/PathPlanning/RRTStarReedsShepp">RRTStarReedsShepp</a>, <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/PathPlanning/ClosedLoopRRTStar">ClosedLoopRRTStar</a>, <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/PathPlanning/LQRRRTStar">LQRRRTStar</a> and <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/ArmNavigation/rrt_star_seven_joint_arm_control">rrt_star_seven_joint_arm_control</a> by Atsushi Sakai and contributors (MIT License). The widgets are browser re-implementations.</p>

## Learn more

<!-- kb:resources -->
- :material-code-braces: [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics) <span class="kb-summary">· Atsushi Sakai and contributors · code · free</span><br><span class="kb-summary">Python sample code for robotics algorithms (MIT License). Many Kritikadhi lessons and widgets are adapted from it; each one links to the exact source folder.</span>

<!-- /kb:resources -->
