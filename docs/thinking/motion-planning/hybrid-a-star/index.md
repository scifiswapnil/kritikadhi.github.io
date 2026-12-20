---
id: hybrid-a-star
title: "Hybrid A* and state lattices"
summary: "Plan for a car the way a car can actually drive: search over (x, y, heading) using short arcs it can follow, forward and in reverse. Hybrid A* and state-lattice planners are how real vehicles park."
difficulty: advanced
status: draft
prerequisites: ["a-star-search", "dubins-and-reeds-shepp-paths", "bicycle-model"]
also_in: []
tags: [planning, car, nonholonomic, hybrid-a-star, state-lattice, parking, pythonrobotics]
resources: []
added: 2026-12-20
---

# Hybrid A\* and state lattices

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="advanced">●●●</span> advanced &nbsp;·&nbsp; **Before this:** [Grid search: BFS, Dijkstra and A*](../a-star-search/index.md), [Dubins and Reeds-Shepp paths](../dubins-and-reeds-shepp-paths/index.md), [Bicycle model](../../../acting/dynamics/bicycle-model/index.md)</p>

<!-- /kb:meta -->

## The idea

[Grid A\*](../a-star-search/index.md) happily asks a car to step sideways. A car can't: it can only move along
its heading and turn with a limited radius (it is *nonholonomic*). Planning must respect that.

**Hybrid A\*** (used by Stanford's DARPA Urban Challenge car) keeps A\*'s search but changes what a "move" is:

- From each node, simulate the [bicycle model](../../../acting/dynamics/bicycle-model/index.md) for a short arc with
  a few steering angles, forwards and backwards. Each arc ends at an exact, continuous pose.
- Bin poses into $(x, y, \theta)$ cells only to know when a region has already been explored; keep the exact pose for the path.
- Guide the search with a heuristic that knows about obstacles (2D distance to the goal around walls) and,
  in the full version, about turning (the [Reeds-Shepp](../dubins-and-reeds-shepp-paths/index.md) length).

A **state lattice** precomputes a fixed set of motion primitives that connect lattice points exactly (for
example every heading on a 16-direction grid), then searches that regular graph. **Model-predictive
trajectory generation** is how such primitives are computed: optimise a steering profile until the
simulated car lands exactly on the target pose.

## The equation

Motion primitives from the kinematic bicycle model (rear axle reference, wheelbase $L$), integrated over arc length $\Delta s$:

$$
\dot x = v\cos\theta,\qquad \dot y = v\sin\theta,\qquad \dot\theta = \frac{v}{L}\tan\delta,
\qquad \delta \in \{-\delta_{\max}, -\tfrac{\delta_{\max}}{2}, 0, \tfrac{\delta_{\max}}{2}, \delta_{\max}\},\ v = \pm 1
$$

Cost and priority:

$$
g' = g + \Delta s \cdot
\begin{cases} 1 & \text{forward} \\ k_\text{rev} & \text{reverse} \end{cases}
+ k_\text{switch}[\text{direction changed}] + k_\delta |\delta|,
\qquad f = g' + h(x, y)
$$

## The equation in plain words

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| $(x, y, \theta)$ | pose | where the rear axle is and which way the car points |
| $\delta$ | steering angle | how far the front wheels are turned; a handful of choices per step |
| $v = \pm 1$ | direction | drive forward or reverse |
| $\tan\delta / L$ | curvature | how sharply that steering turns the car |
| $k_\text{rev},\ k_\text{switch}$ | penalties | reversing and changing gear are allowed but discouraged |
| $h(x, y)$ | heuristic | distance to the goal around obstacles, computed once with Dijkstra |

</div>

## See it

Violet arcs are explored motion primitives. The final path is blue when driving forward and orange in reverse,
with the car's outline every other step.

<div class="kb-widget" data-widget="hybrid-astar"></div>

Where do lattice primitives come from? Model-predictive trajectory generation: give the car a curvature
profile $\kappa(s)$ (a quadratic through three knots), simulate it, and adjust the knots and the length with
Newton steps until the end pose hits the target exactly. Repeat for a grid of end poses and you have a state lattice.

<div class="kb-widget" data-widget="mptg"></div>

## Worked example

$L = 2.5$ m, $\delta_{\max} = 33°$: $\tan 33° = 0.65$, so the tightest turning radius is $R = L / \tan\delta = 3.85$ m.
One 1.2 m arc at full lock turns the car by $1.2 / 3.85 = 0.31$ rad $= 18°$. With 24 heading bins of 15°, one
arc usually lands in the next heading bin, which is why the arc length and bin size have to be chosen together.

## Try it yourself

1. Parallel parking: count the reverse arcs. Raise the reverse cost to 10. What does the planner do instead?
2. Lower max steering to 15°. Which scenario becomes impossible, and why?
3. U-turn in a corridor: compare the corridor width with twice the turning radius. Why is a three-point turn needed?
4. In the trajectory generator, turn the target heading to 90° while keeping it close. When does Newton fail to converge, and why?
5. Why does Hybrid A\* need a final "analytic expansion" (a Reeds-Shepp shot to the goal) in practice?

## Key takeaways

- Hybrid A\* searches over continuous poses reached by kinematically feasible arcs, binned into cells for pruning.
- Forward and reverse primitives, with penalties, give realistic parking manoeuvres.
- A good heuristic combines obstacle-aware distance with turning constraints.
- State lattices precompute exact primitives on a regular grid; model-predictive trajectory generation builds them.

<p class="kb-credit">Covers PythonRobotics <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/PathPlanning/HybridAStar">HybridAStar</a>, <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/PathPlanning/StateLatticePlanner">StateLatticePlanner</a> and <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/PathPlanning/ModelPredictiveTrajectoryGenerator">ModelPredictiveTrajectoryGenerator</a> by Atsushi Sakai and contributors (MIT License). The Hybrid A* widget is a simplified browser re-implementation (no analytic expansion); the trajectory generator widget re-implements the model-predictive generator.</p>

## Learn more

<!-- kb:resources -->
- :material-code-braces: [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics) <span class="kb-summary">· Atsushi Sakai and contributors · code · free</span><br><span class="kb-summary">Python sample code for robotics algorithms (MIT License). Many Kritikadhi lessons and widgets are adapted from it; each one links to the exact source folder.</span>

<!-- /kb:resources -->
