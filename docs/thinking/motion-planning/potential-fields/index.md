---
id: potential-fields
title: "Potential fields, bug algorithms and particle swarms"
summary: "Three simple ways to move toward a goal without a full plan: roll downhill on an attractive-repulsive landscape, follow walls with a bug algorithm, or let a swarm of particles search for low cost."
difficulty: beginner
status: draft
prerequisites: ["configuration-space"]
also_in: []
tags: [planning, reactive, potential-field, bug-algorithm, pso, optimisation, pythonrobotics]
resources: []
added: 2026-12-20
---

# Potential fields, bug algorithms and particle swarms

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="beginner">●○○</span> beginner &nbsp;·&nbsp; **Before this:** [Configuration space](../configuration-space/index.md)</p>

<!-- /kb:meta -->

## The idea

Sometimes you don't want a search at all, just a rule for the next step.

**Potential field.** Imagine the floor as a landscape: the goal sits in a valley, every obstacle is a hill.
Put a ball at the start and let it roll. Attraction pulls it to the goal, repulsion pushes it away from
obstacles. Cheap and smooth, but a ball can get stuck in a hollow that isn't the goal: a **local minimum**.

**Bug algorithms** are what an ant does. *Bug 2*: walk the straight line (the m-line) toward the goal; when
you hit an obstacle, follow its boundary until you cross the m-line again closer to the goal, then leave.
Needs only a touch sensor and your position, and is guaranteed to reach the goal if a path exists.

**Particle swarm optimisation (PSO)** treats planning as a search for low cost. Many particles fly around;
each is pulled toward the best place *it* has seen and the best place *any* particle has seen. A general
optimiser, it can also get trapped.

## The equation

$$
U(\mathbf q) = \underbrace{\tfrac12\,\zeta\,\lVert \mathbf q - \mathbf q_\text{goal}\rVert^2}_{U_\text{att}}
+ \sum_{\text{obstacles}} \underbrace{\tfrac12\,\eta \left(\frac{1}{\rho(\mathbf q)} - \frac{1}{\rho_0}\right)^{2}}_{U_\text{rep},\ \text{only if } \rho \le \rho_0},
\qquad
\mathbf q_{k+1} = \mathbf q_k - \alpha\,\frac{\nabla U}{\lVert \nabla U\rVert}
$$

PSO velocity and position update for particle $i$:

$$
\mathbf v_i \leftarrow \omega\,\mathbf v_i + c_1 r_1 (\mathbf p_i - \mathbf x_i) + c_2 r_2 (\mathbf g - \mathbf x_i),\qquad
\mathbf x_i \leftarrow \mathbf x_i + \mathbf v_i
$$

## The equation in plain words

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| $U_\text{att}$ | attractive potential | a bowl centred on the goal; steeper with bigger $\zeta$ |
| $U_\text{rep}$ | repulsive potential | a hill around each obstacle that only exists within $\rho_0$ of it |
| $\rho(\mathbf q)$ | distance to obstacle | how close the robot is to the nearest surface |
| $-\nabla U$ | negative gradient | the downhill direction: where the ball rolls |
| $\mathbf p_i,\ \mathbf g$ | personal and global best | the best spot this particle found, and the best any particle found |
| $\omega,\ c_1,\ c_2$ | PSO weights | momentum, "trust myself", "trust the swarm" |

</div>

## See it

<div class="kb-widget" data-widget="potential-field"></div>

## Worked example

Robot at $(5, 0)$, goal at $(19, 0)$, $\zeta = 1$: $\nabla U_\text{att} = (5 - 19, 0) = (-14, 0)$, so it is pushed in $+x$.
An obstacle surface 1 m ahead with $\rho_0 = 2$, $\eta = 60$: $\partial U_\text{rep}/\partial\rho = -\eta(1/\rho - 1/\rho_0)/\rho^2 = -60 \times 0.5 = -30$.
The repulsion (30) beats the attraction (14) at this distance, so the robot is pushed back. Where they balance
side to side as well, it stops: that is a local minimum.

## Try it yourself

1. Pick "U-shaped trap" with gradient descent. Where does the robot stop and why?
2. Switch to Bug 2 in the same trap. Why does it always escape?
3. Raise $\rho_0$ to 5 m on "scattered". The path gets very cautious. What is the trade-off?
4. Run the particle swarm in the trap several times. Does it escape? What would help (more particles, more momentum)?

## Key takeaways

- Potential fields give smooth, reactive motion but suffer from local minima (and oscillation in narrow gaps).
- Bug algorithms need almost no sensing or map and are complete, but paths can be long.
- PSO is a general derivative-free optimiser: useful, but no guarantee of escaping traps.
- These methods are often used as local layers under a global planner.

<p class="kb-credit">Covers PythonRobotics <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/PathPlanning/PotentialFieldPlanning">PotentialFieldPlanning</a>, <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/PathPlanning/BugPlanning">BugPlanning</a> and <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/PathPlanning/ParticleSwarmOptimization">ParticleSwarmOptimization</a> by Atsushi Sakai and contributors (MIT License). The widget is a browser re-implementation.</p>

## Learn more

<!-- kb:resources -->
- :material-code-braces: [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics) <span class="kb-summary">· Atsushi Sakai and contributors · code · free</span><br><span class="kb-summary">Python sample code for robotics algorithms (MIT License). Many Kritikadhi lessons and widgets are adapted from it; each one links to the exact source folder.</span>

<!-- /kb:resources -->
