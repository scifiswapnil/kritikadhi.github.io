---
id: graph-based-slam
title: "Graph-based SLAM"
summary: "Write the robot's trajectory as a graph of poses linked by relative measurements, then solve one big least-squares problem. Loop closures pull the drifted path back into shape."
difficulty: advanced
status: draft
order: 50
prerequisites: ["slam", "scan-matching", "optimization-basics"]
also_in: []
tags: [slam, pose-graph, least-squares, gauss-newton, loop-closure, pythonrobotics]
resources: []
added: 2026-12-20
---

# Graph-based SLAM

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="advanced">●●●</span> advanced &nbsp;·&nbsp; **Before this:** [SLAM](../slam/index.md), [Scan matching: ICP and NDT](../scan-matching/index.md), [Optimization basics](../../../foundations/mathematics/optimization-basics/index.md) &nbsp;·&nbsp; **Leads to:** [Factor graphs and MAP estimation](../factor-graphs/index.md)</p>

<!-- /kb:meta -->

## The idea

Think of every robot pose as a **node**, and every relative measurement between two poses as a **spring**
between them:

- consecutive poses are joined by odometry springs ("I drove 1.5 m forward");
- when the robot recognises a place it has been before, a **loop-closure** spring joins the two far-apart poses
  ("this is the same spot I was at 30 poses ago", typically measured by [scan matching](../scan-matching/index.md)).

Odometry errors bend the chain. Loop closures say the ends should meet. Let the springs relax to the
lowest-energy shape and you get the best trajectory. The map comes for free by drawing each scan at its
optimised pose.

This is how nearly all modern SLAM systems work (Cartographer, ORB-SLAM's back end, GTSAM, g2o, slam_toolbox).

## The equation

Each edge $(i, j)$ with measured relative pose $\mathbf z_{ij}$ and information (inverse covariance) $\Omega_{ij}$ gives an error

$$
\mathbf e_{ij}(\mathbf x_i, \mathbf x_j) = \underbrace{\mathbf x_i^{-1} \oplus \mathbf x_j}_{\text{pose } j \text{ seen from pose } i} \ominus\ \mathbf z_{ij},
\qquad
\mathbf x^* = \arg\min_{\mathbf x} \sum_{(i,j)} \mathbf e_{ij}^\top\, \Omega_{ij}\, \mathbf e_{ij}
$$

Gauss-Newton linearises each error with Jacobians $A_{ij} = \partial\mathbf e_{ij}/\partial\mathbf x_i$, $B_{ij} = \partial\mathbf e_{ij}/\partial\mathbf x_j$ and solves

$$
H\,\Delta\mathbf x = -\mathbf b,\qquad
H = \sum J_{ij}^\top \Omega_{ij} J_{ij},\quad \mathbf b = \sum J_{ij}^\top \Omega_{ij}\, \mathbf e_{ij}
$$

## The equation in plain words

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| $\mathbf x_i = (x_i, y_i, \theta_i)$ | node | where the robot was at step $i$ |
| $\mathbf z_{ij}$ | edge measurement | how pose $j$ looked from pose $i$ (from odometry or a loop closure) |
| $\mathbf e_{ij}$ | edge error | how much the current guess disagrees with that measurement; the stretch of the spring |
| $\Omega_{ij}$ | information matrix | spring stiffness: confident measurements are stiff springs |
| $H,\ \mathbf b$ | normal equations | all springs added together; $H$ is sparse because each edge touches only two nodes |
| $\Delta\mathbf x$ | update | how far to move every pose to reduce the total stretch |

</div>

The first pose is anchored (otherwise the whole graph could slide freely). Because $H$ is sparse, real
solvers handle tens of thousands of poses in milliseconds.

## See it

The robot drives two laps of a square. Odometry heading noise bends its path (blue). Press **Optimise**:
loop closures (red) between the two laps pull everything back.

<div class="kb-widget" data-widget="pose-graph"></div>

## Worked example

1D version: three poses $x_0 = 0$ (anchored), $x_1$, $x_2$. Odometry says $x_1 - x_0 = 1.1$ and $x_2 - x_1 = 1.1$
(stiffness 1). A loop closure says $x_2 - x_0 = 2.0$ (stiffness 4). Minimise
$(x_1 - 1.1)^2 + (x_2 - x_1 - 1.1)^2 + 4(x_2 - 2.0)^2$. Setting both derivatives to zero gives
$x_2 = 2x_1$ and $5x_2 - x_1 = 9.1$, so $x_2 = 2.02$ and $x_1 = 1.01$. The stiff loop closure wins most of the argument, and
the odometry error is spread evenly over both edges.

## Try it yourself

1. Untick loop closures and optimise. Why does nothing change?
2. With loop closures, press "One Gauss-Newton step" repeatedly. How many steps until the error stops falling?
3. Raise heading noise to 8°. Does Gauss-Newton still converge? What would a wrong loop closure do?
4. Verify the worked example by solving the 2×2 linear system yourself.

## Key takeaways

- Graph SLAM separates the **front end** (making edges: odometry, scan matching, place recognition) from the **back end** (optimising the graph).
- The back end minimises a sum of squared, information-weighted edge errors with Gauss-Newton or Levenberg-Marquardt.
- Loop closures remove accumulated drift; a single false loop closure can wreck the map, so robust kernels are used in practice.
- Sparsity makes graph SLAM scale to large maps.

<p class="kb-credit">Algorithm adapted from <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/SLAM/GraphBasedSLAM">PythonRobotics · SLAM/GraphBasedSLAM</a> by Atsushi Sakai and contributors (MIT License). The widget is a browser re-implementation.</p>

!!! abstract "Go deeper in the SLAM Handbook"
    **Chapter 1, Factor Graphs for SLAM**, §1.4 (Gauss-Newton, Levenberg-Marquardt, Dogleg) and §1.5
    (sparsity), generalised here in [Factor graphs and MAP estimation](../factor-graphs/index.md).
    Wrong loop closures are tackled in **Chapter 3** ([Outliers and robust SLAM](../robust-slam/index.md)),
    pose-graph optimisation in a real lidar system in **Chapter 8**, §8.4.2, and solvers that can *prove*
    their answer is globally optimal in **Chapter 6**.
    [Open the book (PDF page 35)](https://github.com/SLAM-Handbook-contributors/slam-handbook-public-release/blob/main/main.pdf){ target="_blank" }

## Learn more

<!-- kb:resources -->
- :material-code-braces: [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics) <span class="kb-summary">· Atsushi Sakai and contributors · code · free</span><br><span class="kb-summary">Python sample code for robotics algorithms (MIT License). Many Kritikadhi lessons and widgets are adapted from it; each one links to the exact source folder.</span>
- :material-bookshelf: [SLAM Handbook: From Localization and Mapping to Spatial Intelligence](https://github.com/SLAM-Handbook-contributors/slam-handbook-public-release) <span class="kb-summary">· Carlone, Kim, Barfoot, Cremers, Dellaert (eds.), Cambridge University Press · book · free</span><br><span class="kb-summary">The community reference on SLAM, free as a PDF. Factor graphs, Lie groups, robustness, dense maps, visual/lidar/radar/inertial SLAM and spatial AI. Each SLAM lesson here names the chapter to read next.</span>
- :material-code-braces: [Awesome-SLAM](https://github.com/SilenceOverflow/Awesome-SLAM) <span class="kb-summary">· Youjie Xia and contributors · code · free</span><br><span class="kb-summary">Curated list of open-source SLAM systems (visual, visual-inertial, lidar, learning-based), datasets and tutorials on Lie groups, optimisation and calibration. Last updated 2021, so newer systems are missing.</span>

<!-- /kb:resources -->
