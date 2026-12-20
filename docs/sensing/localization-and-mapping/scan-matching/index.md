---
id: scan-matching
title: "Scan matching: ICP and NDT"
summary: "Find the rotation and translation that lay one lidar scan on top of another. ICP pairs up nearest points and solves in closed form; NDT matches points to Gaussians fitted per grid cell."
difficulty: intermediate
status: draft
order: 20
prerequisites: ["rotations-and-transforms", "lidar-and-radar"]
also_in: []
tags: [lidar, registration, icp, ndt, odometry, pythonrobotics]
resources: []
added: 2026-12-20
---

# Scan matching: ICP and NDT

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="intermediate">●●○</span> intermediate &nbsp;·&nbsp; **Before this:** [Rotations and transforms](../../../foundations/mathematics/rotations-and-transforms/index.md), [Lidar and radar](../../sensors/lidar-and-radar/index.md) &nbsp;·&nbsp; **Leads to:** [Graph-based SLAM](../graph-based-slam/index.md), [Loop closure and place recognition](../loop-closure/index.md)</p>

<!-- /kb:meta -->

## The idea

Take two lidar scans a moment apart. They show the same walls, slightly rotated and shifted because the
robot moved. If you can find the motion that lays one scan on top of the other, you have measured the
robot's motion **from the environment itself**: lidar odometry, loop closure checks, and map alignment all
reduce to this.

**ICP (iterative closest point):** guess that each point's partner is the nearest point in the other scan.
With those pairs fixed, the best rotation and translation has a closed-form answer. Apply it, re-pair,
repeat. Simple and precise, but it needs a decent starting guess or it locks onto the wrong pairs.

**NDT (normal distributions transform):** chop the reference scan into grid cells and fit a Gaussian (mean
and covariance) to the points in each. Then slide the new scan to maximise how likely its points are under
those Gaussians. Smooth, no explicit pairing, and faster on big clouds.

## The equation

ICP minimises the paired distance:

$$
(R^*, \mathbf t^*) = \arg\min_{R,\mathbf t} \sum_i \lVert R\,\mathbf p_i + \mathbf t - \mathbf q_i \rVert^2
$$

Solution: centre both sets ($\bar{\mathbf p}, \bar{\mathbf q}$), form $W = \sum_i (\mathbf p_i - \bar{\mathbf p})(\mathbf q_i - \bar{\mathbf q})^\top = U \Sigma V^\top$, then

$$
R^* = V U^\top,\qquad \mathbf t^* = \bar{\mathbf q} - R^*\bar{\mathbf p}
$$

NDT instead maximises $\displaystyle\sum_i \exp\!\left(-\tfrac12 (\mathbf p'_i - \boldsymbol\mu_c)^\top \Sigma_c^{-1} (\mathbf p'_i - \boldsymbol\mu_c)\right)$ where $\mathbf p'_i = R\mathbf p_i + \mathbf t$ falls in cell $c$.

## The equation in plain words

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| $\mathbf p_i,\ \mathbf q_i$ | paired points | a point in the new scan and its nearest neighbour in the reference |
| $R,\ \mathbf t$ | rigid transform | the rotation and shift we are looking for |
| $\bar{\mathbf p},\ \bar{\mathbf q}$ | centroids | the middle of each point set; matching them gives the shift |
| $W = U\Sigma V^\top$ | cross-covariance and its SVD | which way the two clouds are turned relative to each other |
| $\boldsymbol\mu_c,\ \Sigma_c$ | NDT cell Gaussian | the mean and spread of reference points in cell $c$; a wall gives a long thin ellipse |

</div>

In 2D the SVD answer collapses to one angle:
$\theta^* = \operatorname{atan2}\!\big(\sum (a_x b_y - a_y b_x),\ \sum (a_x b_x + a_y b_y)\big)$ for centred points $\mathbf a, \mathbf b$.
That is what the widget uses.

## See it

Black is the reference scan, blue the new scan. Step through ICP and watch the error curve on the right.

<div class="kb-widget" data-widget="icp-matching"></div>

## Worked example

Two pairs: $\mathbf p = \{(1,0), (-1,0)\}$, $\mathbf q = \{(0,1), (0,-1)\}$ (a 90° turn). Centroids are both zero.
$\sum(a_x b_y - a_y b_x) = 1\cdot1 + (-1)(-1) = 2$ and $\sum(a_x b_x + a_y b_y) = 0$, so $\theta^* = \operatorname{atan2}(2, 0) = 90°$ and $\mathbf t^* = 0$. Correct in one step, because the pairs were right.

## Try it yourself

1. Start at 25° and run to convergence. How many iterations? Now try 60°. What goes wrong?
2. Add 0.3 m of noise. Does ICP still converge? What is the final RMS error close to?
3. Tick "Show NDT cells". Which cells have thin ellipses, and why are those the useful ones for alignment?
4. A long featureless corridor: why can neither method tell how far along the corridor you moved?

## Key takeaways

- Scan matching estimates the rigid motion between two scans; it is the basis of lidar odometry.
- ICP alternates nearest-neighbour pairing with a closed-form SVD solve. It needs a good initial guess.
- NDT replaces points with per-cell Gaussians and optimises a smooth score.
- Matched scans become the edges of a [pose graph](../graph-based-slam/index.md).

<p class="kb-credit">Covers PythonRobotics <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/SLAM/ICPMatching">SLAM/ICPMatching</a> and <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/Mapping/ndt_map">Mapping/ndt_map</a> by Atsushi Sakai and contributors (MIT License). The widget is a browser re-implementation.</p>

!!! abstract "Go deeper in the SLAM Handbook"
    **Chapter 8, LiDAR SLAM** (Behley, Fallon, Zhao, Kim, Zhang, Zhang, Kim). §8.2 covers scan registration
    and the parts of a lidar odometry system (point-to-plane ICP, feature-based registration, deskewing),
    §8.3 lidar place recognition (e.g. Scan Context) for loop closures, and §8.4 a full lidar SLAM system.
    Radar, with its own registration tricks, is **Chapter 9**.
    [Open the book (PDF page 240)](https://github.com/SLAM-Handbook-contributors/slam-handbook-public-release/blob/main/main.pdf){ target="_blank" }

## Learn more

<!-- kb:resources -->
- :material-code-braces: [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics) <span class="kb-summary">· Atsushi Sakai and contributors · code · free</span><br><span class="kb-summary">Python sample code for robotics algorithms (MIT License). Many Kritikadhi lessons and widgets are adapted from it; each one links to the exact source folder.</span>
- :material-bookshelf: [SLAM Handbook: From Localization and Mapping to Spatial Intelligence](https://github.com/SLAM-Handbook-contributors/slam-handbook-public-release) <span class="kb-summary">· Carlone, Kim, Barfoot, Cremers, Dellaert (eds.), Cambridge University Press · book · free</span><br><span class="kb-summary">The community reference on SLAM, free as a PDF. Factor graphs, Lie groups, robustness, dense maps, visual/lidar/radar/inertial SLAM and spatial AI. Each SLAM lesson here names the chapter to read next.</span>
- :material-code-braces: [Awesome-SLAM](https://github.com/SilenceOverflow/Awesome-SLAM) <span class="kb-summary">· Youjie Xia and contributors · code · free</span><br><span class="kb-summary">Curated list of open-source SLAM systems (visual, visual-inertial, lidar, learning-based), datasets and tutorials on Lie groups, optimisation and calibration. Last updated 2021, so newer systems are missing.</span>

<!-- /kb:resources -->
