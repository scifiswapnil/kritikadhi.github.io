---
id: poses-on-manifolds
title: "Poses on manifolds: Lie groups for SLAM"
summary: "Rotations and poses are not ordinary vectors, so SLAM optimises and stores uncertainty in a small tangent space and maps back with exp. That is why pose uncertainty looks like a banana, not an ellipse."
difficulty: advanced
status: draft
order: 70
prerequisites: ["rotations-and-transforms", "factor-graphs"]
also_in: []
tags: [slam, lie-groups, se2, se3, manifold, uncertainty, retraction, slam-handbook]
resources: []
added: 2026-12-20
---

# Poses on manifolds: Lie groups for SLAM

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="advanced">●●●</span> advanced &nbsp;·&nbsp; **Before this:** [Rotations and transforms](../../../foundations/mathematics/rotations-and-transforms/index.md), [Factor graphs and MAP estimation](../factor-graphs/index.md) &nbsp;·&nbsp; **Leads to:** [Visual SLAM and bundle adjustment](../visual-slam/index.md), [IMU preintegration and visual-inertial odometry](../imu-preintegration/index.md)</p>

<!-- /kb:meta -->

## The idea

A position is a vector: add two and you get another position. A heading is not quite: 350° + 20° is
10°, not 370°. A 3D rotation is worse still: nine numbers in a matrix that must stay orthonormal, or
three angles that hit gimbal lock. A pose (rotation plus translation) inherits all of that.

SLAM handles this with **Lie groups**. Rotations form the group SO(3), poses form SE(2) or SE(3).
Each group is a smooth curved surface (a *manifold*), and at every point it has a flat **tangent space**
where ordinary vector maths works. Two maps connect them:

- $\exp$: take a small vector $\boldsymbol\xi$ ("turn a bit, move a bit") and turn it into a proper pose;
- $\log$: take a pose and get back the small vector that would produce it.

Optimisers then never touch the pose numbers directly. Each step solves for a small $\boldsymbol\xi$ in
the tangent space and applies it with $\exp$, so the result is always a valid pose. Uncertainty is stored
the same way: a Gaussian on $\boldsymbol\xi$, wrapped onto the pose with $\exp$. Because heading error
swings the position along an arc, that wrapped Gaussian is curved: the famous **banana**.

## The equation

$$
\mathbf T = \bar{\mathbf T}\,\exp\!\big(\boldsymbol\xi^\wedge\big),\qquad \boldsymbol\xi \sim \mathcal N(\mathbf 0, \Sigma)
$$

and every optimisation step updates by retraction instead of addition:

$$
\mathbf T \leftarrow \mathbf T\,\exp\!\big(\boldsymbol\delta^\wedge\big),\qquad
\boldsymbol\delta = \arg\min_{\boldsymbol\delta} \sum_k \big\lVert \mathbf e_k(\mathbf T \exp(\boldsymbol\delta^\wedge)) \big\rVert^2_{\Sigma_k}
$$

For SE(2), with $\boldsymbol\xi = (\rho_x, \rho_y, \theta)$, $\exp$ gives heading $\theta$ and translation
$V(\theta)\,\boldsymbol\rho$, where $V(\theta) = \frac{1}{\theta}\begin{bmatrix} \sin\theta & -(1-\cos\theta) \\ 1-\cos\theta & \sin\theta \end{bmatrix}$.

## The equation in plain words

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| $\bar{\mathbf T}$ | mean pose | the best guess, kept as a proper rotation plus translation |
| $\boldsymbol\xi$ | tangent vector | a small "turn this much, slide this much" nudge, 3 numbers in 2D, 6 in 3D |
| $(\cdot)^\wedge$, $\exp$ | hat and exponential map | turn the nudge into a real pose change, following a circular arc |
| $\Sigma$ | covariance in the tangent space | uncertainty about the nudge, a plain Gaussian |
| $\boldsymbol\delta$ | step | what Gauss-Newton solves for each iteration, always applied through $\exp$ |

</div>

Do all the linear algebra in the small flat space, then step back onto the curved one. Poses stay valid,
Jacobians stay small, and uncertainty bends the way the robot actually moves.

## See it

The robot drives straight ahead in small steps, each with a little random heading error. Grey dots are
700 simulated end poses. Amber is the best ellipse you can fit treating $(x, y, \theta)$ as plain numbers.
Violet is a Gaussian in the tangent space, mapped through $\exp$.

<div class="kb-widget" data-widget="se2-banana"></div>

## Worked example

Start at the origin facing $+x$ and apply $\boldsymbol\xi = (\rho_x, \rho_y, \theta) = (1, 0, \pi/2)$.
Naive addition would put you at $(1, 0)$ facing up. The exponential map follows the arc instead:
$V(\pi/2) = \frac{2}{\pi}\begin{bmatrix} 1 & -1 \\ 1 & 1 \end{bmatrix}$, so the translation is
$\frac{2}{\pi}(1, 1) \approx (0.64, 0.64)$, facing $+y$. That is a quarter circle of length 1, which is
exactly what a robot does if it drives 1 m while turning 90° at a constant rate.

## Try it yourself

1. Set heading noise to 0.5°. Do the two models agree? Why is the flat Gaussian fine for small rotation errors?
2. Push heading noise to 8° with 40 steps. Where does the flat model put its mean, and is there a single sample there?
3. Compare the areas. Which model would a planner rather trust for collision checking?
4. Compute $\exp$ of $(1, 0, \theta)$ for $\theta \to 0$ and check you get $(1, 0)$.

## Key takeaways

- Rotations and poses live on curved manifolds (SO(3), SE(3)); you cannot add them like vectors.
- Optimisers work on a minimal tangent vector and apply it with exp (a retraction), which keeps poses valid and Jacobians small.
- Uncertainty is best expressed as a Gaussian in the tangent space; mapped back, it bends into a banana when heading is uncertain.
- The same machinery extends to continuous-time trajectories (splines and Gaussian processes on Lie groups), used for rolling-shutter cameras and spinning lidars.

!!! abstract "Go deeper in the SLAM Handbook"
    **Chapter 2, Advanced State Variable Representations** (Barfoot, Dellaert, Kaess, Blanco-Claraco).
    §2.1 covers rotations, matrix Lie groups, optimisation on manifolds and uncertainty on Lie groups;
    §2.2 goes on to continuous-time trajectories with splines and Gaussian processes.
    [Open the book (PDF page 69)](https://github.com/SLAM-Handbook-contributors/slam-handbook-public-release/blob/main/main.pdf){ target="_blank" }

## Learn more

<!-- kb:resources -->
- :material-bookshelf: [SLAM Handbook: From Localization and Mapping to Spatial Intelligence](https://github.com/SLAM-Handbook-contributors/slam-handbook-public-release) <span class="kb-summary">· Carlone, Kim, Barfoot, Cremers, Dellaert (eds.), Cambridge University Press · book · free</span><br><span class="kb-summary">The community reference on SLAM, free as a PDF. Factor graphs, Lie groups, robustness, dense maps, visual/lidar/radar/inertial SLAM and spatial AI. Each SLAM lesson here names the chapter to read next.</span>
- :material-code-braces: [Awesome-SLAM](https://github.com/SilenceOverflow/Awesome-SLAM) <span class="kb-summary">· Youjie Xia and contributors · code · free</span><br><span class="kb-summary">Curated list of open-source SLAM systems (visual, visual-inertial, lidar, learning-based), datasets and tutorials on Lie groups, optimisation and calibration. Last updated 2021, so newer systems are missing.</span>
- :material-file-document-outline: [A micro Lie theory for state estimation in robotics](https://arxiv.org/abs/1812.01537) <span class="kb-summary">· Joan Solà, Jérémie Deray and Dinesh Atchuthan · paper · free</span><br><span class="kb-summary">The short, practical guide to SO(3), SE(3), exp/log maps and Jacobians on manifolds.</span>

<!-- /kb:resources -->
