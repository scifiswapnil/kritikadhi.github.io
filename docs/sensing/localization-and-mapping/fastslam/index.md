---
id: fastslam
title: "FastSLAM"
summary: "SLAM with particles: each particle guesses the robot's path and, given that path, maps every landmark with its own tiny EKF. Scales far better than one giant EKF."
difficulty: advanced
status: draft
order: 40
prerequisites: ["slam", "particle-filter"]
also_in: []
tags: [slam, particle-filter, rao-blackwellization, pythonrobotics]
resources: []
added: 2026-12-20
---

# FastSLAM

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="advanced">●●●</span> advanced &nbsp;·&nbsp; **Before this:** [SLAM](../slam/index.md), [Particle filter](../../state-estimation/particle-filter/index.md)</p>

<!-- /kb:meta -->

## The idea

[EKF SLAM](../slam/index.md) is slow because every landmark is correlated with every other one through the
robot's uncertain pose. But here is a neat fact: **if you knew the robot's exact path, the landmarks would
be independent of each other.** Each could be estimated on its own with a 2×2 filter.

FastSLAM exploits this. A [particle filter](../../state-estimation/particle-filter/index.md) guesses the path
(each particle is one possible path), and *inside each particle* every landmark gets its own small EKF,
computed as if that particle's path were true. Particles whose maps explain the measurements well survive.

- **FastSLAM 1.0** samples each particle's new pose from the motion model only, then weights it.
- **FastSLAM 2.0** also uses the current measurement when sampling the pose (a better *proposal*), so far
  fewer particles are wasted. It needs a few more Jacobians but works with tens instead of hundreds of particles.

## The equation

The factorisation (Rao-Blackwellisation) that makes it work:

$$
p(\mathbf x_{1:k}, \mathbf m \mid \mathbf z_{1:k}, \mathbf u_{1:k}) =
\underbrace{p(\mathbf x_{1:k} \mid \mathbf z_{1:k}, \mathbf u_{1:k})}_{\text{particles}}\;
\prod_{j=1}^{N} \underbrace{p(\mathbf m_j \mid \mathbf x_{1:k}, \mathbf z_{1:k})}_{\text{one 2×2 EKF each}}
$$

Per particle, per observed landmark $j$ (FastSLAM 1.0):

$$
S = H\Sigma_j H^\top + Q,\quad K = \Sigma_j H^\top S^{-1},\quad
\boldsymbol\mu_j \leftarrow \boldsymbol\mu_j + K(\mathbf z - \hat{\mathbf z}),\quad
w \leftarrow w \cdot \mathcal N(\mathbf z;\ \hat{\mathbf z},\ S)
$$

## The equation in plain words

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| $p(\mathbf x_{1:k} \mid \dots)$ | path posterior | the particle cloud: each particle is a whole guessed trajectory |
| $p(\mathbf m_j \mid \mathbf x_{1:k}, \dots)$ | landmark posterior | given that trajectory, where landmark $j$ is; a small Gaussian |
| $\boldsymbol\mu_j,\ \Sigma_j$ | landmark EKF | the particle's own estimate of landmark $j$ and its uncertainty |
| $S$ | innovation covariance | how spread out we expect the measurement to be |
| $\mathcal N(\mathbf z;\ \hat{\mathbf z}, S)$ | weight | how well this particle's map predicts what the sensor saw |

</div>

Cost per step is (particles) × (landmarks seen), instead of (all landmarks)², and with tree-shared maps it
becomes logarithmic in map size.

## See it

Each violet dot is a particle with its own path history (faint lines). Green ellipses are the map of the
current best particle.

Switch the algorithm to FastSLAM 2.0 to sample each pose from a proposal that already includes the measurement.

<div class="kb-widget" data-widget="fastslam"></div>

## Worked example

100 particles, 1000 landmarks, 5 visible per step. FastSLAM: $100 \times 5 = 500$ tiny 2×2 updates per step.
EKF SLAM: one update over a $2003 \times 2003$ covariance, about $4 \times 10^6$ entries, per observation.

## Try it yourself

1. Set particles to 1. That is just odometry plus mapping. How does the map look after a lap?
2. Raise to 100. How quickly does the best particle's path match the truth?
3. Increase odometry noise. Watch path histories collapse at resampling: this is "particle depletion" of old path hypotheses.
4. Set 5 particles and compare FastSLAM 1.0 with 2.0. Which keeps the best particle closer to the truth, and why does it resample less often?

## Key takeaways

- Given the robot's path, landmarks are independent, so each can have its own small EKF.
- FastSLAM samples paths with particles and keeps a separate map per particle.
- 2.0 improves the proposal by using the measurement, needing fewer particles.
- The same idea with occupancy grids instead of landmarks is the core of GMapping.

<p class="kb-credit">Covers PythonRobotics <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/SLAM/FastSLAM1">SLAM/FastSLAM1</a> and <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/SLAM/FastSLAM2">SLAM/FastSLAM2</a> by Atsushi Sakai and contributors (MIT License). The widget is a browser re-implementation of both versions.</p>

!!! abstract "Go deeper in the SLAM Handbook"
    The handbook's **Part I Prelude**, §I.4 (Past, Present and Future of SLAM), places filter-based methods
    such as EKF SLAM and FastSLAM in the history of the field and explains why most modern systems moved
    to factor-graph smoothing ([Factor graphs and MAP estimation](../factor-graphs/index.md)).
    [Open the book (PDF page 29)](https://github.com/SLAM-Handbook-contributors/slam-handbook-public-release/blob/main/main.pdf){ target="_blank" }

## Learn more

<!-- kb:resources -->
- :material-code-braces: [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics) <span class="kb-summary">· Atsushi Sakai and contributors · code · free</span><br><span class="kb-summary">Python sample code for robotics algorithms (MIT License). Many Kritikadhi lessons and widgets are adapted from it; each one links to the exact source folder.</span>
- :material-bookshelf: [SLAM Handbook: From Localization and Mapping to Spatial Intelligence](https://github.com/SLAM-Handbook-contributors/slam-handbook-public-release) <span class="kb-summary">· Carlone, Kim, Barfoot, Cremers, Dellaert (eds.), Cambridge University Press · book · free</span><br><span class="kb-summary">The community reference on SLAM, free as a PDF. Factor graphs, Lie groups, robustness, dense maps, visual/lidar/radar/inertial SLAM and spatial AI. Each SLAM lesson here names the chapter to read next.</span>

<!-- /kb:resources -->
