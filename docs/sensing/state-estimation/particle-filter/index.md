---
id: particle-filter
title: "Particle filter"
summary: "Represent your belief as a cloud of guesses: move them all, weight each by how well it explains the sensors, and resample. Handles any model and any shape of uncertainty."
difficulty: intermediate
status: draft
prerequisites: ["probability-and-gaussians", "kalman-filter"]
also_in: []
tags: [estimation, monte-carlo, localization, pythonrobotics]
resources: []
added: 2026-12-20
---

# Particle filter

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="intermediate">●●○</span> intermediate &nbsp;·&nbsp; **Before this:** [Probability and Gaussians](../../../foundations/mathematics/probability-and-gaussians/index.md), [Kalman filter](../kalman-filter/index.md) &nbsp;·&nbsp; **Leads to:** [FastSLAM](../../localization-and-mapping/fastslam/index.md)</p>

<!-- /kb:meta -->

## The idea

Imagine 200 copies of your robot, each at a slightly different guessed position. Every time the real robot
moves, move all copies the same way (plus a little random jitter). Every time it measures, say, the
distance to a lighthouse, ask each copy: *"if you were right, how likely is that reading?"* Copies that
agree get heavy; copies that disagree get light. Every so often, clone the heavy ones and drop the light
ones. The cloud flows to where the robot really is.

No Gaussians, no Jacobians. The cloud can take any shape, even two separate blobs while the robot is
unsure between two corridors. That makes it the go-to method for **global localization** ("where am I,
with no idea to start?") and the basis of AMCL in ROS.

## The equation

With particles $\{\mathbf x^{(i)}, w^{(i)}\}_{i=1}^{N}$:

$$
\begin{aligned}
\text{predict:}\quad & \mathbf x^{(i)}_k \sim p(\mathbf x_k \mid \mathbf x^{(i)}_{k-1}, \mathbf u_k) \\
\text{weight:}\quad & w^{(i)}_k \propto w^{(i)}_{k-1}\; p(\mathbf z_k \mid \mathbf x^{(i)}_k),
\qquad p(\mathbf z \mid \mathbf x) = \prod_j \mathcal N\!\left(z_j;\ \lVert \mathbf m_j - \mathbf x \rVert,\ \sigma^2\right) \\
\text{resample if:}\quad & N_\text{eff} = \frac{1}{\sum_i (w^{(i)})^2} < N/2
\end{aligned}
$$

## The equation in plain words

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| $\mathbf x^{(i)}$ | particle $i$ | one guess of the robot's pose |
| $w^{(i)}$ | weight | how believable that guess is right now |
| $\sim p(\mathbf x_k \mid \mathbf x_{k-1}, \mathbf u)$ | sample the motion model | move the guess with the odometry, plus random noise |
| $p(\mathbf z \mid \mathbf x)$ | likelihood | if the robot really were here, how likely is this sensor reading? |
| $\lVert \mathbf m_j - \mathbf x\rVert$ | expected range | distance from this guess to landmark $j$ |
| $N_\text{eff}$ | effective sample size | how many particles are actually doing work; small means a few dominate |

</div>

Resampling throws away hopeless guesses and spends the particle budget where the robot probably is.
The demo uses *low-variance resampling*: one random offset and $N$ evenly spaced pointers along the
cumulative weights, which keeps good particles without needless random loss.

## See it

Squares are landmarks with known positions; grey lines show which ones the sensor can reach.

<div class="kb-widget" data-widget="particle-filter"></div>

## Worked example

Three particles at distances 4.0, 5.0 and 6.5 m from a landmark. The sensor reads 5.2 m with $\sigma = 0.5$.
Likelihoods $\propto e^{-\frac12((d-5.2)/0.5)^2}$: $e^{-2.88} = 0.056$, $e^{-0.08} = 0.923$, $e^{-3.38} = 0.034$.
Normalised weights: 0.05, 0.91, 0.03. Effective sample size $1/(0.05^2+0.91^2+0.03^2) \approx 1.2$ of 3: time to resample, and the middle particle will be cloned.

## Try it yourself

1. Tick "Start lost". The particles are everywhere. How many steps until they collapse onto the robot?
2. Drop to 10 particles and start lost. Does it still find the robot? What is the failure called (particle deprivation)?
3. Shorten the sensor range to 6 m so often only one landmark is visible. Why does one range reading leave a ring of possible positions?
4. Make the range noise tiny (0.05 m). Counter-intuitively it can get worse. Why do overconfident likelihoods hurt particle filters?

## Key takeaways

- A particle filter represents belief by weighted samples: predict by sampling, update by weighting.
- It handles nonlinear models and multi-modal beliefs that break Kalman filters.
- Cost grows with the number of particles, and the number needed grows fast with state dimension.
- Combining particles for the path with small EKFs for the map gives [FastSLAM](../../localization-and-mapping/fastslam/index.md).

<p class="kb-credit">Algorithm and demo adapted from <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/Localization/particle_filter">PythonRobotics · Localization/particle_filter</a> by Atsushi Sakai and contributors (MIT License). The widget is a browser re-implementation.</p>

## Learn more

<!-- kb:resources -->
- :material-bookshelf: [Kalman and Bayesian Filters in Python](https://github.com/rlabbe/Kalman-and-Bayesian-Filters-in-Python) <span class="kb-summary">· Roger Labbe · book · free</span>
- :material-code-braces: [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics) <span class="kb-summary">· Atsushi Sakai and contributors · code · free</span><br><span class="kb-summary">Python sample code for robotics algorithms (MIT License). Many Kritikadhi lessons and widgets are adapted from it; each one links to the exact source folder.</span>
- :material-bookshelf: [Probabilistic Robotics](http://www.probabilistic-robotics.org/) <span class="kb-summary">· Sebastian Thrun, Wolfram Burgard and Dieter Fox · book</span><br><span class="kb-summary">The standard reference for Bayes filters, localization and mapping.</span>

<!-- /kb:resources -->
