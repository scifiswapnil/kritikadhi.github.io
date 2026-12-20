---
id: sigma-point-kalman-filters
title: "Unscented, cubature and ensemble Kalman filters"
summary: "Instead of linearising a curved model, push a handful of carefully chosen points (or a random ensemble) through it and measure where they land: more accurate than the EKF and no Jacobians needed."
difficulty: advanced
status: draft
prerequisites: ["extended-kalman-filter"]
also_in: []
tags: [estimation, ukf, ckf, enkf, nonlinear, pythonrobotics]
resources: []
added: 2026-12-20
---

# Unscented, cubature and ensemble Kalman filters

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="advanced">●●●</span> advanced &nbsp;·&nbsp; **Before this:** [Extended Kalman filter](../extended-kalman-filter/index.md)</p>

<!-- /kb:meta -->

## The idea

The [EKF](../extended-kalman-filter/index.md) approximates the **function** (by a straight tangent).
These filters approximate the **distribution** instead: pick a few sample points that have the same mean and
covariance as your Gaussian, send each one through the real, curved function, and fit a Gaussian to where
they come out.

- **Unscented KF (UKF):** $2n+1$ deterministic *sigma points* with weights; the centre point gets its own weight.
- **Cubature KF (CKF):** $2n$ equally weighted points on a sphere of radius $\sqrt n$; a cleaner rule with no tuning knobs.
- **Ensemble KF (EnKF):** a cloud of random samples. Scales to huge states (weather models), at the cost of sampling noise.

The classic test is a range-bearing sensor: a Gaussian in (range, bearing) becomes a **banana** in $(x, y)$.
The EKF's straight tangent puts the mean in the wrong place; the sigma points find the bend.

## The equation

For an $n$-dimensional Gaussian $\mathcal N(\boldsymbol\mu, \Sigma)$ and a function $\mathbf y = g(\mathbf x)$ (UKF with scaling $\lambda$):

$$
\boldsymbol{\mathcal X}_0 = \boldsymbol\mu,\qquad
\boldsymbol{\mathcal X}_{\pm i} = \boldsymbol\mu \pm \left(\sqrt{(n+\lambda)\Sigma}\right)_i,\quad i = 1..n
$$

$$
\mathbf y_j = g(\boldsymbol{\mathcal X}_j),\qquad
\bar{\mathbf y} = \sum_j W^{(m)}_j \mathbf y_j,\qquad
P_y = \sum_j W^{(c)}_j (\mathbf y_j - \bar{\mathbf y})(\mathbf y_j - \bar{\mathbf y})^\top
$$

with $W^{(m)}_0 = \frac{\lambda}{n+\lambda}$, $W^{(m)}_{\pm i} = \frac{1}{2(n+\lambda)}$. The CKF is the special case of $2n$ points at $\pm\sqrt n$ standard deviations with weights $\frac{1}{2n}$.

## The equation in plain words

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| $\boldsymbol{\mathcal X}_j$ | sigma points | a few "representative guesses": the mean, plus one step each way along every axis of the uncertainty |
| $\sqrt{(n+\lambda)\Sigma}$ | matrix square root | how far that step is; a Cholesky factor does the job |
| $g(\cdot)$ | the real nonlinear model | no Jacobian needed: just call the function |
| $W^{(m)}, W^{(c)}$ | weights | how much each point counts for the mean and for the spread |
| $\bar{\mathbf y},\ P_y$ | output mean and covariance | the Gaussian fitted to where the points landed |

</div>

Inside a filter, this "unscented transform" replaces both the $F P F^\top$ step (through the motion model)
and the $H P H^\top$ step (through the sensor model). The cross-covariance between sigma points in state and
measurement space then gives the gain $K$.

## See it

Grey dots are 3000 random samples pushed through the polar-to-Cartesian function: the truth. Compare each
filter's ellipse and mean (filled dot) to the black one. Rings are the sigma/cubature/ensemble points.

<div class="kb-widget" data-widget="sigma-points"></div>

**All four filters localising the same robot.** Same noisy odometry and GPS fixes fed to an EKF, UKF, CKF and
EnKF at once. Make the fixes rare and the heading noisy to see where linearisation starts to hurt.

<div class="kb-widget" data-widget="sigma-localization"></div>

## Worked example

$n = 2$ (range, bearing), $\lambda = 1$, $\Sigma = \mathrm{diag}(0.4^2, 0.52^2)$ (30° bearing noise).
Then $\sqrt{3\Sigma} = \mathrm{diag}(0.69, 0.90)$, so the five sigma points are the mean, $r \pm 0.69$ m, and
bearing $\pm 0.90$ rad. Each gets mapped through $x = r\cos\theta$, $y = r\sin\theta$. The two bearing points
land *below* the arc's top, so the weighted mean moves toward the sensor, just as the true banana's mean does.
The EKF keeps the mean at exactly $r$ on the arc, which is too far out.

## Try it yourself

1. Shrink bearing noise to 2°. All methods agree. Why does nonlinearity stop mattering?
2. Raise it to 60°. Which mean is furthest from the truth? Which ellipse is the wrong shape?
3. Set the EnKF ensemble to 5, then 200. What does the ensemble size buy you?
4. Count function evaluations per step for each method when $n = 10$. Why does the EnKF win for $n = 10^6$?

## Key takeaways

- Sigma-point filters approximate the distribution, not the function, and need no Jacobians.
- UKF: $2n+1$ weighted points; CKF: $2n$ equal points; both cost about the same as an EKF for small $n$.
- EnKF uses random samples and scales to very large states.
- When the distribution becomes multi-modal (two possible places), no Gaussian fits: use a [particle filter](../particle-filter/index.md).

<p class="kb-credit">Covers PythonRobotics <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/Localization/unscented_kalman_filter">unscented_kalman_filter</a>, <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/Localization/cubature_kalman_filter">cubature_kalman_filter</a> and <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/Localization/ensemble_kalman_filter">ensemble_kalman_filter</a> by Atsushi Sakai and contributors (MIT License). The widgets are browser re-implementations.</p>

## Learn more

<!-- kb:resources -->
- :material-code-braces: [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics) <span class="kb-summary">· Atsushi Sakai and contributors · code · free</span><br><span class="kb-summary">Python sample code for robotics algorithms (MIT License). Many Kritikadhi lessons and widgets are adapted from it; each one links to the exact source folder.</span>

<!-- /kb:resources -->
