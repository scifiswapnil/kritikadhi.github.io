---
id: extended-kalman-filter
title: "Extended Kalman filter"
summary: "The Kalman filter for curved (nonlinear) models: linearise the motion and sensor models around the current guess with Jacobians, then run the usual predict and update."
difficulty: intermediate
status: draft
prerequisites: ["kalman-filter", "mobile-robot-kinematics", "calculus-essentials"]
also_in: []
tags: [estimation, localization, jacobian, pythonrobotics]
resources: []
added: 2026-12-20
---

# Extended Kalman filter

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="intermediate">●●○</span> intermediate &nbsp;·&nbsp; **Before this:** [Kalman filter](../kalman-filter/index.md), [Mobile robot kinematics](../../../acting/kinematics/mobile-robot-kinematics/index.md), [Calculus essentials](../../../foundations/mathematics/calculus-essentials/index.md) &nbsp;·&nbsp; **Leads to:** [SLAM](../../localization-and-mapping/slam/index.md), [Sensor fusion](../sensor-fusion/index.md), [Unscented, cubature and ensemble Kalman filters](../sigma-point-kalman-filters/index.md)</p>

<!-- /kb:meta -->

## The idea

Real robots turn. A wheeled robot's position after a step depends on $\cos\theta$ and $\sin\theta$ of its
heading, which is not linear, so the plain [Kalman filter](../kalman-filter/index.md) does not apply.

The extended Kalman filter (EKF) makes one bold simplification: **zoom in until the curve looks straight.**
Around the current best guess it replaces the curved model by its tangent (the Jacobian), pushes the
covariance through that tangent, and otherwise runs the same predict/update loop.

The demo is the classic localization problem: a robot integrates noisy wheel odometry (which drifts) and
gets occasional noisy GPS fixes (which don't drift but jump around). Fused, they beat both.

## The equation

State $\mathbf x = [x, y, \theta, v]^\top$, input $\mathbf u = [v, \omega]^\top$, time step $\Delta t$:

$$
\mathbf x_k = f(\mathbf x_{k-1}, \mathbf u_k) =
\begin{bmatrix} x + v\cos\theta\,\Delta t \\ y + v\sin\theta\,\Delta t \\ \theta + \omega\,\Delta t \\ v \end{bmatrix},
\qquad
\mathbf z_k = h(\mathbf x_k) = \begin{bmatrix} x \\ y \end{bmatrix}
$$

$$
F = \frac{\partial f}{\partial \mathbf x} =
\begin{bmatrix} 1 & 0 & -v\sin\theta\,\Delta t & \cos\theta\,\Delta t \\ 0 & 1 & v\cos\theta\,\Delta t & \sin\theta\,\Delta t \\ 0&0&1&0 \\ 0&0&0&1 \end{bmatrix},
\qquad
\begin{aligned}
\hat{\mathbf x}^- &= f(\hat{\mathbf x}, \mathbf u), \quad P^- = F P F^\top + Q \\
K &= P^- H^\top (H P^- H^\top + R)^{-1} \\
\hat{\mathbf x} &= \hat{\mathbf x}^- + K\big(\mathbf z - h(\hat{\mathbf x}^-)\big), \quad P = (I - K H) P^-
\end{aligned}
$$

## The equation in plain words

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| $f(\mathbf x, \mathbf u)$ | motion model | drive forward at speed $v$ along heading $\theta$, turn at rate $\omega$ |
| $h(\mathbf x)$ | sensor model | the GPS reports $x$ and $y$ |
| $F$ | Jacobian of $f$ | how a small error in the state turns into an error after one step; the heading column is the important one |
| $H$ | Jacobian of $h$ | here simply "pick out $x$ and $y$" |
| $F P F^\top + Q$ | predicted covariance | old uncertainty stretched by the motion, plus new noise |
| $\mathbf z - h(\hat{\mathbf x}^-)$ | innovation | GPS reading minus where we predicted we were |

</div>

The middle term of $F$, $-v\sin\theta\,\Delta t$, says that **a heading error turns into a sideways
position error that grows with speed**. That is why the uncertainty ellipse in the demo stretches
sideways to the direction of travel between GPS fixes.

## See it

<div class="kb-widget" data-widget="ekf-localization"></div>

## Worked example

Robot at $\theta = 90°$ moving at $v = 1$ m/s, $\Delta t = 0.1$ s. Then $F_{0,2} = -v \sin\theta\,\Delta t = -0.1$
and $F_{1,2} = 0$. A heading uncertainty of $\sigma_\theta = 0.1$ rad adds a variance of
$(0.1 \cdot 0.1)^2 = 10^{-4}$ m² to $x$ each step: the robot drives north, and doubt about its heading
becomes doubt about its east-west position.

## Try it yourself

1. Set "GPS fix every N steps" to 30. Watch the ellipse inflate between fixes and snap back after each one.
2. Raise odometry noise to 60 °/s. Dead reckoning wanders off, but the EKF stays close. Why?
3. Raise GPS noise to 3 m with fixes every step. Is the EKF still better than the raw GPS dots?
4. Write $F$ for a state without $v$, $\mathbf x = [x, y, \theta]$, where $v$ is an input instead.

## Key takeaways

- The EKF linearises the models with Jacobians at the current estimate, then runs the Kalman equations.
- It works well when the models are only mildly curved over one step's uncertainty.
- Strong nonlinearity or a bad initial guess can make it diverge; [sigma-point filters](../sigma-point-kalman-filters/index.md)
  and the [particle filter](../particle-filter/index.md) handle that better.
- The same machinery, with landmarks added to the state, gives [EKF SLAM](../../localization-and-mapping/slam/index.md).

<p class="kb-credit">Algorithm and demo adapted from <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/Localization/extended_kalman_filter">PythonRobotics · Localization/extended_kalman_filter</a> by Atsushi Sakai and contributors (MIT License). The widget is a browser re-implementation.</p>

## Learn more

<!-- kb:resources -->
- :material-bookshelf: [Kalman and Bayesian Filters in Python](https://github.com/rlabbe/Kalman-and-Bayesian-Filters-in-Python) <span class="kb-summary">· Roger Labbe · book · free</span>
- :material-code-braces: [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics) <span class="kb-summary">· Atsushi Sakai and contributors · code · free</span><br><span class="kb-summary">Python sample code for robotics algorithms (MIT License). Many Kritikadhi lessons and widgets are adapted from it; each one links to the exact source folder.</span>

<!-- /kb:resources -->
