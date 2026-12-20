---
id: kalman-filter
title: "Kalman filter"
summary: "Blend a prediction from a motion model with a noisy measurement, weighting each by how much you trust it, to get a better estimate than either alone."
difficulty: beginner
status: draft
prerequisites: ["probability-and-gaussians"]
also_in: []
tags: [estimation, gaussian, sensor-fusion, pythonrobotics]
resources: []
added: 2026-12-20
---

# Kalman filter

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="beginner">●○○</span> beginner &nbsp;·&nbsp; **Before this:** [Probability and Gaussians](../../../foundations/mathematics/probability-and-gaussians/index.md) &nbsp;·&nbsp; **Leads to:** [Extended Kalman filter](../extended-kalman-filter/index.md), [Particle filter](../particle-filter/index.md)</p>

<!-- /kb:meta -->

## The idea

You are walking down a dark corridor counting steps. After twenty steps you *think* you are 15 m in, but
step counting drifts. Then someone shouts "you're near the 14 m mark!", but their voice echoes and you
can't fully trust them either. What do you believe now? Something in between, closer to whichever source
has been more reliable.

That is the whole Kalman filter. It keeps a best guess **and** how unsure it is (a Gaussian: mean and
variance), and it loops two steps forever:

1. **Predict:** move the guess forward with the motion model. Uncertainty grows, because motion is never perfect.
2. **Update:** compare with a measurement. Shift the guess toward it by an amount that depends on the two
   uncertainties. Uncertainty shrinks.

## The equation

For a linear system $x_k = A x_{k-1} + B u_k + w$ observed as $z_k = H x_k + v$:

$$
\begin{aligned}
\text{predict:}\quad & \hat x^-_k = A\,\hat x_{k-1} + B\,u_k, & P^-_k &= A P_{k-1} A^\top + Q \\
\text{update:}\quad & K_k = P^-_k H^\top \left(H P^-_k H^\top + R\right)^{-1} \\
& \hat x_k = \hat x^-_k + K_k\left(z_k - H \hat x^-_k\right), & P_k &= (I - K_k H)\,P^-_k
\end{aligned}
$$

## The equation in plain words

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| $\hat x$ | state estimate | our best guess (position, maybe speed) |
| $P$ | covariance | how unsure we are about that guess |
| $A,\ B u$ | motion model | how the state moves on its own and how our command pushes it |
| $Q$ | process noise | how much the world can surprise the motion model each step |
| $z,\ H$ | measurement and model | what the sensor read, and what it *should* read for a given state |
| $R$ | measurement noise | how noisy we think the sensor is |
| $z - H\hat x^-$ | innovation | the surprise: reading minus what we expected |
| $K$ | Kalman gain | how far to move toward the reading: near 1 trusts the sensor, near 0 trusts the model |

</div>

In one breath: **predict, then correct by a fraction $K$ of the surprise, where $K$ compares your
uncertainty with the sensor's.** In one dimension $K = P^-/(P^- + R)$, which makes that obvious.

## See it

A cart moves along a line. Its wheel odometry (the command $u$) is noisy and a position sensor is noisy.
The blue line is the filter with its ±2σ band.

<div class="kb-widget" data-widget="kalman-1d"></div>

## Worked example

Scalar case, $A = H = 1$. Start with $\hat x = 0$, $P = 4$. Command says we moved 1 m, $Q = 0.5$, sensor reads $z = 1.6$ with $R = 1$.

1. Predict: $\hat x^- = 0 + 1 = 1$, $P^- = 4 + 0.5 = 4.5$.
2. Gain: $K = 4.5 / (4.5 + 1) = 0.82$. We are much less sure than the sensor, so we lean on it.
3. Update: $\hat x = 1 + 0.82\,(1.6 - 1) = 1.49$, $P = (1 - 0.82)\cdot 4.5 = 0.82$.

The new variance (0.82) is smaller than both the prediction's (4.5) and the sensor's (1): fusing two
uncertain sources beats either one.

## Try it yourself

1. Set the filter's $R$ very small. The estimate chases every noisy dot. Why?
2. Set $R$ very large. The estimate gets smooth but lags the truth. Which term is it trusting now?
3. Make the filter's $R$ match the true sensor noise ($R = \sigma_z^2$). Is the error lowest there? This is
   why a well-tuned filter needs honest noise values.
4. Watch the steady-state gain while you change $Q$. Derive the 1D steady-state $P$ by setting $P_k = P_{k-1}$.

## Key takeaways

- A Kalman filter tracks a Gaussian: a mean and a covariance.
- Predict grows uncertainty by $Q$, update shrinks it using the sensor's $R$.
- The gain $K$ is an automatic, step-by-step choice of how much to trust the sensor.
- It is optimal only for linear models with Gaussian noise. For curved models see the
  [extended Kalman filter](../extended-kalman-filter/index.md) and
  [sigma-point filters](../sigma-point-kalman-filters/index.md).

<p class="kb-credit">Based on the Kalman filter basics notes in <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/docs/modules/12_appendix">PythonRobotics · appendix</a> by Atsushi Sakai and contributors (MIT License). The widget is a browser re-implementation.</p>

## Learn more

<!-- kb:resources -->
- :material-bookshelf: [Kalman and Bayesian Filters in Python](https://github.com/rlabbe/Kalman-and-Bayesian-Filters-in-Python) <span class="kb-summary">· Roger Labbe · book · free</span>
- :material-code-braces: [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics) <span class="kb-summary">· Atsushi Sakai and contributors · code · free</span><br><span class="kb-summary">Python sample code for robotics algorithms (MIT License). Many Kritikadhi lessons and widgets are adapted from it; each one links to the exact source folder.</span>

<!-- /kb:resources -->
