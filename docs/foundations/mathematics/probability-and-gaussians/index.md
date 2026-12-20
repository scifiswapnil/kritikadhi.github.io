---
id: probability-and-gaussians
title: "Probability and Gaussians"
summary: "Random variables, Bayes' rule, mean and covariance, the Gaussian in one and many dimensions, and how uncertainty is propagated, fused and tested: the language every estimator on a robot speaks."
difficulty: beginner
status: draft
order: 3
prerequisites: ["calculus-essentials"]
also_in: []
tags: [probability, bayes, random variable, expectation, variance, covariance, gaussian, normal distribution, mahalanobis, chi-square, log-odds, sampling, bayes filter, noise]
resources: [seeing-theory, probabilistic-robotics, kalman-filters-python]
added: 2026-12-20
---

# Probability and Gaussians

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="beginner">●○○</span> beginner &nbsp;·&nbsp; **Before this:** [Calculus essentials](../calculus-essentials/index.md) &nbsp;·&nbsp; **Leads to:** [Information theory](../information-theory/index.md), [Occupancy grid mapping](../../../sensing/localization-and-mapping/occupancy-grid-mapping/index.md), [Factor graphs and MAP estimation](../../../sensing/localization-and-mapping/factor-graphs/index.md), [GNSS](../../../sensing/sensors/gnss/index.md), [Histogram filter](../../../sensing/state-estimation/histogram-filter/index.md), [IMU](../../../sensing/sensors/imu/index.md), [Kalman filter](../../../sensing/state-estimation/kalman-filter/index.md), [Particle filter](../../../sensing/state-estimation/particle-filter/index.md)</p>

<!-- /kb:meta -->

## The idea

A robot never knows exactly where it is. Wheels slip, GPS jumps, lidar beams bounce off glass. The honest
answer to "where am I?" is not a point but a **spread of possibilities**, some more likely than others.
Probability is the maths of that spread: how to write it down, how it grows when the robot moves blind, and
how it shrinks when a sensor gives a clue.

The **Gaussian** (bell curve) is the workhorse. It describes a belief with just two things, a best guess
and a spread, and it stays a Gaussian when you move it, rotate it or combine it with a measurement. That
is why the Kalman filter, graph SLAM and most sensor datasheets are written in Gaussians.

| Part | You will be able to… |
|---|---|
| [1. Probability basics](#1-probability-basics) | use the three rules and conditional probability |
| [2. Bayes' rule](#2-bayes-rule) | update a belief with evidence |
| [3. Random variables](#3-random-variables-and-distributions) | describe discrete and continuous uncertainty |
| [4. Mean, variance, covariance](#4-mean-variance-and-covariance) | summarise a spread with numbers |
| [5. The Gaussian](#5-the-gaussian) | read and use the bell curve, and know why it is everywhere |
| [6. Many dimensions](#6-gaussians-in-many-dimensions) | read covariance ellipses and correlations |
| [7. Propagating uncertainty](#7-propagating-uncertainty) | push a belief through a motion or a sensor model |
| [8. Fusing and testing](#8-fusing-and-testing) | combine two beliefs, and reject outliers |
| [9. The Bayes filter](#9-the-bayes-filter) | see the loop all estimators share |
| [10. Noise models](#10-noise-models-sensors-use) | read white noise, bias and random walks in a datasheet |
| [11. On the robot](#11-where-it-shows-up-on-the-robot) | find each idea inside the other lessons |

## 1. Probability basics

A **probability** $P(A)$ is a number between 0 and 1 saying how much you believe event $A$ (0: impossible,
1: certain). Three rules generate everything else:

$$
0 \le P(A) \le 1, \qquad P(\text{something happens}) = 1, \qquad P(A \text{ or } B) = P(A) + P(B) \text{ if they cannot both happen}
$$

From these: $P(\text{not }A) = 1 - P(A)$, and in general $P(A \cup B) = P(A) + P(B) - P(A \cap B)$.

**Conditional probability** is belief after learning something: "probability of $A$ given $B$",

$$
P(A \mid B) = \frac{P(A \cap B)}{P(B)}
$$

Two events are **independent** if learning one tells you nothing about the other, $P(A\mid B) = P(A)$, so
$P(A\cap B) = P(A)P(B)$. Filters assume sensor noise on different samples is independent; when it is not
(vibration, multipath) they become overconfident.

**Total probability.** If $B_1, B_2, \dots$ cover every case without overlap,
$P(A) = \sum_i P(A\mid B_i)P(B_i)$. That sum is the **predict** step of every Bayes filter.

## 2. Bayes' rule

Rearranging the definition of conditional probability gives the most important equation in robot perception:

$$
P(x \mid z) = \frac{P(z \mid x)\,P(x)}{P(z)} \qquad\text{or}\qquad \text{posterior} \propto \text{likelihood} \times \text{prior}
$$

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| $x$ | state | the thing you care about but cannot see (where the robot is) |
| $z$ | measurement | the clue you got (what the sensor read) |
| $P(x)$ | prior | what you believed before the clue |
| $P(z\mid x)$ | likelihood, sensor model | if the robot were at $x$, how likely is this reading? |
| $P(x\mid z)$ | posterior | what you believe after the clue |
| $P(z)$ | evidence | a normaliser so the posterior adds up to 1 |

</div>

**Example: a door sensor.** A robot in a corridor believes it is in front of a door with probability 0.3.
Its door detector fires 90% of the time at a door and 10% of the time at a wall. It fires. Now:

$$
P(\text{door}\mid\text{fire}) = \frac{0.9 \times 0.3}{0.9\times0.3 + 0.1\times0.7} = \frac{0.27}{0.34} \approx 0.79
$$

One noisy clue moved the belief from 30% to 79%. A second independent firing would take it to about 97%.
That repeated multiply-and-normalise is exactly what the [histogram filter](../../../sensing/state-estimation/histogram-filter/index.md)
does over a grid of positions.

## 3. Random variables and distributions

A **random variable** $X$ is a quantity whose value is uncertain. Its **distribution** says how likely each value is.

- **Discrete** (countable values: which grid cell, which door): a **probability mass function** $P(X = x_i)$ that sums to 1.
- **Continuous** (any real value: position, range): a **probability density function** $p(x)$ that integrates to 1,
  $\int p(x)\,dx = 1$. Probability is *area*: $P(a \le X \le b) = \int_a^b p(x)\,dx$. A single exact value has zero probability.

The **cumulative distribution** $F(x) = P(X \le x)$ runs from 0 to 1. Its inverse turns uniform random numbers
into samples of any distribution, which is how simulators make noise.

Distributions you will meet on robots:

| Distribution | Shape | Where |
|---|---|---|
| Uniform | flat between $a$ and $b$ | "lost robot" prior; quantisation error of an [ADC](../../electronics-and-embedded/circuit-basics/index.md) (spread $\Delta/\sqrt{12}$) |
| Gaussian (normal) | bell | sensor noise, beliefs in Kalman filters |
| Mixture | weighted sum of simple shapes | a lidar beam model: Gaussian hit + exponential short reading + max-range spike + uniform junk |
| Exponential, Poisson | waiting times, counts | photon shot noise in [image sensors](../../../sensing/sensors/image-sensors/index.md) |
| Chi-square $\chi^2_k$ | sum of $k$ squared standard normals | gating and consistency tests (part 8) |
| Particles (samples) | any shape, as a cloud of points | the [particle filter](../../../sensing/state-estimation/particle-filter/index.md) |

## 4. Mean, variance and covariance

**Expectation** (mean) is the probability-weighted average: $\mu = E[X] = \int x\,p(x)\,dx$. It is linear:
$E[aX + bY] = aE[X] + bE[Y]$, always, even when $X$ and $Y$ are dependent.

**Variance** is the expected squared distance from the mean, and the **standard deviation** is its square root,
back in the original units:

$$
\sigma^2 = \operatorname{Var}(X) = E[(X - \mu)^2], \qquad \sigma = \sqrt{\sigma^2}
$$

Scaling: $\operatorname{Var}(aX) = a^2\operatorname{Var}(X)$. For independent variables, **variances add**
(standard deviations do not): $\operatorname{Var}(X + Y) = \operatorname{Var}X + \operatorname{Var}Y$.
That is why averaging $N$ independent readings shrinks the noise by $\sqrt N$, and why integrated white noise
grows like $\sqrt t$ in the [IMU](../../../sensing/sensors/imu/index.md) lesson.

**Covariance** measures whether two quantities move together:

$$
\operatorname{Cov}(X, Y) = E[(X - \mu_X)(Y - \mu_Y)], \qquad \rho = \frac{\operatorname{Cov}(X, Y)}{\sigma_X\sigma_Y} \in [-1, 1]
$$

$\rho$ is the **correlation**. Positive: when $X$ is high, $Y$ tends to be high. Zero: no linear relation.
For a whole state vector, all variances and covariances go into the **covariance matrix**
$\Sigma = E[(\mathbf x - \boldsymbol\mu)(\mathbf x - \boldsymbol\mu)^\top]$: variances on the diagonal,
covariances off it. It is always symmetric and positive semi-definite ([Linear algebra](../linear-algebra-essentials/index.md#8-a-field-guide-to-special-matrices)).

## 5. The Gaussian

The **normal** or **Gaussian** distribution with mean $\mu$ and variance $\sigma^2$:

$$
\mathcal N(x;\,\mu, \sigma^2) = \frac{1}{\sqrt{2\pi}\,\sigma}\exp\!\left(-\frac{(x-\mu)^2}{2\sigma^2}\right)
$$

Rules of thumb: about **68%** of samples fall within $\pm1\sigma$, **95%** within $\pm2\sigma$, **99.7%**
within $\pm3\sigma$. A datasheet "±2 cm (1σ)" means one reading in three is off by more than 2 cm.

**Why it is everywhere.**

1. **Central limit theorem**: add up many small independent effects (thermal noise, vibration, rounding) and the
   total is close to Gaussian, whatever the individual shapes were.
2. **Closed under linear maps**: if $X$ is Gaussian, so is $aX + b$. Motion and measurement models that are
   linear keep a Gaussian belief Gaussian.
3. **Closed under multiplication**: prior × likelihood of two Gaussians is (proportional to) a Gaussian. So the
   Bayes update has a formula instead of a grid.
4. **Maximum entropy**: if all you know is a mean and a variance, the Gaussian is the least presumptuous choice.

Its weakness: real errors have **heavy tails** (a lidar hitting a passing person, GPS multipath). A Gaussian
says a 6σ error essentially never happens, so one outlier can drag an estimate far away. Robust losses
(part 8 and [Optimization basics](../optimization-basics/index.md)) fix that.

## 6. Gaussians in many dimensions

For a state $\mathbf x \in \mathbb R^n$ with mean $\boldsymbol\mu$ and covariance $\Sigma$:

$$
\mathcal N(\mathbf x;\,\boldsymbol\mu, \Sigma) = \frac{1}{\sqrt{(2\pi)^n\det\Sigma}}\exp\!\left(-\tfrac12(\mathbf x - \boldsymbol\mu)^\top\Sigma^{-1}(\mathbf x - \boldsymbol\mu)\right)
$$

The exponent contains the squared **Mahalanobis distance** $d^2 = (\mathbf x - \boldsymbol\mu)^\top\Sigma^{-1}(\mathbf x - \boldsymbol\mu)$:
distance measured in "standard deviations", stretched along the directions where the belief is wide. The
points with equal $d$ form an **ellipse** (an ellipsoid in 3D). Its axes are the eigenvectors of $\Sigma$, and
the axis lengths are $d\sqrt{\lambda_i}$.

### See it

<div class="kb-widget" data-widget="covariance-2d"></div>

Raise $\rho$ and the cloud tilts: knowing $x$ now tells you something about $y$. That correlation is not a
detail. In [SLAM](../../../sensing/localization-and-mapping/slam/index.md) the off-diagonal blocks link the robot
to every landmark, so re-seeing one landmark tightens all the others. Rotating the cloud changes the
entries of $\Sigma$ but not its determinant (the area of uncertainty).

**Marginal and conditional.** Dropping variables (marginalising) just deletes rows and columns from
$\boldsymbol\mu$ and $\Sigma$. Fixing some variables (conditioning) gives another Gaussian whose mean shifts
and whose covariance shrinks. Information form $\Omega = \Sigma^{-1}$ makes conditioning easy and is what
[graph-based SLAM](../../../sensing/localization-and-mapping/graph-based-slam/index.md) stores.

## 7. Propagating uncertainty

If you know the uncertainty of $\mathbf x$, what is the uncertainty of $\mathbf y = f(\mathbf x)$?

**Linear case, exact.** For $\mathbf y = A\mathbf x + \mathbf b$:

$$
\boldsymbol\mu_y = A\boldsymbol\mu_x + \mathbf b, \qquad \Sigma_y = A\,\Sigma_x A^\top
$$

That "sandwich" is the covariance predict step of the [Kalman filter](../../../sensing/state-estimation/kalman-filter/index.md),
$P \leftarrow FPF^\top + Q$, where $Q$ adds the new noise of this step.

**Nonlinear case, approximate.** Three standard ways, each one a filter family:

| Method | Idea | Filter |
|---|---|---|
| Linearise | replace $f$ by its Jacobian $J$ at the mean: $\Sigma_y \approx J\Sigma_xJ^\top$ ([Calculus](../calculus-essentials/index.md#5-taylor-series-and-linearisation)) | [EKF](../../../sensing/state-estimation/extended-kalman-filter/index.md) |
| Sigma points | push a few carefully chosen points through $f$, then refit mean and covariance | [UKF, CKF](../../../sensing/state-estimation/sigma-point-kalman-filters/index.md) |
| Monte Carlo | push many random samples through $f$; keep the cloud as the belief | [particle filter](../../../sensing/state-estimation/particle-filter/index.md) |

The classic surprise: a robot that is certain of its position but unsure of its heading, driving forward,
ends up with a **banana-shaped** belief. No Gaussian can draw a banana, so the EKF fits an ellipse around it,
and the particle filter just keeps the banana.

## 8. Fusing and testing

**Fusing two Gaussian estimates** of the same quantity (Bayes' rule with Gaussian prior and Gaussian likelihood):

$$
\frac{1}{\sigma^2} = \frac{1}{\sigma_0^2} + \frac{1}{\sigma_z^2}, \qquad \mu = \mu_0 + K(z - \mu_0), \quad K = \frac{\sigma_0^2}{\sigma_0^2 + \sigma_z^2}
$$

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| $1/\sigma^2$ | precision, information | how much a clue is worth; information adds |
| $z - \mu_0$ | innovation | how surprised you are by the measurement |
| $K$ | gain, between 0 and 1 | how far to move toward the measurement: near 1 if the sensor is much better than the prior |

</div>

### See it

<div class="kb-widget" data-widget="gaussian-fusion"></div>

The posterior is always narrower than both inputs: two independent clues beat one, however poor the second.
This is the whole of the 1-D Kalman update. In many dimensions it becomes
$K = PH^\top(HPH^\top + R)^{-1}$, $\mathbf x \leftarrow \mathbf x + K(\mathbf z - H\mathbf x)$,
$P \leftarrow (I - KH)P$.

**Gating outliers.** If the filter is right, the innovation's squared Mahalanobis distance
$d^2 = \boldsymbol\nu^\top S^{-1}\boldsymbol\nu$ (with $S = HPH^\top + R$) follows a chi-square distribution
with as many degrees of freedom as the measurement has entries. So reject a measurement when $d^2$ is larger
than, say, the 99% chi-square value (6.63 for 1-D, 9.21 for 2-D, 11.34 for 3-D). That one test is how
filters ignore a GPS jump and how [SLAM](../../../sensing/localization-and-mapping/slam/index.md) decides
which landmark a detection belongs to (data association).

**Consistency.** Over time, the average $d^2$ should match the degrees of freedom (the NIS test). Much
larger means the filter is overconfident ($Q$ or $R$ too small); much smaller means it is too timid.

## 9. The Bayes filter

Every estimator on this site is the same two-step loop, written for different kinds of belief:

$$
\textbf{predict: } \overline{bel}(x_t) = \int p(x_t \mid u_t, x_{t-1})\,bel(x_{t-1})\,dx_{t-1}
\qquad
\textbf{update: } bel(x_t) = \eta\,p(z_t\mid x_t)\,\overline{bel}(x_t)
$$

Predict uses the **motion model** and total probability: the belief spreads out. Update uses the
**sensor model** and Bayes' rule: the belief sharpens. The **Markov assumption** (the current state
holds everything you need to know about the past) is what lets the loop forget history.

| Belief stored as | Filter |
|---|---|
| a grid of probabilities | [Histogram filter](../../../sensing/state-estimation/histogram-filter/index.md) |
| one Gaussian, linear models | [Kalman filter](../../../sensing/state-estimation/kalman-filter/index.md) |
| one Gaussian, linearised models | [Extended Kalman filter](../../../sensing/state-estimation/extended-kalman-filter/index.md) |
| one Gaussian, sigma points | [Unscented and cubature filters](../../../sensing/state-estimation/sigma-point-kalman-filters/index.md) |
| weighted samples | [Particle filter](../../../sensing/state-estimation/particle-filter/index.md) |
| one probability per map cell, in log-odds | [Occupancy grid mapping](../../../sensing/localization-and-mapping/occupancy-grid-mapping/index.md) |

**Log-odds.** For a binary question (is this cell occupied?), store $\ell = \log\frac{p}{1-p}$ instead of $p$.
Bayes' rule then becomes **addition**, $\ell \leftarrow \ell + \ell_{\text{sensor}}$, which is fast and never
gets stuck at exactly 0 or 1.

**Sampling.** A particle filter needs random draws. **Importance sampling** draws from an easy distribution
and weights each sample by how much the true one likes it; **resampling** clones heavy particles and drops
light ones. Low-variance (systematic) resampling does it with one random number.

## 10. Noise models sensors use

| Noise | Behaviour | How it grows when integrated | Seen in |
|---|---|---|---|
| White noise | independent each sample, zero mean | random walk, $\propto\sqrt t$ | every sensor's "noise density" |
| Bias | constant or slowly changing offset | $\propto t$ (once), $t^2$ (twice) | [IMU](../../../sensing/sensors/imu/index.md), [Magnetometers](../../../sensing/sensors/magnetometers/index.md), [Pressure sensors](../../../sensing/sensors/pressure-and-temperature-sensors/index.md) |
| Random walk (bias drift) | integrated white noise | faster still | IMU rate random walk |
| Quantisation | uniform, $\pm$ half a step | like white noise if the signal moves | [Encoders](../../../sensing/sensors/encoders/index.md), ADCs |
| Outliers | rare, large | breaks Gaussian filters unless gated | [GNSS](../../../sensing/sensors/gnss/index.md) multipath, lidar on glass |

The datasheet numbers turn into the filter's $Q$ (process noise) and $R$ (measurement noise) matrices.
[Sensor fusion](../../../sensing/state-estimation/sensor-fusion/index.md) shows a full example.

## 11. Where it shows up on the robot

| Idea | Lesson |
|---|---|
| Bayes' rule over a grid | [Histogram filter](../../../sensing/state-estimation/histogram-filter/index.md) |
| Gaussian update and covariance propagation | [Kalman filter](../../../sensing/state-estimation/kalman-filter/index.md), [Extended Kalman filter](../../../sensing/state-estimation/extended-kalman-filter/index.md) |
| sigma points and Cholesky | [Unscented, cubature and ensemble Kalman filters](../../../sensing/state-estimation/sigma-point-kalman-filters/index.md) |
| sampling and resampling | [Particle filter](../../../sensing/state-estimation/particle-filter/index.md), [FastSLAM](../../../sensing/localization-and-mapping/fastslam/index.md) |
| log-odds | [Occupancy grid mapping](../../../sensing/localization-and-mapping/occupancy-grid-mapping/index.md) |
| correlated covariance, data association | [SLAM](../../../sensing/localization-and-mapping/slam/index.md) |
| information form, weighted least squares | [Graph-based SLAM](../../../sensing/localization-and-mapping/graph-based-slam/index.md) |
| noise density, random walks | [IMU](../../../sensing/sensors/imu/index.md) |
| DOP: geometry turns into covariance | [GNSS](../../../sensing/sensors/gnss/index.md) |
| fusing different sensors | [Sensor fusion](../../../sensing/state-estimation/sensor-fusion/index.md) |

## Worked example

A robot's odometry says it is 5.0 m down a corridor with $\sigma_0 = 0.4$ m. A wall-mounted beacon measures
5.6 m with $\sigma_z = 0.3$ m.

1. Gain: $K = 0.16 / (0.16 + 0.09) = 0.64$.
2. Innovation: $z - \mu_0 = 0.6$ m. Is it believable? $S = 0.16 + 0.09 = 0.25$, so $d^2 = 0.36/0.25 = 1.44$,
   well below the 99% gate of 6.63. Accept.
3. New estimate: $\mu = 5.0 + 0.64 \times 0.6 = 5.38$ m.
4. New spread: $\sigma^2 = 1/(1/0.16 + 1/0.09) = 0.0576$, $\sigma = 0.24$ m, better than either input.
5. If the beacon had said 7.5 m: $d^2 = 6.25/0.25 = 25$. Reject it as an outlier instead of jumping 1.6 m.

## Try it yourself

1. In the fusion widget make the sensor much worse than the prior ($\sigma_z = 3$). Where does the posterior
   sit, and what is $K$? Now make the sensor perfect. Why does the prior stop mattering?
2. Set both $\sigma$ equal. Check that the posterior mean is halfway and $\sigma$ shrinks by $\sqrt2$.
3. In the covariance widget set $\rho = 0$ and $\sigma_x = \sigma_y$. Does rotating change anything? Why?
4. The door example: what is the belief after a second independent firing? (Answer: about 0.97.)
5. A gyro has white noise of $0.01$ rad/s per sample at 100 Hz. What is the heading spread after 100 s of
   integrating? (Answer: $0.01 \times 0.01 \times \sqrt{10000} = 0.01$ rad.)

## Key takeaways

- Probability describes belief; Bayes' rule updates it: posterior ∝ likelihood × prior.
- Mean and covariance summarise a belief; covariance ellipses show its shape and correlations.
- The Gaussian is everywhere because sums of small errors become Gaussian and Gaussians survive linear maps and fusion.
- Uncertainty propagates as $A\Sigma A^\top$; nonlinear models need linearisation, sigma points or samples.
- Fusing two independent estimates always shrinks uncertainty; chi-square gates catch the outliers.
- Every estimator on this site is a Bayes filter: predict spreads the belief, update sharpens it.

## Learn more

<!-- kb:resources -->
- :material-school-outline: [Seeing Theory](https://seeing-theory.brown.edu/) <span class="kb-summary">· Brown University · course · free</span><br><span class="kb-summary">An interactive visual introduction to probability and statistics.</span>
- :material-bookshelf: [Probabilistic Robotics](http://www.probabilistic-robotics.org/) <span class="kb-summary">· Sebastian Thrun, Wolfram Burgard and Dieter Fox · book</span><br><span class="kb-summary">The standard reference for Bayes filters, localization and mapping.</span>
- :material-bookshelf: [Kalman and Bayesian Filters in Python](https://github.com/rlabbe/Kalman-and-Bayesian-Filters-in-Python) <span class="kb-summary">· Roger Labbe · book · free</span>

<!-- /kb:resources -->
