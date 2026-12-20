---
id: imu-preintegration
title: "IMU preintegration and visual-inertial odometry"
summary: "An IMU runs at hundreds of hertz, far too fast to give every sample its own variable. Preintegration sums the samples between camera keyframes into one motion factor that does not depend on the start state, so visual-inertial SLAM can re-optimise cheaply and even estimate sensor bias."
difficulty: advanced
status: draft
order: 97
prerequisites: ["imu", "factor-graphs", "poses-on-manifolds"]
also_in: []
tags: [slam, imu, preintegration, visual-inertial-odometry, vio, bias, factor-graph, slam-handbook]
resources: []
added: 2026-12-20
---

# IMU preintegration and visual-inertial odometry

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="advanced">●●●</span> advanced &nbsp;·&nbsp; **Before this:** [IMU](../../sensors/imu/index.md), [Factor graphs and MAP estimation](../factor-graphs/index.md), [Poses on manifolds: Lie groups for SLAM](../poses-on-manifolds/index.md)</p>

<!-- /kb:meta -->

## The idea

An [IMU](../../sensors/imu/index.md) measures rotation rate and acceleration hundreds of times a second.
Integrate them and you know how you moved, for a few seconds. Accelerometer noise and bias get
integrated *twice* to reach position, so pure inertial dead reckoning drifts quadratically or worse.
A camera is the opposite: slow, sometimes blind (blur, darkness), and unable to measure scale on its own,
but drift-free with respect to what it sees. Together they make **visual-inertial odometry (VIO)**, the
tracking inside phones, AR headsets and most drones.

The obvious factor-graph approach would add a pose variable for every IMU sample: 200 a second, far too
many. The trick is **preintegration**. Between two camera keyframes $i$ and $j$, sum all the IMU samples
*in the body frame of keyframe $i$*. The result is a relative motion
($\Delta R_{ij}, \Delta\mathbf v_{ij}, \Delta\mathbf p_{ij}$) that does not depend on where keyframe $i$ is,
how fast it is moving, or which way gravity points. So when the optimiser moves keyframe $i$, nothing has to
be re-integrated. Hundreds of samples become one factor.

The remaining catch is **bias**: preintegration used a bias guess. Rather than redo the sum when the bias
estimate changes, the deltas are corrected to first order with precomputed Jacobians. That is what lets the
back end estimate the bias online, and an accelerometer whose bias is known is what gives a single camera its true scale.

## The equation

With bias-corrected measurements $\tilde{\boldsymbol\omega}_t - \mathbf b_g$, $\tilde{\mathbf a}_t - \mathbf b_a$ and sample period $\delta t$:

$$
\Delta R_{ij} = \prod_{t=i}^{j-1} \operatorname{Exp}\!\big((\tilde{\boldsymbol\omega}_t - \mathbf b_g)\,\delta t\big),\quad
\Delta\mathbf v_{ij} = \sum_{t} \Delta R_{it}\,(\tilde{\mathbf a}_t - \mathbf b_a)\,\delta t,\quad
\Delta\mathbf p_{ij} = \sum_{t} \Big[\Delta\mathbf v_{it}\,\delta t + \tfrac12 \Delta R_{it}(\tilde{\mathbf a}_t - \mathbf b_a)\,\delta t^2\Big]
$$

and the factor between keyframes, with gravity $\mathbf g$ and $\Delta t_{ij}$ the time between them:

$$
\mathbf p_j = \mathbf p_i + \mathbf v_i \Delta t_{ij} + \tfrac12 \mathbf g \Delta t_{ij}^2 + R_i\,\Delta\mathbf p_{ij},\qquad
\mathbf v_j = \mathbf v_i + \mathbf g \Delta t_{ij} + R_i\,\Delta\mathbf v_{ij},\qquad
R_j = R_i\,\Delta R_{ij}
$$

## The equation in plain words

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| $\tilde{\boldsymbol\omega}_t,\ \tilde{\mathbf a}_t$ | raw IMU samples | gyro and accelerometer readings, in the body frame |
| $\mathbf b_g,\ \mathbf b_a$ | biases | slowly wandering offsets the sensors add; estimated as variables |
| $\Delta R_{it}$ | rotation since keyframe $i$ | lets each acceleration be expressed in keyframe $i$'s frame |
| $\Delta\mathbf v_{ij},\ \Delta\mathbf p_{ij}$ | preintegrated deltas | "relative to where I was at $i$, I sped up this much and moved this much" |
| $R_i,\ \mathbf v_i,\ \mathbf p_i$ | keyframe state | the only unknowns the factor touches; it never needs the in-between samples again |
| $\mathbf g$ | gravity | added back in the world frame, which is why the IMU can tell which way is down |

</div>

Integrate once, in a frame that does not move when the optimiser does, then use the result as a single
relative-motion measurement. A bias update shifts the deltas by $J\,\delta\mathbf b$ instead of a re-integration.

## See it

A planar robot flies a figure eight for one minute. Its 100 Hz IMU has a constant accelerometer bias.
Camera position fixes arrive at each keyframe. Amber shows the IMU integrated alone; blue shows the
factor-graph fusion, with the preintegrated motion drawn between keyframes.

<div class="kb-widget" data-widget="imu-preintegration"></div>

## Worked example

A drone hovers for 0.1 s between two keyframes, 20 samples at 200 Hz. The accelerometer reads
$(0.05, 0, 9.81)$ m/s² every time, with no rotation. Preintegration gives
$\Delta\mathbf v = 0.1 \times (0.05, 0, 9.81) = (0.005, 0, 0.981)$ m/s and
$\Delta\mathbf p \approx \tfrac12 (0.1)^2 (0.05, 0, 9.81) = (0.00025, 0, 0.049)$ m. Add gravity,
$\mathbf g = (0, 0, -9.81)$: vertically the deltas cancel exactly (hovering), but $x$ is left with
0.005 m/s of velocity change. Either the drone really drifted, or the accelerometer has a 0.05 m/s² bias.
Camera keyframes that show no sideways motion make the factor graph choose the bias, and from then on the
deltas are corrected by $-J\,\mathbf b_a$.

## Try it yourself

1. Set the bias to zero and the noise low. How long does IMU dead reckoning stay useful?
2. Restore the bias and untick "Estimate the bias". How does the fused estimate cope?
3. With the bias estimated, stretch keyframes to 5 s. What does the blue curve between keyframes show?
4. Raise camera noise to 50 cm. Is the fused estimate better than the camera alone? Why?

## Key takeaways

- IMU and camera complement each other: fast but drifting, slow but anchored.
- Preintegration summarises all IMU samples between keyframes into one relative-motion factor, independent of the start state.
- Bias enters the deltas almost linearly, so it is corrected with Jacobians and estimated online.
- VIO is a factor graph of preintegrated IMU factors, visual factors and bias random-walk factors; gravity and motion make scale observable.

!!! abstract "Go deeper in the SLAM Handbook"
    **Chapter 11, Inertial Odometry for SLAM** (Huang, Le Gentil, Vidal-Calleja, Scaramuzza, Dellaert,
    Carlone). §11.1 covers IMU measurement models and initial alignment, §11.2 motion integration and
    preintegration on manifold, §11.3 observability and degenerate motions, and §11.4 visual-inertial
    odometry, extrinsic calibration and time synchronisation. See also **Chapter 7**, §7.8.1.
    [Open the book (PDF page 320)](https://github.com/SLAM-Handbook-contributors/slam-handbook-public-release/blob/main/main.pdf){ target="_blank" }

## Learn more

<!-- kb:resources -->
- :material-bookshelf: [SLAM Handbook: From Localization and Mapping to Spatial Intelligence](https://github.com/SLAM-Handbook-contributors/slam-handbook-public-release) <span class="kb-summary">· Carlone, Kim, Barfoot, Cremers, Dellaert (eds.), Cambridge University Press · book · free</span><br><span class="kb-summary">The community reference on SLAM, free as a PDF. Factor graphs, Lie groups, robustness, dense maps, visual/lidar/radar/inertial SLAM and spatial AI. Each SLAM lesson here names the chapter to read next.</span>
- :material-code-braces: [Awesome-SLAM](https://github.com/SilenceOverflow/Awesome-SLAM) <span class="kb-summary">· Youjie Xia and contributors · code · free</span><br><span class="kb-summary">Curated list of open-source SLAM systems (visual, visual-inertial, lidar, learning-based), datasets and tutorials on Lie groups, optimisation and calibration. Last updated 2021, so newer systems are missing.</span>

<!-- /kb:resources -->
