---
id: slam
title: "SLAM"
summary: "Simultaneous localization and mapping: estimate where the robot is and where the landmarks are at the same time. EKF SLAM puts both in one state vector and lets their correlations do the work."
difficulty: advanced
status: draft
order: 30
prerequisites: ["extended-kalman-filter", "odometry"]
also_in: []
tags: [slam, ekf, landmarks, mapping, localization, pythonrobotics]
resources: []
added: 2026-12-20
---

# SLAM

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="advanced">●●●</span> advanced &nbsp;·&nbsp; **Before this:** [Extended Kalman filter](../../state-estimation/extended-kalman-filter/index.md), [Odometry](../odometry/index.md) &nbsp;·&nbsp; **Leads to:** [FastSLAM](../fastslam/index.md), [Graph-based SLAM](../graph-based-slam/index.md)</p>

<!-- /kb:meta -->

## The idea

To localize you need a map. To build a map you need to know where you are. SLAM solves both at once.

The insight that makes it work is **correlation**. When the robot first sees a landmark, the landmark's
position is uncertain *in the same way* the robot's position is: if the robot is really 1 m further left,
so is the landmark. Keep track of that link. Later, when the robot sees an old, well-known landmark again
(closing a loop), its own error drops sharply, and through the correlations **every landmark it mapped
along the way gets corrected too**.

**EKF SLAM** is the textbook version: one [EKF](../../state-estimation/extended-kalman-filter/index.md) whose
state holds the robot pose *and* all landmark positions, with one big covariance matrix that stores every
robot-landmark and landmark-landmark correlation.

## The equation

State and covariance:

$$
\mathbf x = [\,x,\ y,\ \theta,\ m_{1x},\ m_{1y},\ \dots,\ m_{Nx},\ m_{Ny}\,]^\top,\qquad
P = \begin{bmatrix} P_{rr} & P_{rm} \\ P_{mr} & P_{mm} \end{bmatrix}
$$

Range-bearing observation of landmark $j$, with $\boldsymbol\delta = \mathbf m_j - [x, y]^\top$ and $q = \boldsymbol\delta^\top\boldsymbol\delta$:

$$
\hat{\mathbf z}_j = \begin{bmatrix} \sqrt q \\ \operatorname{atan2}(\delta_y, \delta_x) - \theta \end{bmatrix},\qquad
H_j = \frac{1}{q}\begin{bmatrix} -\sqrt q\,\delta_x & -\sqrt q\,\delta_y & 0 & \cdots & \sqrt q\,\delta_x & \sqrt q\,\delta_y & \cdots \\ \delta_y & -\delta_x & -q & \cdots & -\delta_y & \delta_x & \cdots \end{bmatrix}
$$

Predict moves only the robot block; update is the usual EKF update with this $H_j$.

## The equation in plain words

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| $\mathbf x$ | joint state | robot pose and every landmark, in one vector that grows as new landmarks appear |
| $P_{rr},\ P_{mm}$ | diagonal blocks | how unsure we are about the robot, and about each landmark |
| $P_{rm}$ | cross-covariance | the link: "if the robot is off this way, the landmarks are off the same way" |
| $\hat{\mathbf z}_j$ | predicted observation | the range and bearing we expect to landmark $j$ |
| $H_j$ | Jacobian | non-zero only in the robot columns and landmark $j$'s columns |

</div>

Because $H_j$ touches the robot and one landmark, but $P$ links everything, **one observation updates the
whole map**. That is also EKF SLAM's weakness: $P$ has $(3+2N)^2$ entries, so cost grows with the square
of the number of landmarks.

## See it

The robot drives in a circle. Landmarks appear in the state as it first sees them. Watch the green ellipses
shrink all at once when it comes back round and sees the first landmarks again.

<div class="kb-widget" data-widget="ekf-slam"></div>

## Worked example

With 50 landmarks the state has $3 + 100 = 103$ numbers and $P$ has $103^2 \approx 10\,600$ entries.
Each update touches all of them: about $10^4$ multiply-adds per observation. With 5000 landmarks that is
$10^8$, which is why large-scale SLAM moved to [particle](../fastslam/index.md) and
[graph](../graph-based-slam/index.md) methods that exploit sparsity.

## Try it yourself

1. Shrink the sensor range to 5 m. Watch the robot's ellipse between landmarks. When does it shrink?
2. Compare the robot error of SLAM and odometry-only after one full lap.
3. Raise odometry noise to 30 °/s. Does SLAM still hold together? Which landmarks end up most uncertain?
4. This demo knows which landmark is which (known data association). What could go wrong if it had to guess?

## Key takeaways

- SLAM estimates the robot pose and the map jointly; neither is known in advance.
- EKF SLAM keeps everything in one Gaussian; the cross-covariances spread each correction across the map.
- Loop closure (re-observing old landmarks) is what keeps the error bounded.
- Cost is quadratic in landmarks, and wrong data association can break the filter.

<p class="kb-credit">Algorithm and demo adapted from <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/SLAM/EKFSLAM">PythonRobotics · SLAM/EKFSLAM</a> by Atsushi Sakai and contributors (MIT License). The widget is a browser re-implementation.</p>

## The modern picture: front end and back end

EKF SLAM shows the core idea, but today's systems are built differently. The SLAM Handbook describes a
modern system in two halves:

- the **front end** turns raw sensor data into compact measurements: [odometry](../odometry/index.md)
  (keypoint tracks, lidar [scan matching](../scan-matching/index.md),
  [preintegrated IMU motion](../imu-preintegration/index.md)) and **loop closures** from
  [place recognition](../loop-closure/index.md);
- the **back end** fuses all of them in one [factor graph](../factor-graphs/index.md) and solves for the
  trajectory and map by sparse nonlinear least squares, instead of a filter.

Landmark-based back ends keep the landmarks as variables (as here, and in
[visual SLAM](../visual-slam/index.md)); pose-graph back ends keep only poses linked by relative
measurements ([graph-based SLAM](../graph-based-slam/index.md)). On top of the trajectory sits the map
the robot actually uses: [occupancy grids](../occupancy-grid-mapping/index.md) or
[dense distance fields](../dense-mapping/index.md).

### Map of the SLAM Handbook

The free [SLAM Handbook](https://github.com/SLAM-Handbook-contributors/slam-handbook-public-release) (Carlone, Kim, Barfoot, Cremers, Dellaert, eds., Cambridge University
Press, 2026) is the best single reference for going deeper. Here is where each part maps onto this site.

| Handbook chapter | What it covers | Start here |
|---|---|---|
| Prelude I | what SLAM is, front end vs back end, history | this page |
| 1 Factor graphs | MAP estimation, sparsity, elimination, iSAM | [Factor graphs and MAP estimation](../factor-graphs/index.md) |
| 2 State representations | Lie groups, continuous-time trajectories | [Poses on manifolds](../poses-on-manifolds/index.md) |
| 3 Outliers | RANSAC, PCM, robust losses, GNC | [Outliers and robust SLAM](../robust-slam/index.md) |
| 4 Differentiable optimisation | gradients through a SLAM solver, for learning | Chapter 4 |
| 5 Dense maps | occupancy, TSDF/ESDF, surfels, meshes | [Dense maps](../dense-mapping/index.md), [Occupancy grids](../occupancy-grid-mapping/index.md) |
| 6 Certifiable solvers | provably optimal answers, accuracy limits | Chapter 6 |
| 7 Visual SLAM | keypoints, bundle adjustment, direct methods | [Visual SLAM and bundle adjustment](../visual-slam/index.md) |
| 8 LiDAR SLAM · 9 Radar SLAM | scan registration, odometry, place recognition | [Scan matching](../scan-matching/index.md), [Loop closure](../loop-closure/index.md) |
| 10 Event cameras · 11 Inertial · 12 Leg odometry | other sensors as factors, IMU preintegration | [Odometry](../odometry/index.md), [IMU preintegration](../imu-preintegration/index.md) |
| 13–18 Spatial AI | deep learning for SLAM, NeRF and Gaussian splatting, dynamic scenes, semantics and scene graphs, open-world maps | Chapters 13–18 |

The handbook's text and figures are © Cambridge University Press; this site links to it and summarises
ideas in its own words.

!!! abstract "Go deeper in the SLAM Handbook"
    **Part I Prelude** (Carlone, Kim, Barfoot, Cremers, Dellaert): §I.1 what SLAM is, §I.2 the anatomy of a
    modern SLAM system, §I.3 where SLAM sits in a robot's autonomy stack, §I.4 its history.
    [Open the book (PDF page 19)](https://github.com/SLAM-Handbook-contributors/slam-handbook-public-release/blob/main/main.pdf){ target="_blank" }

## Learn more

<!-- kb:resources -->
- :material-code-braces: [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics) <span class="kb-summary">· Atsushi Sakai and contributors · code · free</span><br><span class="kb-summary">Python sample code for robotics algorithms (MIT License). Many Kritikadhi lessons and widgets are adapted from it; each one links to the exact source folder.</span>
- :material-bookshelf: [SLAM Handbook: From Localization and Mapping to Spatial Intelligence](https://github.com/SLAM-Handbook-contributors/slam-handbook-public-release) <span class="kb-summary">· Carlone, Kim, Barfoot, Cremers, Dellaert (eds.), Cambridge University Press · book · free</span><br><span class="kb-summary">The community reference on SLAM, free as a PDF. Factor graphs, Lie groups, robustness, dense maps, visual/lidar/radar/inertial SLAM and spatial AI. Each SLAM lesson here names the chapter to read next.</span>
- :material-code-braces: [Awesome-SLAM](https://github.com/SilenceOverflow/Awesome-SLAM) <span class="kb-summary">· Youjie Xia and contributors · code · free</span><br><span class="kb-summary">Curated list of open-source SLAM systems (visual, visual-inertial, lidar, learning-based), datasets and tutorials on Lie groups, optimisation and calibration. Last updated 2021, so newer systems are missing.</span>

<!-- /kb:resources -->
