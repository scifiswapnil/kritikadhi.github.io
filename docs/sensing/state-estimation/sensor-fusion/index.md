---
id: sensor-fusion
title: "Sensor fusion"
summary: "Combine a fast, smooth but drifting IMU with a slow, noisy but drift-free GPS in one EKF, and even estimate the IMU's own biases on the fly."
difficulty: intermediate
status: draft
prerequisites: ["extended-kalman-filter", "imu", "gnss", "fourier-and-filtering"]
also_in: []
tags: [estimation, gps, imu, ins, ekf, pythonrobotics]
resources: []
added: 2026-12-20
---

# Sensor fusion

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="intermediate">●●○</span> intermediate &nbsp;·&nbsp; **Before this:** [Extended Kalman filter](../extended-kalman-filter/index.md), [IMU](../../sensors/imu/index.md), [GNSS](../../sensors/gnss/index.md), [Fourier and filtering](../../../foundations/mathematics/fourier-and-filtering/index.md)</p>

<!-- /kb:meta -->

## The idea

Every sensor has a personality:

| | IMU (accelerometer + gyro) | GPS |
|---|---|---|
| Rate | fast (100–1000 Hz) | slow (1–10 Hz) |
| Short term | smooth and precise | jumpy, metres of noise |
| Long term | drifts without bound (biases get integrated twice) | never drifts |

They fail in opposite ways, which is perfect. Let the IMU **predict** the motion at high rate, and let the
GPS **correct** the drift whenever a fix arrives. A small extra trick makes it much better: put the IMU's
**biases** into the state, so the filter learns them from the GPS corrections. Then when the GPS drops out
(a tunnel, a forest), the IMU is already calibrated and drifts far less.

This is the core of every drone autopilot and car navigation unit (an inertial navigation system, INS).

## The equation

State $\mathbf x = [p_x, p_y, v_x, v_y, \psi, b_{ax}, b_{ay}, b_g]^\top$. With IMU readings $\mathbf a_m$ (body frame) and $\omega_m$:

$$
\psi_k = \psi_{k-1} + (\omega_m - b_g)\,\Delta t,\qquad
\mathbf v_k = \mathbf v_{k-1} + R(\psi_k)\,(\mathbf a_m - \mathbf b_a)\,\Delta t,\qquad
\mathbf p_k = \mathbf p_{k-1} + \mathbf v_k\,\Delta t
$$

$$
\text{biases: } \mathbf b_k = \mathbf b_{k-1} + \text{random walk},\qquad
\text{GPS: } \mathbf z = \mathbf p + \mathbf v_\text{gps}
$$

and the standard [EKF](../extended-kalman-filter/index.md) predict/update with Jacobian $F = \partial f / \partial \mathbf x$.

## The equation in plain words

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| $\omega_m - b_g$ | corrected turn rate | gyro reading minus our current guess of its bias |
| $R(\psi)$ | rotation matrix | turns the body-frame acceleration into the world frame |
| $\mathbf a_m - \mathbf b_a$ | corrected acceleration | accelerometer reading minus its estimated bias |
| $\mathbf v,\ \mathbf p$ | velocity and position | integrate acceleration once for velocity, again for position |
| $\mathbf b$ random walk | bias model | biases change slowly, so let them wander a little each step |
| $\mathbf z = \mathbf p + \text{noise}$ | GPS model | the GPS only sees position, yet corrects velocity, heading and biases through the covariance |

</div>

The magic is in $P$: because a bias error causes a predictable pattern of position error, the off-diagonal
terms of $P$ let a GPS **position** correction fix the **bias**. Nobody measures the bias directly.

## See it

IMU at 20 Hz, GPS at 1 Hz. The red stretch of the true path is a GPS outage.

<div class="kb-widget" data-widget="gps-imu-fusion"></div>

## Worked example

An uncorrected accelerometer bias of $b = 0.04$ m/s² integrated twice gives a position error
$\tfrac12 b t^2$. After 10 s that is 2 m; after 60 s, 72 m. A gyro bias of 0.4 °/s gives 24° of heading
error after a minute, which tilts the integrated velocity and makes things worse. Fusion with GPS caps the
error near the GPS noise. In the demo below, bias estimation roughly halves the error during a 10 s outage
(about 3 m instead of about 6 m), because the IMU arrives at the tunnel already calibrated.

## Try it yourself

1. Untick "Estimate IMU biases" and compare the error during the outage. How much does bias estimation buy?
2. Make the outage 30 s long. When does the fused estimate start to drift noticeably?
3. Raise GPS noise to 5 m. Does the fused track still look smooth? Why?
4. Which state could a magnetometer correct that GPS only corrects indirectly?

## Key takeaways

- Fuse sensors with complementary errors: the IMU predicts, the GPS corrects.
- Putting sensor biases in the state lets the filter calibrate the IMU continuously.
- Correlations in the covariance let one measured quantity correct unmeasured ones.
- Real INS filters add attitude in 3D (usually as a quaternion error state), gravity and lever arms, but the structure is the same.

<p class="kb-credit">Algorithm and demo adapted from <a href="https://github.com/AtsushiSakai/PythonRobotics/tree/master/Localization/gps_imu_fusion">PythonRobotics · Localization/gps_imu_fusion</a> by Atsushi Sakai and contributors (MIT License). The widget is a browser re-implementation.</p>

## Learn more

<!-- kb:resources -->
- :material-code-braces: [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics) <span class="kb-summary">· Atsushi Sakai and contributors · code · free</span><br><span class="kb-summary">Python sample code for robotics algorithms (MIT License). Many Kritikadhi lessons and widgets are adapted from it; each one links to the exact source folder.</span>

<!-- /kb:resources -->
