---
id: imu
title: "IMU"
summary: "What an accelerometer and gyroscope really measure, how to read an IMU datasheet (noise density, random walk, bias instability, Allan deviation) and how to pick one for your robot."
difficulty: beginner
status: complete
prerequisites: ["probability-and-gaussians", "calculus-essentials"]
also_in: []
tags: [imu, accelerometer, gyroscope, magnetometer, mems, allan variance, noise, datasheet]
resources:
  - {title: "IMU noise model (Kalibr wiki)", url: "https://github.com/ethz-asl/kalibr/wiki/IMU-Noise-Model", by: "ETH Zurich ASL", kind: docs}
  - {title: "allan_variance_ros", url: "https://github.com/ori-drs/allan_variance_ros", by: "Oxford Robotics Institute", kind: code}
  - {title: "An introduction to inertial navigation (UCAM-CL-TR-696)", url: "https://www.cl.cam.ac.uk/techreports/UCAM-CL-TR-696.pdf", by: "Oliver Woodman", kind: paper}
added: 2026-12-20
---

# IMU

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="beginner">●○○</span> beginner &nbsp;·&nbsp; **Before this:** [Probability and Gaussians](../../../foundations/mathematics/probability-and-gaussians/index.md), [Calculus essentials](../../../foundations/mathematics/calculus-essentials/index.md) &nbsp;·&nbsp; **Leads to:** [IMU preintegration and visual-inertial odometry](../../localization-and-mapping/imu-preintegration/index.md), [Magnetometers](../magnetometers/index.md), [Pressure and temperature sensors](../pressure-and-temperature-sensors/index.md), [Optical flow sensors](../optical-flow-sensors/index.md), [Sensor fusion](../../state-estimation/sensor-fusion/index.md)</p>

<!-- /kb:meta -->

## The idea

An **inertial measurement unit** is the robot's inner ear. Close your eyes on a train and you can still
feel it speed up, brake and turn. An IMU does the same with two kinds of sensor on three axes each:

- **Accelerometer**: a tiny proof mass on springs. When the box accelerates, the mass lags behind and the
  springs stretch. It reports **specific force**, which is acceleration *minus gravity*. That is why an IMU
  lying still on a table reads about **+9.81 m/s² upwards**, and an IMU in free fall reads zero.
- **Gyroscope**: a vibrating structure that gets pushed sideways (the Coriolis effect) when the box rotates.
  It reports **angular rate** in °/s or rad/s, not angle.
- Often a **magnetometer** too (a "9-axis" or 9-DoF IMU), which senses the Earth's magnetic field like a
  compass, so heading does not drift. It is easily fooled by motors, steel and current-carrying wires.

The catch: to get angle you integrate the gyro once, and to get position you integrate the accelerometer
**twice**. Every tiny error is integrated too, so an IMU alone drifts. Understanding *how* it drifts is
what the datasheet is for, and it is exactly what a [Kalman filter](../../state-estimation/kalman-filter/index.md)
needs to know.

## The equation

A standard measurement model, per axis, for the gyro and accelerometer:

$$
\omega_m = (1 + s_g)\,\omega + b_g + n_g, \qquad \dot b_g = n_{bg}
$$

$$
\mathbf a_m = R^\top(\mathbf a - \mathbf g) + \mathbf b_a + \mathbf n_a, \qquad \dot{\mathbf b}_a = \mathbf n_{ba}
$$

Integrating white noise gives a **random walk**: its spread grows with the square root of time,

$$
\sigma_\theta(t) = N\sqrt{t} \quad(\text{gyro, angle random walk}),\qquad
\sigma_v(t) = \text{VRW}\sqrt{t} \quad(\text{accelerometer, velocity random walk})
$$

and the **Allan deviation** summarises all of it in one curve against averaging time $\tau$:

$$
\sigma^2(\tau) = \frac{N^2}{\tau} + \frac{2\ln 2}{\pi}\,B^2 + \frac{K^2\,\tau}{3}
$$

## The equation in plain words

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| $\omega_m,\ \mathbf a_m$ | raw readings | what the chip reports |
| $\omega,\ \mathbf a$ | true motion | what really happened |
| $s_g$ | scale factor error | the gyro says 101 °/s when you turn at 100 °/s |
| $b_g,\ \mathbf b_a$ | bias | the reading you get when nothing is moving; it is not constant |
| $\dot b = n_b$ | bias random walk | the bias itself wanders slowly (rate random walk for a gyro) |
| $n_g,\ \mathbf n_a$ | white noise | fresh random fuzz on every sample |
| $R^\top(\mathbf a - \mathbf g)$ | specific force in the sensor frame | the accelerometer cannot tell gravity from acceleration |
| $N$ | angle random walk (ARW) | how fast the angle wanders after integrating the gyro's white noise |
| $\text{VRW}$ | velocity random walk | the same for velocity from the accelerometer: this is the accelerometer's "random walk noise" |
| $B$ | bias instability | the best the bias can be pinned down by averaging; the flat bottom of the Allan curve |
| $K$ | rate random walk | how fast the bias drifts away over long times |

</div>

So: short averages are dominated by white noise ($N$, slope $-\tfrac12$ on a log-log plot), long ones by
the wandering bias ($K$, slope $+\tfrac12$), and in between sits a floor ($B$) that is the best you can do.

## Reading an IMU datasheet

Every term above appears in a datasheet, but under many names and units. Here is the decoder ring.

| Datasheet line | Typical units | What it means for your robot |
|---|---|---|
| Full-scale range (FSR) | ±g, ±°/s | largest motion it can measure before clipping. A crash or a spinning drone can saturate ±2 g or ±250 °/s. Larger ranges are coarser. |
| Sensitivity, resolution | LSB/g, LSB/(°/s) | how many counts one unit is worth. Rarely the limit: noise is. |
| Output data rate (ODR), bandwidth | Hz | how often you get a sample, and the internal low-pass filter cutoff. Noise grows with bandwidth. |
| **Noise density** (gyro) | °/s/√Hz | white noise level. Multiply by 60 to get **ARW** in °/√h. Per-sample noise is density × √(bandwidth). |
| **Noise density** (accel) | µg/√Hz | white noise level. × 9.81×10⁻⁶ × 60 gives **VRW** in m/s/√h. |
| Angle / velocity random walk | °/√h, m/s/√h | the same white noise, quoted after integration. |
| **Bias instability** (in-run) | °/h, µg | Allan minimum: how stable the bias is while running. The headline number for navigation. |
| Bias repeatability, turn-on bias | °/s, mg | how different the bias is each time you power up. Calibrate it out at start-up if you can. |
| Bias temperature coefficient | °/s/°C, mg/°C | bias shift as the board warms. Often the biggest real-world error on cheap parts. |
| Scale factor error, non-linearity | %, ppm | gain error. Matters when you turn a lot: 1% of 3600° is 36°. |
| Cross-axis sensitivity, misalignment | %, mrad | one axis leaks into another because the axes are not perfectly square. |
| Rate / acceleration random walk | °/h/√h, m/s²/√h | the long-term bias wander $K$. Many consumer datasheets omit it, so measure it. |
| g-sensitivity (gyro) | °/s/g | the gyro reading shifts under acceleration or vibration. |
| Shock survival, vibration rectification | g | robustness; vibration can turn into a fake bias. |

### Classes of IMU, roughly

Ballpark numbers for the gyro, which usually limits performance:

| Class | Example use | Bias instability | Angle random walk |
|---|---|---|---|
| Consumer MEMS | phones, hobby drones | 3–20 °/h | 0.2–0.5 °/√h |
| Industrial MEMS | AGVs, robot arms, mapping rigs | 0.5–5 °/h | 0.1–0.3 °/√h |
| Tactical | survey, guided systems | 0.05–1 °/h | 0.02–0.1 °/√h |
| Navigation (FOG, ring laser) | aircraft, ships, submarines | < 0.01 °/h | < 0.005 °/√h |

Each class is roughly ten times better and many times more expensive than the one above it.

## See it

The left plot is the Allan deviation built from the three datasheet numbers. The right plot integrates a
gyro sitting perfectly still for ten minutes, five times with different noise. Change one term at a time.

<div class="kb-widget" data-widget="imu-allan"></div>

You can **measure** this curve for your own IMU: log it lying still for a few hours, then run a tool such
as `allan_variance_ros`. Read $N$ off the $-\tfrac12$ line at $\tau = 1$ (in hours, when $N$ is in °/√h),
$B$ as the minimum divided by 0.664, and $K$ off the $+\tfrac12$ line at $\tau = 3$.

## Worked example

**Accelerometer.** A datasheet says noise density 100 µg/√Hz and the bias is uncompensated at 1 mg.

1. VRW $= 100\times10^{-6} \times 9.81 \times 60 \approx 0.059$ m/s/√h.
2. After 60 s (1/60 h), the velocity error from noise alone is $0.059\sqrt{1/60} \approx 0.008$ m/s. Tiny.
3. The bias of 1 mg $= 0.0098$ m/s² integrated twice gives $\tfrac12 b t^2 = \tfrac12 (0.0098)(60^2) \approx 17.7$ m.

The bias wins by a mile. That is why **filters estimate the bias** as part of the state, as in the
[GPS+IMU sensor fusion](../../state-estimation/sensor-fusion/index.md) lesson. Note too that a tilt error of
just 1 mrad (0.06°) leaks $9.81\times0.001 \approx 1$ mg of gravity into the horizontal axes: attitude
error and accelerometer bias look the same.

**Gyro.** ARW 0.3 °/√h, bias instability 5 °/h. Over 10 minutes the noise gives $0.3\sqrt{1/6}\approx0.12°$
of heading wander, while a bias left at 5 °/h gives $0.83°$. Again, bias first.

### Turning the datasheet into filter noise

A Kalman filter's process noise $Q$ comes straight from these numbers. For a gyro sampled every $\Delta t$:

$$
\sigma_{\omega,\text{per sample}} = \frac{\text{density}}{\sqrt{\Delta t}}, \qquad
\sigma_{b,\text{per step}} = K\sqrt{\Delta t}
$$

(with density in rad/s/√Hz and $K$ in rad/s/√s). This is exactly the "continuous-time noise density" and
"bias random walk" that tools such as Kalibr, VINS and OpenVINS ask for in their config files. In practice
people inflate the datasheet values two to ten times to cover vibration, temperature and unmodelled effects.
In ROS, `sensor_msgs/Imu` carries these as the covariance fields next to each reading.

## Choosing an IMU

Ask, in this order:

1. **Range.** Will anything exceed the full scale? Fast arms, crashes and propeller vibration need headroom.
2. **How long must it coast alone?** If another sensor (GNSS, wheel odometry, camera, lidar) corrects it every
   few milliseconds, a consumer part is fine. If it must dead-reckon through a tunnel for a minute, bias
   instability and temperature drift decide everything.
3. **Bias instability and temperature coefficient** before noise density, for anything that integrates.
4. **Vibration.** Mount it on soft dampers away from motors, and check g-sensitivity and vibration rectification.
5. **Timing.** Hardware timestamps, a sync pin, and a steady output rate matter for fusion with cameras.
6. **Factory calibration.** Pre-calibrated, temperature-compensated modules save a lot of work.

## Try it yourself

1. Set $K = 0$ and $B$ small. Which slope is left on the Allan plot, and how does the heading error grow?
2. Raise $K$ to 40. At what averaging time does the curve start rising? What does that tell you about how
   long you should average a still IMU to estimate its bias?
3. Add an uncorrected bias of 20 °/h. Compare the heading error after 10 minutes to the noise envelope.
4. A gyro datasheet says 0.005 °/s/√Hz. What is its ARW in °/√h? (Answer: 0.3.)

## Key takeaways

- An accelerometer measures specific force (it feels gravity); a gyroscope measures rate, not angle.
- White noise integrates into a random walk that grows as $\sqrt t$; a bias integrates into an error that grows as $t$ (angle) or $t^2$ (position).
- The Allan deviation plot reads off ARW/VRW, bias instability and rate random walk in one picture.
- For anything that dead-reckons, bias stability and temperature drift matter more than noise density.
- Those numbers go straight into the $Q$ matrix of the [EKF](../../state-estimation/extended-kalman-filter/index.md) that fuses the IMU with other sensors.

## Learn more

<!-- kb:resources -->
- :material-book-open-variant: [IMU noise model (Kalibr wiki)](https://github.com/ethz-asl/kalibr/wiki/IMU-Noise-Model) <span class="kb-summary">· ETH Zurich ASL · docs</span>
- :material-code-braces: [allan_variance_ros](https://github.com/ori-drs/allan_variance_ros) <span class="kb-summary">· Oxford Robotics Institute · code</span>
- :material-file-document-outline: [An introduction to inertial navigation (UCAM-CL-TR-696)](https://www.cl.cam.ac.uk/techreports/UCAM-CL-TR-696.pdf) <span class="kb-summary">· Oliver Woodman · paper</span>

<!-- /kb:resources -->
