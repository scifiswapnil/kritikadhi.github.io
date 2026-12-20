---
id: gnss
title: "GNSS"
summary: "How satellite positioning works from pseudoranges, where the metres of error come from, what DOP, CEP, RTK and TTFF mean on a receiver datasheet, and how GNSS fits into a robot's frames and filters."
difficulty: beginner
status: complete
prerequisites: ["probability-and-gaussians", "rotations-and-transforms"]
also_in: []
tags: [gnss, gps, galileo, beidou, glonass, rtk, dop, pseudorange, enu, ecef, navsatfix]
resources:
  - {title: "GPS accuracy", url: "https://archive.gps.gov/systems/gps/performance/accuracy/", by: "GPS.gov", kind: docs}
  - {title: "robot_localization: integrating GPS data", url: "https://docs.ros.org/en/melodic/api/robot_localization/html/integrating_gps.html", by: "ROS docs", kind: docs}
added: 2026-12-20
---

# GNSS

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="beginner">●○○</span> beginner &nbsp;·&nbsp; **Before this:** [Probability and Gaussians](../../../foundations/mathematics/probability-and-gaussians/index.md), [Rotations and transforms](../../../foundations/mathematics/rotations-and-transforms/index.md) &nbsp;·&nbsp; **Leads to:** [Sensor fusion](../../state-estimation/sensor-fusion/index.md)</p>

<!-- /kb:meta -->

## The idea

GPS is one **Global Navigation Satellite System**. There are four global ones: GPS (USA), GLONASS (Russia),
Galileo (EU) and BeiDou (China). A modern receiver listens to all of them at once.

Each satellite broadcasts "I am here, and it is exactly this time" from an atomic clock. Your receiver notes
when the message arrives. Travel time × speed of light = distance. Distances to several satellites whose
positions you know pin down where you are, like finding a spot from its distance to three landmarks.

The twist: your receiver's clock is cheap and wrong by an unknown amount, and light covers 300 m in one
microsecond. So the clock error is a fourth unknown next to $x, y, z$, and you need **at least four
satellites**. The measured distances are called **pseudoranges** because they include that clock error.

## The equation

For satellite $i$ at known position $\mathbf p_i$:

$$
\rho_i = \lVert \mathbf p_i - \mathbf p \rVert + c\,\delta t + \varepsilon_i
$$

Linearising around a guess and stacking all satellites gives a least-squares problem whose geometry matrix
has one row per satellite, built from the unit vector $\mathbf e_i$ pointing at it:

$$
G = \begin{bmatrix} -\mathbf e_1^\top & 1 \\ \vdots & \vdots \\ -\mathbf e_n^\top & 1 \end{bmatrix},
\qquad Q = (G^\top G)^{-1},
\qquad \sigma_\text{pos} \approx \text{DOP} \times \sigma_\text{UERE}
$$

## The equation in plain words

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| $\rho_i$ | pseudorange | measured distance to satellite $i$, polluted by our clock error |
| $\mathbf p$ | receiver position | what we want |
| $c\,\delta t$ | clock bias × speed of light | the receiver's clock error, in metres; solved for together with position |
| $\varepsilon_i$ | range error | atmosphere, orbit and clock errors, multipath, receiver noise |
| $\mathbf e_i$ | line of sight | unit vector from you to the satellite |
| $Q$ | geometry covariance | how range errors turn into position errors for this sky layout |
| DOP | dilution of precision | a multiplier: HDOP for horizontal, VDOP vertical, PDOP 3D, GDOP including time |
| UERE | user equivalent range error | the typical error on one pseudorange, a few metres for standalone GNSS |

</div>

Satellites spread across the sky give a small DOP; satellites bunched together, or all overhead in a
street between tall buildings, give a large one. Vertical is always worse than horizontal because no
satellites are below you.

## See it

Drag the satellites. Raise the elevation mask to mimic buildings or trees blocking low satellites.

<div class="kb-widget" data-widget="gnss-dop"></div>

## Where the error comes from

| Source | Typical size | Fixed by |
|---|---|---|
| Ionosphere (charged upper atmosphere slows the signal) | 1–10 m | dual-frequency receivers (L1 + L5/E5), SBAS, RTK |
| Troposphere (water vapour) | 0.5–2 m | models, RTK |
| Satellite orbit and clock | about 1 m | SBAS, PPP corrections, RTK |
| **Multipath** (signal bounces off buildings, ground, the robot) | 0.5 m to tens of m | antenna placement and ground plane, good antennas, open sky |
| Receiver noise | decimetres on code, millimetres on carrier phase | carrier-phase methods |

## Accuracy tiers

| Mode | How | Typical horizontal accuracy |
|---|---|---|
| Standalone, single frequency | code pseudoranges only | 2–5 m |
| Dual frequency | cancels most ionosphere error | about 1–2 m |
| SBAS (WAAS, EGNOS, ...) | free correction broadcasts from geostationary satellites | about 1 m |
| **RTK** (real-time kinematic) | carrier phase plus corrections from a base station within roughly 10–30 km, or an NTRIP network | 1–2 cm once "fixed" |
| PPP | precise satellite orbits and clocks, no local base | decimetres to centimetres, but takes minutes to converge |

RTK works by measuring the phase of the carrier wave (about 19 cm wavelength on L1) instead of the code.
The hard part is working out the whole number of wavelengths, called **ambiguity resolution**. A receiver
reports **float** while it is unsure (decimetre level) and **fix** when it has locked the integers
(centimetre level). Losing sight of the sky under a bridge drops you back to float.

## Reading a receiver datasheet

| Term | What it means |
|---|---|
| Constellations and bands | GPS L1/L5, Galileo E1/E5, BeiDou B1/B2, GLONASS G1. More satellites and two bands mean better DOP and less ionosphere error. |
| Horizontal accuracy, CEP | **CEP50**: half of fixes fall inside this radius. CEP95 or **2DRMS** (about 95%) is the number to plan with; it is about 2.4 × CEP50. |
| Update rate | fixes per second, 1–20 Hz. Fast robots want 10 Hz or more, plus an IMU in between. |
| TTFF | time to first fix: **cold** start (no almanac, 25–30 s or more), **warm**, **hot** (a second or two) |
| Sensitivity | in dBm, how weak a signal it can track: matters under trees and indoors-near-windows |
| Velocity accuracy | often surprisingly good (cm/s), from Doppler, and useful to a filter |
| PPS output | a pulse per second aligned to GNSS time, used to timestamp other sensors precisely |
| Heading (dual antenna) | two antennas a known distance apart give heading even when standing still |

## GNSS on a robot

- **Frames.** A fix comes as latitude, longitude, altitude on the WGS-84 ellipsoid. To use it with wheels and
  lidar, convert to Earth-centred coordinates (ECEF) and then to a local flat **ENU** frame (east, north, up)
  around a chosen origin, or to UTM. In ROS this arrives as `sensor_msgs/NavSatFix` and
  `robot_localization`'s `navsat_transform_node` does the conversion.
- **Antenna position.** The fix is where the antenna is, not the robot's centre. Put the lever arm in the
  robot's TF tree, especially for RTK.
- **Covariance.** `NavSatFix` carries a covariance; feed it, inflated, to the filter as $R$. Do not trust it
  blindly near buildings, where multipath errors are biased, not random.
- **Fusion.** GNSS is slow and jumpy but never drifts; an [IMU](../imu/index.md) is fast and smooth but drifts.
  Together they make an inertial navigation system, as in [sensor fusion](../../state-estimation/sensor-fusion/index.md),
  and a [particle filter](../../state-estimation/particle-filter/index.md) or robust EKF can reject multipath outliers.

## Worked example

A receiver shows 9 satellites with HDOP 1.2 and VDOP 2.0, and single-frequency UERE is about 3 m.

1. Horizontal 1σ: $1.2 \times 3 = 3.6$ m. Vertical 1σ: $2.0 \times 3 = 6$ m.
2. In an urban canyon only 5 satellites remain, all high in the sky, and HDOP rises to 4: now about 12 m,
   before multipath makes it worse.
3. Switch to RTK with a fixed solution and the error drops to about 2 cm. DOP still multiplies, but now
   it multiplies millimetre-level carrier noise.

## Try it yourself

1. Pick "All clustered". Drag one satellite to the opposite side of the sky near the horizon. How much does HDOP drop?
2. Pick "Urban canyon" and raise the mask to 45°. Why does the receiver lose its fix?
3. Why is VDOP almost always bigger than HDOP?
4. A datasheet gives 1.5 m CEP50. Roughly what radius will contain 95% of fixes?

## Key takeaways

- GNSS solves for position and the receiver's clock error from pseudoranges, so it needs four or more satellites.
- Position error ≈ DOP × range error: geometry matters as much as signal quality.
- Ionosphere, multipath and clocks cause metres of error; dual frequency, SBAS and RTK peel them away, down to centimetres.
- Convert to a local ENU frame, include the antenna lever arm, and fuse with an IMU for smooth, drift-free navigation.

## Learn more

<!-- kb:resources -->
- :material-book-open-variant: [GPS accuracy](https://archive.gps.gov/systems/gps/performance/accuracy/) <span class="kb-summary">· GPS.gov · docs</span>
- :material-book-open-variant: [robot_localization: integrating GPS data](https://docs.ros.org/en/melodic/api/robot_localization/html/integrating_gps.html) <span class="kb-summary">· ROS docs · docs</span>

<!-- /kb:resources -->
