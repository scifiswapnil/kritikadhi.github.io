---
id: magnetometers
title: "Magnetometers"
summary: "Using the Earth's magnetic field as a compass: how Hall, magnetoresistive and fluxgate magnetometers work, hard and soft iron distortion, calibration by rotating the sensor, declination, tilt compensation, and why motors and steel ruin headings."
difficulty: beginner
status: complete
prerequisites: ["imu", "linear-algebra-essentials"]
also_in: []
tags: [magnetometer, compass, heading, hall effect, magnetoresistive, fluxgate, hard iron, soft iron, declination, ahrs]
resources:
  - {title: "World Magnetic Model calculators", url: "https://www.ngdc.noaa.gov/geomag/calculators/magcalc.shtml", by: "NOAA NCEI", kind: tool}
added: 2026-12-20
---

# Magnetometers

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="beginner">●○○</span> beginner &nbsp;·&nbsp; **Before this:** [IMU](../imu/index.md), [Linear algebra essentials](../../../foundations/mathematics/linear-algebra-essentials/index.md)</p>

<!-- /kb:meta -->

## The idea

A gyroscope tells you how fast you are turning, but integrated heading drifts (see [IMU](../imu/index.md)).
An accelerometer fixes roll and pitch using gravity, but gravity says nothing about which way is north. The
missing reference is the **Earth's magnetic field**: a **magnetometer** measures it on three axes, and its
horizontal part points (roughly) north. Put all three sensors together and you have an **AHRS** (attitude
and heading reference system), the "9-axis IMU" in every drone flight controller.

The field is weak, about 25 to 65 µT, and every piece of steel, every magnet and every current-carrying wire on
the robot is a rival field. So a magnetometer is easy to read and hard to trust. Most of the work is
**calibration** and **placement**.

How the chips sense it:

| Type | How | Notes |
|---|---|---|
| Hall effect | a current through a semiconductor is pushed sideways by the field, making a small voltage | cheap and common; also used as switches and in magnetic encoders |
| Magnetoresistive (AMR, TMR) | a thin film whose resistance changes with the field direction | more sensitive and lower noise than Hall; typical in IMUs |
| Fluxgate | a coil drives a core into saturation; the field shifts the symmetry | very precise, larger and costlier; used in survey and space |

## The equation

What the sensor reads, with distortions from the robot itself:

$$
\mathbf m_\text{raw} = A\,\mathbf m_\text{true} + \mathbf b + \mathbf n
$$

Calibrate by inverting it, then (for a level sensor) compute heading and correct for declination:

$$
\mathbf m = A^{-1}(\mathbf m_\text{raw} - \mathbf b), \qquad
\psi_\text{mag} = \operatorname{atan2}(-m_y,\ m_x), \qquad
\psi_\text{true} = \psi_\text{mag} + D
$$

If the sensor is tilted, first rotate $\mathbf m$ into the level frame using roll and pitch from the
accelerometer (**tilt compensation**).

## The equation in plain words

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| $\mathbf m_\text{true}$ | Earth's field in the sensor frame | what we want: points north and (in most places) steeply down |
| $\mathbf b$ | hard iron offset | magnets and magnetised steel on the robot add a fixed field that turns with it |
| $A$ | soft iron matrix | unmagnetised steel bends the Earth's field, stretching and skewing the readings (plus the sensor's own scale errors) |
| $\mathbf n$ | noise | small, compared to the above |
| $\psi$ | heading | angle from magnetic north, from the horizontal components |
| $D$ | declination | the angle between magnetic and true north where you are; from a magnetic model, it can exceed 10° |

</div>

Rotate a perfect magnetometer through every direction and its readings trace a **sphere** (a circle if you
only turn flat) centred on zero. Hard iron **shifts** that sphere; soft iron **squashes and tilts** it into an
ellipsoid. Calibration fits the ellipsoid and maps it back to a sphere.

## See it

The robot turns a full circle on flat ground. Distort the readings, then calibrate with the simple min/max
method used by many hobby tools.

<div class="kb-widget" data-widget="mag-calibration"></div>

## Calibration and placement in practice

1. **Mount it far from trouble**: away from motors, ESCs, power wires, batteries and steel screws. On drones it
   often sits on a mast with the GNSS antenna. Twist power wires so their fields cancel.
2. **Calibrate on the finished robot**: hard and soft iron belong to the robot, not the chip. Rotate it through
   as many orientations as possible (the "compass dance") and fit an ellipsoid: offset $\mathbf b$ and matrix $A$.
3. **Current compensation**: motor currents make fields that change with throttle. Flight stacks can learn a
   field-per-amp correction.
4. **Check the field strength**: if the calibrated magnitude differs a lot from the expected local value, something
   nearby is interfering. Reject the reading.
5. **Fuse, don't trust**: in a Kalman filter the magnetometer gently corrects the gyro's heading drift, with a
   large noise value and outlier rejection, as an extra measurement in [sensor fusion](../../state-estimation/sensor-fusion/index.md).
   Indoors near steel structures, many robots ignore it and rely on lidar or vision for heading.

## Datasheet words

| Term | What to know |
|---|---|
| Range | ±400 µT up to ±1600 µT or more; the Earth is about 50 µT, the rest is headroom for nearby magnets |
| Resolution, noise | sub-µT; noise sets heading jitter, e.g. 0.3 µT on a 20 µT horizontal field is about 1° |
| Offset, temperature drift | the chip's own hard-iron-like offset; drifts with temperature |
| Output data rate | 10–100 Hz is plenty for heading |
| Set/reset (AMR) | a pulse that re-magnetises the film and removes accumulated offset |

## Worked example

A rover in a place with 20 µT horizontal field has an uncorrected hard iron offset of 5 µT along its x axis.

1. Facing north, the offset adds along the field: no heading error. Facing east, the offset is at right angles
   to the field and tilts the measured vector by $\arctan(5/20) \approx 14°$.
2. So heading errors from hard iron vary with heading, up to $\arcsin(5/20) \approx 14.5°$. That is why the error
   curve in the demo is a sine wave.
3. After calibration, the residual is a degree or two, plus whatever the local declination is (look it up for
   your site and add it, or the robot's "north" will be off by that much).

## Try it yourself

1. Set only a hard iron offset. Does the shape of the circle change, or just its position? What does the
   error curve look like?
2. Add skew and calibrate. Why can min/max not remove the skew?
3. How big an offset gives 5° of worst-case heading error with a 20 µT horizontal field?
4. Near the magnetic poles the field points almost straight down. Why does a compass get worse there?

## Key takeaways

- A magnetometer gives an absolute heading reference that the gyro lacks, but the field is weak and easily distorted.
- Hard iron shifts the readings, soft iron stretches and skews them: calibrate on the finished robot by rotating it everywhere.
- Correct for declination and tilt, check the field strength, and keep it away from motors and wires.
- Fuse it in a filter with a generous noise value; indoors, other heading sources are often better.

## Learn more

<!-- kb:resources -->
- :material-wrench-outline: [World Magnetic Model calculators](https://www.ngdc.noaa.gov/geomag/calculators/magcalc.shtml) <span class="kb-summary">· NOAA NCEI · tool</span>

<!-- /kb:resources -->
