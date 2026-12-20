---
id: optical-flow-sensors
title: "Optical flow sensors"
summary: "How a tiny downward-looking camera (the same idea as an optical mouse) measures a drone's or robot's speed over the ground, why it needs a height sensor and a gyro, and where it fails."
difficulty: intermediate
status: complete
prerequisites: ["imu", "cameras"]
also_in: []
tags: [optical flow, flow sensor, drone, velocity, px4, ardupilot, gps-denied, rangefinder]
resources:
  - {title: "Optical flow (PX4 user guide)", url: "https://docs.px4.io/main/en/sensor/optical_flow.html", by: "PX4", kind: docs}
added: 2026-12-20
---

# Optical flow sensors

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="intermediate">●●○</span> intermediate &nbsp;·&nbsp; **Before this:** [IMU](../imu/index.md), [Cameras](../cameras/index.md)</p>

<!-- /kb:meta -->

## The idea

An optical mouse has a tiny camera that photographs the desk thousands of times a second and works out how
far the texture slid between pictures. Point the same kind of chip at the ground under a drone and it
measures how fast the ground is sliding past. That is **optical flow**: apparent motion of the image, in
radians per second.

Flow alone has two problems:

1. **It does not know the height.** Ground sliding past at 1 rad/s could be a drone at 1 m going 1 m/s, or at
   10 m going 10 m/s. So flow sensors come paired with a **rangefinder** (a small lidar or ToF sensor) pointing
   down.
2. **Tilting also moves the image.** When the drone pitches forward to accelerate, the camera rotates and the
   ground appears to move even if the drone has not moved yet. The [gyro](../imu/index.md) measures that
   rotation, so we subtract it.

With both, a flow sensor gives velocity over the ground, which lets a drone hold position indoors or under a
bridge without GPS. Ground robots use the same idea on the floor to catch wheel slip.

## The equation

For a downward camera at height $h$ moving forward at $v$ while pitching at rate $\omega$:

$$
\varphi = \frac{v}{h} + \omega + n
$$

so the velocity estimate is

$$
\hat v = h_\text{meas}\,\big(\varphi - \omega_\text{gyro}\big)
$$

In pixels per frame for a sensor with focal length $f$ (px) and frame rate $F$: $\Delta u = f\,\varphi / F$.

## The equation in plain words

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| $\varphi$ | measured flow | how fast the ground texture slides across the image, in rad/s |
| $v/h$ | translational flow | the part that tells us speed; the same speed looks slower from higher up |
| $\omega$ | rotational flow | the camera rotating makes the image move regardless of height |
| $n$ | flow noise | from poor texture, low light or blur |
| $h_\text{meas}$ | measured height | from the downward rangefinder; a 10% height error is a 10% speed error |
| $\omega_\text{gyro}$ | gyro rate | used to remove the rotational part |

</div>

## See it

A drone speeds up and slows down by pitching. Turn off the gyro compensation and watch the pitch changes
masquerade as motion; then raise the height and see the noise grow.

<div class="kb-widget" data-widget="optical-flow"></div>

## What the datasheet and setup guides talk about

| Term | What to know |
|---|---|
| Field of view, resolution | small (e.g. 30×30 px, 40° FOV) and fast: it only needs texture, not a picture |
| Frame rate | hundreds to thousands of frames per second, so the image moves only a few pixels per frame |
| Max flow rate | rad/s beyond which tracking is lost: low altitude plus high speed can exceed it |
| Minimum distance | many chips need a few centimetres to focus; below that, flow is wrong |
| Surface quality / quality metric | how much texture it sees, 0–255. Reject measurements with low quality. |
| Lighting | needs light and texture: fails over plain floors, still water, snow, and in the dark (some modules add an LED or IR light) |
| Rangefinder pairing | ToF or small lidar, with its own range limits (often a few metres indoors, more outdoors) |
| Orientation and offset | mounting yaw and position on the frame must be set, or the velocity comes out rotated |

On PX4 and ArduPilot the flow sensor feeds the EKF directly; the filter does the gyro compensation and uses
the rangefinder for height, much like the fusion in [Sensor fusion](../../state-estimation/sensor-fusion/index.md)
but with flow instead of GPS.

## Worked example

A drone hovers at $h = 2$ m, then pitches forward at 0.3 rad/s while still almost stationary.

1. Without gyro compensation, $\hat v = 2 \times 0.3 = 0.6$ m/s of fake forward speed. The position controller
   would brake against motion that is not happening.
2. With compensation, the gyro removes the 0.3 rad/s and $\hat v \approx 0$.
3. Flying at 3 m/s at 2 m gives 1.5 rad/s of flow. If the flow noise is 0.05 rad/s, the speed noise is
   $2 \times 0.05 = 0.1$ m/s. At 15 m the same sensor gives 0.75 m/s of noise: flow sensors work best low down.

## Try it yourself

1. Untick the gyro box. Where in the flight are the errors biggest, and why there?
2. Set a +20% range sensor error. Does it cause an offset or a scaling of the speed?
3. Raise the height to 15 m. What happens to the noise? Why do drones switch to GPS or visual odometry high up?
4. Why might a flow sensor read nonsense over a calm lake, and what should the EKF do about it?

## Key takeaways

- Optical flow measures how fast the image slides, $\varphi = v/h + \omega$: speed over height, plus rotation.
- It needs a rangefinder for height and a gyro to remove the rotational part.
- Speed noise grows with height, and texture and light are essential: check the quality metric.
- Fused in an EKF it gives GPS-free velocity for indoor and low-altitude flight, and slip detection for ground robots.

## Learn more

<!-- kb:resources -->
- :material-book-open-variant: [Optical flow (PX4 user guide)](https://docs.px4.io/main/en/sensor/optical_flow.html) <span class="kb-summary">· PX4 · docs</span>

<!-- /kb:resources -->
