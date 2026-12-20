---
id: ultrasonic-and-proximity
title: "Ultrasonic and proximity sensors"
summary: "The cheap short-range sensors on almost every robot: ultrasonic rangers (wide cones, temperature-dependent sound speed, invisible slanted walls), single-point infrared and ToF rangers, and on/off proximity, bump and cliff sensors."
difficulty: beginner
status: complete
prerequisites: []
also_in: []
tags: [ultrasonic, sonar, proximity, infrared, ir, tof, rangefinder, bump sensor, cliff sensor, inductive, capacitive]
resources: []
added: 2026-12-20
---

# Ultrasonic and proximity sensors

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="beginner">●○○</span> beginner</p>

<!-- /kb:meta -->

## The idea

Not every robot needs a lidar. A robot vacuum, a parking-assist bumper, or a hobby rover gets by with a few
cheap sensors that answer a simpler question: **is something close, and roughly how close?**

- **Ultrasonic rangers** (sonar) chirp a burst of sound above hearing (often 40 kHz) and time the echo, like a
  bat. Cheap, work on glass and in the dark, but the beam is a wide **cone** and the sound speed depends on the
  air temperature.
- **Single-point optical rangers**: an infrared spot measured by **triangulation** (older analog IR sensors),
  or a tiny **time-of-flight** chip that times a laser pulse (millimetre-ish precision over a few metres).
- **Proximity switches** just say yes or no: **inductive** (senses metal), **capacitive** (senses almost
  anything, including through plastic), **photoelectric** beams, and simple **bump** switches.
- **Cliff sensors**: downward IR sensors that notice the floor has gone away, so a vacuum does not fall down
  the stairs.

## The equation

$$
r = \frac{c\,\Delta t}{2}, \qquad c \approx 331.3 + 0.606\,T \ \ [\text{m/s},\ T\text{ in °C}]
$$

The cone means the echo can come from anywhere across the beam. At range $r$ with full beam angle $\beta$, the
spot is about

$$
w \approx 2\,r\,\tan\frac{\beta}{2}
$$

wide. And a smooth surface only echoes back if it faces the sensor within a few degrees (specular reflection).

## The equation in plain words

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| $\Delta t$ | echo time | out and back, so divide by 2; about 5.8 ms per metre of range |
| $c$ | speed of sound | 343 m/s at 20 °C, faster in warm air: about 0.17% per °C |
| $T$ | air temperature | assume the wrong one and every reading is scaled wrong |
| $\beta$ | beam angle | often 15–60°; wide beams catch more but locate less |
| $w$ | spot width | how wide an area "the distance" could have come from |

</div>

## See it

The sensor reports the distance to the *first* echo anywhere in its cone, not straight ahead. The slanted
smooth wall acts like a mirror and sends the sound away.

<div class="kb-widget" data-widget="ultrasonic-beam"></div>

## Quirks you will meet

| Quirk | Why | What to do |
|---|---|---|
| Phantom close readings | the cone catches a table leg off to the side | narrower beam, several sensors, or treat the reading as "something within this arc" |
| Missing walls | smooth surfaces at a slant reflect away (specular) | do not trust "no echo" as "free space" |
| Soft materials vanish | curtains, foam and fur absorb sound | add another sensor type |
| Blind zone | the transducer is still ringing right after it chirps | usually the first 2–20 cm cannot be measured |
| Crosstalk | several sonars hear each other's chirps | fire them in turn, or use coded chirps |
| Slow update | sound is slow: 5 m and back takes 29 ms | a few readings per second per sensor at long range |

Robots handle these with probability: a sonar reading is a cone-shaped "something is on this arc, and the
space before it is probably free", which is exactly how early [occupancy grid mapping](../../localization-and-mapping/occupancy-grid-mapping/index.md)
was invented.

## Optical rangers and proximity switches

| Sensor | Range | Notes |
|---|---|---|
| IR triangulation | 4–150 cm | analog output, non-linear (roughly $1/r$), affected by colour and sunlight |
| Single-zone ToF laser | up to 2–4 m | narrow beam (about 25°), mm-level resolution, small and cheap |
| Multi-zone ToF | up to about 4 m | 4×4 or 8×8 zones: a tiny depth camera, see [Depth cameras](../depth-cameras/index.md) |
| Small lidar rangefinders | up to tens of metres | single beam; used as drone altimeters with [optical flow](../optical-flow-sensors/index.md) |
| Inductive proximity | a few mm | metal only; used for homing and end stops in industry |
| Capacitive proximity | a few mm to cm | any material; also used in safety skins |
| Bump and cliff sensors | contact / floor gap | the last line of defence on mobile robots |

## Worked example

A rover's sonar is calibrated for 20 °C but it is 35 °C outside.

1. Actual $c = 331.3 + 0.606 \times 35 = 352.5$ m/s; assumed $c = 343.4$ m/s.
2. A wall really 3 m away gives $\Delta t = 6/352.5 = 17.0$ ms. The sensor reports $343.4 \times 0.0170 / 2 = 2.92$ m,
   8 cm short (2.6%).
3. With a 30° beam at 3 m, the echo could have come from anywhere across a $2 \times 3 \times \tan 15° \approx 1.6$ m wide
   arc. Temperature error is small next to that.

## Try it yourself

1. Narrow the beam to 10°. Can you hide the post from the sensor? Widen it to 60°: what does it see now?
2. Turn the sensor to face the slanted wall square-on. Why does the wall suddenly appear?
3. Set a 25 °C difference between real and assumed temperature. How big is the error at 2 m?
4. Why do robot vacuums use several sonars or IR sensors around the bumper instead of one in front?

## Key takeaways

- Ultrasonic sensors time echoes of sound: cheap and work on glass and in the dark, but with a wide cone and a blind zone.
- The reading is the nearest echo anywhere in the cone; slanted smooth surfaces and soft materials can be invisible.
- Sound speed changes with temperature (about 0.6 m/s per °C); compensate if you need centimetres.
- Small ToF rangers and proximity, bump and cliff sensors cover the gaps cheaply. Combine several types.

## Learn more

<!-- kb:resources -->
*Nothing yet.*

<!-- /kb:resources -->
