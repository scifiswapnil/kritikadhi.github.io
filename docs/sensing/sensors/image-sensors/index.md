---
id: image-sensors
title: "Image sensors and shutters"
summary: "Inside the camera: how a pixel turns light into a number, global versus rolling shutter, exposure and motion blur, dynamic range, and the newer sensors robots use (event cameras, thermal, SWIR, polarisation)."
difficulty: intermediate
status: complete
prerequisites: ["cameras"]
also_in: ["sensing/computer-vision"]
tags: [camera, cmos, global shutter, rolling shutter, motion blur, hdr, dynamic range, event camera, dvs, neuromorphic, thermal, lwir, swir]
resources:
  - {title: "Event-based vision: a survey", url: "https://arxiv.org/abs/1904.08405", by: "Gallego et al., IEEE TPAMI 2020", kind: paper}
  - {title: "Event-based vision resources", url: "https://github.com/uzh-rpg/event-based_vision_resources", by: "UZH Robotics and Perception Group", kind: docs}
added: 2026-12-20
---

# Image sensors and shutters

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="intermediate">●●○</span> intermediate &nbsp;·&nbsp; **Before this:** [Cameras](../cameras/index.md) &nbsp;·&nbsp; **Also in:** [Computer Vision](../../computer-vision/index.md)</p>

<!-- /kb:meta -->

## The idea

The [Cameras](../cameras/index.md) lesson treats a camera as perfect geometry: a pinhole and some lens
distortion. This lesson opens the box and looks at the **sensor**, the chip behind the lens. How and *when*
it collects light decides whether a fast robot sees a sharp, straight world or a smeared, bent one.

Every pixel is a tiny bucket that collects photons while it is **exposed**, turns them into electrons, and
gets **read out** as a number. Three questions decide almost everything:

1. **When** is each pixel exposed? All at once (**global shutter**) or row by row (**rolling shutter**)?
2. **For how long**? Long exposure gathers more light but smears motion.
3. **How much contrast** can it hold? Bright sky and dark shadow in one frame needs a high **dynamic range**.

And then there are sensors that break the frame idea altogether: **event cameras** report only changes,
pixel by pixel, within microseconds.

## The equation

Motion blur, in pixels, for a camera with focal length $f$ (px) turning at rate $\omega$ or seeing an object
cross its view at speed $v$ and depth $Z$, during exposure $t_e$:

$$
b \approx f\,\omega\,t_e \qquad\text{or}\qquad b \approx \frac{f\,v}{Z}\,t_e
$$

Rolling-shutter skew: row $r$ of $R$ rows starts its exposure $t_r = \tfrac{r}{R}\,T_\text{read}$ late, so a
point moving at image speed $\dot u$ shifts by

$$
\Delta u = \dot u\,T_\text{read}\ \ \text{between the top and bottom rows}
$$

Dynamic range, and the event camera's firing rule:

$$
\text{DR} = 20\log_{10}\frac{N_\text{full well}}{\sigma_\text{read}}\ \text{dB}, \qquad
\big|\log I(x,t) - \log I_\text{ref}(x)\big| \ge C \ \Rightarrow\ \text{event } (x, y, t, \pm)
$$

## The equation in plain words

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| $t_e$ | exposure time | how long each pixel's bucket is open, often 0.1–20 ms |
| $b$ | motion blur | how many pixels a point smears across while the bucket is open |
| $T_\text{read}$ | readout time | how long a rolling shutter takes to go from the top row to the bottom, often 10–30 ms |
| $\Delta u$ | rolling-shutter skew | how far something moves between the first and last row: vertical lines lean, propellers bend |
| $N_\text{full well}$ | full-well capacity | the most electrons a pixel holds before it saturates (clips to white) |
| $\sigma_\text{read}$ | read noise | the noise floor in the darkest pixels |
| DR | dynamic range | the ratio from darkest to brightest usable level, in decibels; 60–70 dB is a typical camera, 120 dB+ is HDR or event |
| $C$ | contrast threshold | an event pixel fires each time its brightness changes by this fraction in log terms (about 10–30%) |
| $(x, y, t, \pm)$ | an event | which pixel, when (microsecond timestamp), and whether it got brighter or darker |

</div>

## See it: global vs rolling shutter

The same scene, captured both ways: a spinning propeller and a pole moving to the right.

<div class="kb-widget" data-widget="shutter-sim"></div>

## Global vs rolling shutter

| | Global shutter | Rolling shutter |
|---|---|---|
| How | every pixel exposed over the same interval, then stored and read out | rows exposed and read one after another |
| Fast motion | frozen, straight | skewed lines, wobble ("jello") from vibration, bent propellers |
| Flash and strobes | the whole frame sees the flash | bands across the image |
| Cost, noise, pixel size | historically larger pixels, more cost; gap now small | cheaper, smaller pixels, lower noise, most phone and webcam sensors |
| Use on robots | drones, fast arms, visual odometry, stereo, AprilTags | slow robots, inspection, high-resolution photos |

If you must use rolling shutter for visual-inertial odometry, pick a short readout time and let the
estimator model it: many VIO systems (and calibration tools such as Kalibr) can estimate a per-row time offset.

### Exposure, gain and frame rate

- **Exposure** sets blur; **gain** (ISO) amplifies the signal *and* the noise. In dim light prefer adding light
  to raising exposure on a moving robot.
- **Auto-exposure** helps humans but can confuse feature tracking when brightness jumps between frames.
  Lock it, or use a camera that reports exposure per frame.
- **Frame rate** is limited by exposure plus readout. Fast robots want 60–200 fps with short exposure.
- **Hardware trigger** lets several cameras (and an IMU) sample at the same instant. Essential for stereo.

## Event cameras

An event camera (also called a dynamic vision sensor, DVS, or neuromorphic camera) has no frames and no
shutter. Each pixel runs on its own, compares its brightness to the level at its last event, and fires
when the change passes the threshold. The output is a stream of events, each a few bytes, timestamped to the
microsecond.

What that buys:

- **Latency in microseconds** instead of tens of milliseconds, so very fast motion (drone racing, catching,
  vibration monitoring) is visible.
- **No motion blur**, because there is no exposure window.
- **Dynamic range around 120 dB**, so it works driving out of a tunnel into sunlight.
- **Low data and power when little moves**: a still scene produces almost nothing.

What it costs: no absolute brightness in a still scene, noisy events in the dark, new algorithms (you cannot
run an ordinary CNN on a raw event stream without converting it into frames, time surfaces or voxel grids),
lower resolution and higher price than frame cameras. Hybrid sensors output frames and events from the same pixels.

<div class="kb-widget" data-widget="event-camera"></div>

## Beyond visible light

| Sensor | What it sees | Why a robot uses it |
|---|---|---|
| **Thermal (LWIR, 8–14 µm)** | heat emitted by objects, using a microbolometer array; no light needed | people and animals at night, through smoke, hot spots on motors and batteries. Key spec: NETD (smallest temperature difference it can see, e.g. < 50 mK). Low resolution, and it cannot see through glass. |
| **NIR / IR-sensitive** | near-infrared, often with an IR illuminator | night vision, eye-safe active lighting, the projected pattern of depth cameras |
| **SWIR (0.9–1.7 µm)** | short-wave infrared | sees through haze better, tells materials apart (sorting, agriculture). Expensive. |
| **Polarisation** | the angle of polarised light at each pixel | glare removal, glass and water detection, surface normals |
| **Multispectral / hyperspectral** | many narrow colour bands | crop health, material sorting |
| **Depth cameras** | distance per pixel | see [Depth cameras](../depth-cameras/index.md) |

## Worked example

A drone camera with $f = 600$ px yaws at 180 °/s ($\pi$ rad/s).

1. With 5 ms exposure the blur is $600 \times \pi \times 0.005 \approx 9.4$ px. Features will smear and tracking
   will struggle. At 0.5 ms it is under 1 px.
2. With a rolling shutter of 20 ms readout, the image moves $600 \times \pi \times 0.02 \approx 38$ px between the
   top and bottom rows: every vertical edge in the picture leans.
3. An event camera on the same drone sees the edges sweep past as clean streaks of events, with timing in
   microseconds, and the estimator can integrate them with the [IMU](../imu/index.md).

## Try it yourself

1. Set the propeller to 3000 rpm. Raise the exposure until the blades become a disc. What exposure does it take?
2. Keep exposure short and raise the readout time. Why does the rolling-shutter propeller grow curved, separated blades?
3. In the event demo, lower the threshold $C$. What happens to the event count and to the noise you would
   expect in a real sensor?
4. Drop the frame camera to 10 fps and speed up the bar. Which camera could still tell you where the bar was
   at $t = 0.5$ s?

## Key takeaways

- A pixel integrates light over the exposure; long exposures blur by about $f\omega t_e$ pixels.
- Rolling shutters read rows at different times, so motion skews the image; global shutters freeze it. Prefer global shutter on fast robots.
- Dynamic range limits scenes with sun and shade; HDR and event sensors reach 120 dB and more.
- Event cameras report per-pixel log-brightness changes with microsecond latency and no blur, at the cost of new algorithms.
- Thermal, SWIR and polarisation cameras see things visible light cannot, such as people in the dark, smoke and glass.

## Learn more

<!-- kb:resources -->
- :material-file-document-outline: [Event-based vision: a survey](https://arxiv.org/abs/1904.08405) <span class="kb-summary">· Gallego et al., IEEE TPAMI 2020 · paper</span>
- :material-book-open-variant: [Event-based vision resources](https://github.com/uzh-rpg/event-based_vision_resources) <span class="kb-summary">· UZH Robotics and Perception Group · docs</span>

<!-- /kb:resources -->
