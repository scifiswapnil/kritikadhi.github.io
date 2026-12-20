---
id: lidar-and-radar
title: "Lidar and radar"
summary: "How lidar measures range by timing light and radar by FMCW chirps, what channels, angular resolution, range precision, reflectivity and range resolution mean on a datasheet, and when to pick which."
difficulty: beginner
status: complete
prerequisites: ["fourier-and-filtering"]
also_in: []
tags: [lidar, radar, time of flight, fmcw, doppler, point cloud, range resolution, angular resolution]
resources: []
added: 2026-12-20
---

# Lidar and radar

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="beginner">●○○</span> beginner &nbsp;·&nbsp; **Before this:** [Fourier and filtering](../../../foundations/mathematics/fourier-and-filtering/index.md) &nbsp;·&nbsp; **Leads to:** [Occupancy grid mapping](../../localization-and-mapping/occupancy-grid-mapping/index.md), [Scan matching: ICP and NDT](../../localization-and-mapping/scan-matching/index.md), [Point cloud sampling and normals](../../computer-vision/point-cloud-processing/index.md)</p>

<!-- /kb:meta -->

## The idea

Both sensors shout and listen for the echo, like a bat.

- **Lidar** sends short pulses of infrared laser light and times how long each takes to bounce back. A
  spinning mirror or head sweeps the beam around, so you get hundreds of thousands of precise distance
  measurements per second: a **point cloud**. It sees shape very well, but not colour, and struggles in fog,
  heavy rain, dust and on black or mirror-like surfaces.
- **Radar** sends radio waves (77 GHz on cars, 60 GHz for indoor sensors). Radio passes through fog, rain,
  dust and darkness, and the echo's frequency shift tells you each target's **speed** directly. But the
  beams are wide, so the picture is blurry: a few hundred points per frame, not a detailed shape.

Robots use lidar for mapping and localisation ([scan matching](../../localization-and-mapping/scan-matching/index.md),
[occupancy grids](../../localization-and-mapping/occupancy-grid-mapping/index.md)) and obstacle shapes; cars add
radar for robust long-range detection and speed in bad weather.

## The equation

Lidar (pulsed time of flight):

$$
r = \frac{c\,\Delta t}{2}, \qquad s \approx r\,\Delta\theta
$$

Radar (FMCW: the transmitter sweeps frequency with slope $S$ over bandwidth $B$):

$$
r = \frac{c\,f_b}{2S}, \qquad \Delta r = \frac{c}{2B}, \qquad v = \frac{\lambda\,f_d}{2}
$$

## The equation in plain words

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| $\Delta t$ | round-trip time | out and back, hence the divide by 2. 1 m of range is 6.7 ns. |
| $c$ | speed of light | 3 × 10⁸ m/s, for both light and radio |
| $\Delta\theta$ | angular resolution | angle between neighbouring beams |
| $s$ | point spacing | gap between points on a surface at range $r$; objects smaller than this can be missed |
| $S$ | chirp slope | how fast the radar's frequency ramps, in Hz per second |
| $f_b$ | beat frequency | the echo comes back a little later, so it is at a slightly different frequency than what is being sent now; the difference is proportional to range |
| $B$ | sweep bandwidth | how wide the frequency ramp is; 4 GHz gives 3.75 cm range resolution |
| $\Delta r$ | range resolution | how close two targets can be and still be seen as two |
| $f_d,\ \lambda$ | Doppler shift, wavelength | a moving target shifts the echo's frequency; at 77 GHz, $\lambda \approx 3.9$ mm |

</div>

## See it

A 2D lidar in a room. Change the angular resolution and watch the points thin out with distance.

<div class="kb-widget" data-widget="lidar-scan"></div>

## Lidar datasheet words

| Term | What to know |
|---|---|
| 2D vs 3D, channels | a 2D lidar scans one plane (great for indoor AMRs); 3D lidars stack 16 to 128 **channels** (beams) at different vertical angles |
| Field of view | horizontal (often 360° for spinning units, 60–120° for solid-state) and vertical (e.g. 30–45°) |
| Angular resolution | horizontal and vertical spacing of beams. Vertical is usually much coarser on spinning units. |
| Range and reflectivity | quoted like "100 m at 10% reflectivity". Dark tyres and black cars reflect 5–10%, white walls 80%+. Ignore ranges quoted without a reflectivity. |
| Range accuracy vs precision | accuracy: bias from the true distance. Precision: the jitter (σ) between repeated shots, typically 1–3 cm. |
| Points per second, rotation rate | 5–20 Hz spins. Faster spin = more frames but coarser horizontal resolution. |
| Wavelength | 905 nm (cheaper silicon detectors, power limited for eye safety) vs 1550 nm (more power allowed, longer range, costlier). Check the laser safety class (Class 1 is eye-safe). |
| Multiple returns | a beam can hit a leaf edge and the wall behind; dual-return lidars report both. |
| Solid-state, MEMS, flash, FMCW | no big spinning head; see [Kinds of lidar today](#kinds-of-lidar-today) below. |

**Motion distortion.** A spinning lidar takes 50–100 ms per turn. If the robot moves during the turn, the
scan is smeared. Good pipelines **deskew** each point using the [IMU](../imu/index.md) or odometry pose at
the instant it was measured. Then come [point cloud processing](../../computer-vision/point-cloud-processing/index.md)
and [clustering and shape fitting](../../computer-vision/lidar-object-fitting/index.md).

## Kinds of lidar today

The old picture of a lidar is a spinning bucket on a car roof. Today there are several ways to point the beam
and several ways to measure the range.

**How the beam is steered**

| Type | How it works | Good at | Watch out for |
|---|---|---|---|
| Mechanical spinning | a stack of lasers and detectors (16–128 channels) rotates 10–20 times a second | 360° view, mature, the robotics workhorse | moving parts, size, motion distortion per turn |
| Non-repetitive / prism scanning | rotating prisms trace a rosette pattern that fills in over time | cheap, dense coverage if you wait, popular for mapping | sparse in one short frame; accumulate scans |
| MEMS mirror | a tiny tilting mirror steers one or a few beams | small, no big spinning part, automotive forward lidar | limited field of view per unit |
| Optical phased array (OPA) | steers light electronically, like a phased-array radar | truly solid state, no moving parts | still early; range and beam quality are improving |
| Flash | lights the whole scene at once and images it on a 2D detector array | no scanning, no motion distortion, very compact | short range, because the light is spread out |
| Digital / SPAD array | 2D arrays of single-photon detectors read like a camera sensor | camera-like resolution and simplicity, falling cost | sunlight noise, needs clever histogram processing |

**How the range is measured**

| Method | Idea | What it adds |
|---|---|---|
| Pulsed time of flight | time a short pulse out and back, $r = c\Delta t/2$ | simple, long range; most lidars |
| SPAD photon counting | count single photons over many pulses and build a histogram | very sensitive, cheap silicon, works with low laser power |
| FMCW (frequency modulated continuous wave) | sweep the laser's frequency, mix the echo with the outgoing light, like FMCW radar | **velocity of every point** from Doppler, immunity to sunlight and other lidars' light |

**Other trends worth knowing**: lidars that output a camera-like intensity or ambient image alongside depth,
so image networks can run on lidar data; 1550 nm units with longer range at eye-safe power; and very small
multi-zone dToF sensors (8×8 zones, a few metres) used as cheap proximity "lidars" on small robots. The
[Depth cameras](../depth-cameras/index.md) lesson covers SPAD direct ToF in more detail.

## Radar datasheet words

| Term | What to know |
|---|---|
| Band | 24 GHz (older, narrow), 60 GHz (indoor, presence), **77–81 GHz** (automotive and robotics, up to 4 GHz of bandwidth) |
| Range resolution | $c/2B$: 3.75 cm at 4 GHz, 75 cm at 200 MHz |
| Velocity resolution | how finely Doppler separates speeds, set by how long a frame lasts |
| Angular resolution | set by the number of virtual antennas; often several degrees, which is why radar images look blobby |
| Max range vs RCS | radar cross section: how "big" a target looks to radar. A car is about 10 m², a person about 1 m². |
| 4D imaging radar | adds elevation and many more antennas: range, azimuth, elevation and velocity per point |
| Interference and ghosts | metal surfaces cause multipath "ghost" targets; filter them with tracking |

## Worked example

**Lidar.** A 3D lidar with 0.2° horizontal resolution: at 50 m, neighbouring points are
$50 \times 0.2 \times \pi/180 \approx 17$ cm apart horizontally. With 2° between channels vertically, they are
1.7 m apart vertically. A pedestrian at 50 m is hit by only a couple of rows. To time 2 cm of range precision,
the electronics must resolve the round trip to about 130 picoseconds.

**Radar.** A 77 GHz radar sweeps $B = 1$ GHz in 50 µs, so $S = 2\times10^{13}$ Hz/s. A target at 30 m gives a
beat frequency $f_b = 2 S r / c = 4$ MHz. Range resolution is $c/2B = 15$ cm. A car approaching at 20 m/s
shifts the echo by $f_d = 2v/\lambda \approx 10.3$ kHz, which the radar measures directly in one frame.

## Lidar or radar?

| | Lidar | Radar | Camera |
|---|---|---|---|
| Shape detail | excellent | poor | excellent (2D) |
| Distance | excellent | good | poor without stereo |
| Speed per target | only FMCW lidar | direct, excellent | from tracking |
| Fog, rain, dust, dark | degrades | robust | degrades; needs light |
| Cost | medium to high | low | low |

Most outdoor robots use more than one, and fuse them in a filter; see [sensor fusion](../../state-estimation/sensor-fusion/index.md).

## Try it yourself

1. Set the angular resolution to 2° and move the lidar to a far corner. Which box nearly disappears?
2. Raise the range noise to 15 cm. Could you still fit a straight line to a wall? What about detect a doorway?
3. What sweep bandwidth would a radar need for 10 cm range resolution? (1.5 GHz.)
4. Why can a radar measure a car's speed in one frame, while a lidar needs two frames?

## Key takeaways

- Lidar times light ($r = c\Delta t/2$) and gives dense, precise shape; point spacing grows with range as $r\Delta\theta$.
- Radar ramps frequency (FMCW): beat frequency gives range, Doppler gives speed, bandwidth sets range resolution ($c/2B$).
- Read lidar ranges together with reflectivity, and separate accuracy (bias) from precision (jitter).
- Lidar sees shape, radar sees through weather and measures speed; robots often use both.

## Learn more

<!-- kb:resources -->
*Nothing yet.*

<!-- /kb:resources -->
