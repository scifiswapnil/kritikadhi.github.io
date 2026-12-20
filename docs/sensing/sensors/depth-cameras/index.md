---
id: depth-cameras
title: "Depth cameras"
summary: "The three ways a camera can measure distance at every pixel (active stereo, structured light, time of flight), how indirect and direct ToF work, why phase wraps, and the artefacts to expect: flying pixels, multipath, sunlight and dark surfaces."
difficulty: intermediate
status: complete
prerequisites: ["cameras"]
also_in: ["sensing/computer-vision"]
tags: [depth camera, rgbd, time of flight, tof, itof, dtof, spad, structured light, active stereo, point cloud]
resources:
  - {title: "Time-of-flight cameras: an introduction (SLOA190)", url: "https://www.ti.com/lit/wp/sloa190b/sloa190b.pdf", by: "Texas Instruments", kind: paper}
added: 2026-12-20
---

# Depth cameras

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="intermediate">●●○</span> intermediate &nbsp;·&nbsp; **Before this:** [Cameras](../cameras/index.md) &nbsp;·&nbsp; **Also in:** [Computer Vision](../../computer-vision/index.md) &nbsp;·&nbsp; **Leads to:** [Dense maps: TSDF and distance fields](../../localization-and-mapping/dense-mapping/index.md)</p>

<!-- /kb:meta -->

## The idea

An ordinary camera throws away distance. A **depth camera** (RGB-D camera) gives it back: every pixel holds
a distance, so one frame is already a 3D [point cloud](../../computer-vision/point-cloud-processing/index.md).
Robot arms use them to grasp, mobile robots to avoid obstacles they cannot see with a flat 2D lidar, and
phones to blur backgrounds.

There are three main ways to do it, and all of them bring their **own light**, usually invisible near-infrared:

1. **Active stereo**: two cameras plus a projector that sprays a random dot pattern, so even a blank wall has
   texture to match. Depth comes from disparity, exactly as in [stereo](../cameras/index.md#stereo-depth-from-two-cameras).
2. **Structured light**: one camera and a projector with a *known* pattern. The projector acts as the second
   camera: the pattern shifts sideways with depth.
3. **Time of flight (ToF)**: time how long the light takes to come back, at every pixel.
    - **Indirect ToF (iToF)**: the light is modulated like a wave (tens to hundreds of MHz) and each pixel
      measures the **phase delay** of the returning wave.
    - **Direct ToF (dToF)**: send short pulses and time each photon's return with single-photon detectors
      (SPADs), building a histogram of arrival times. Phone "lidar" scanners and small multi-zone ranging
      chips work this way. It is really a small solid-state lidar.

## The equation

Indirect ToF: modulate at frequency $f$; the returning wave lags by phase $\varphi$.

$$
d = \frac{c\,\varphi}{4\pi f}, \qquad R_\text{max} = \frac{c}{2f}, \qquad \sigma_d = \frac{c}{4\pi f}\,\sigma_\varphi
$$

Direct ToF and stereo-type sensors:

$$
d = \frac{c\,\Delta t}{2}, \qquad Z = \frac{f_\text{px}\,B}{d_\text{px}}, \qquad \delta Z \approx \frac{Z^2}{f_\text{px}\,B}\,\delta d
$$

## The equation in plain words

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| $f$ | modulation frequency | how fast the light is flickered, e.g. 20–200 MHz |
| $\varphi$ | phase delay | how far behind the returning wave is, between 0 and $2\pi$ |
| $4\pi$ | round trip | $2\pi$ per wavelength, times 2 because the light goes out and back |
| $R_\text{max}$ | unambiguous range | beyond this the phase wraps round and a far object looks near: 1.5 m at 100 MHz |
| $\sigma_\varphi$ | phase noise | from too few photons; worse on dark surfaces, far away and in sunlight |
| $\Delta t$ | round-trip time | measured directly per pulse in dToF |
| $B,\ d_\text{px}$ | baseline, disparity | for active stereo and structured light; error grows with $Z^2$ |

</div>

**The ToF trade-off in one line:** a higher modulation frequency gives finer depth but wraps sooner. Real
sensors use **two or more frequencies** and pick the distance on which they agree, which extends the range to
$c / (2\gcd(f_1, f_2))$.

## See it

Each frequency alone reports a sawtooth: distance modulo its wrap range. Together they can be unwrapped.

<div class="kb-widget" data-widget="tof-phase"></div>

## Which kind for which job

| | Active stereo | Structured light | Indirect ToF | Direct ToF (SPAD) |
|---|---|---|---|---|
| Range | 0.2–6 m (error grows as $Z^2$) | short, 0.2–2 m | 0.2–5 m | from cm up to tens of m |
| Depth precision | mm close up, cm at a few m | sub-mm at close range | about 1% of distance | cm, nearly constant with range |
| Resolution | high (like the cameras) | high | medium (VGA-class) | low to medium |
| Sunlight | works (stereo still sees texture) | fails | degrades | better (pulsed, narrow filters) |
| Motion | fine | needs a still scene for multi-pattern types | some motion artefacts (several sub-frames) | fine |
| Typical use | mobile robots, drones, outdoor-capable RGB-D | 3D scanning, bin picking, face ID | arms, people tracking, indoor robots | phones, proximity and multi-zone ranging, solid-state lidar |

## Artefacts to expect

- **Flying pixels**: at the edge of an object a pixel sees part foreground and part background and reports a
  distance in between, leaving a "curtain" of points in mid-air. Filter by jumps in neighbouring depth.
- **Multipath** (ToF): light bounces off a wall corner or the floor before coming back, so corners look rounded
  and floors near walls bend.
- **Dark and shiny surfaces**: black materials return few photons (noisy or missing depth); mirrors and glass
  return nothing or the reflected world.
- **Sunlight**: the sun is far stronger than the camera's IR light and swamps structured light and iToF.
- **Interference**: two depth cameras of the same kind can confuse each other's light. Many support syncing or
  different modulation codes.
- **Holes**: stereo-type sensors have shadowed regions seen by one view and not the other.

## Worked example

An iToF camera uses 100 MHz and 80 MHz.

1. Wrap range at 100 MHz: $c/(2 \times 10^8) = 1.5$ m. At 80 MHz: 1.87 m. Their greatest common divisor is
   20 MHz, so together they are unambiguous to $c / (2 \times 2\times10^7) = 7.5$ m.
2. With 2° of phase noise at 100 MHz: $\sigma_d = \frac{3\times10^8}{4\pi\times10^8} \times 0.035 \approx 8$ mm.
3. An object at 4.2 m alone at 100 MHz would read $4.2 - 2\times1.5 = 1.2$ m: a dangerous mistake for obstacle
   avoidance if the sensor did not unwrap.

## Try it yourself

1. Set both frequencies to 100 MHz. What is the unambiguous range now, and why?
2. Pick 90 and 60 MHz. How far can you see before the combined measurement wraps?
3. Raise the phase noise until the unwrapping starts picking the wrong wrap. Where does it fail first: near
   or far distances, and why?
4. You need depth for grasping small parts at 40 cm, and also outdoor obstacle detection out to 5 m. Which
   technology would you pick for each?

## Key takeaways

- Depth cameras bring their own IR light: active stereo, structured light, or time of flight.
- Indirect ToF measures phase: $d = c\varphi/(4\pi f)$, with a wrap range of $c/2f$. Several frequencies unwrap it.
- Direct ToF times pulses with SPADs: it is a small solid-state lidar.
- Expect flying pixels, multipath, holes on dark or shiny surfaces, and trouble in sunlight. Filter before using the cloud.

## Learn more

<!-- kb:resources -->
- :material-file-document-outline: [Time-of-flight cameras: an introduction (SLOA190)](https://www.ti.com/lit/wp/sloa190b/sloa190b.pdf) <span class="kb-summary">· Texas Instruments · paper</span>

<!-- /kb:resources -->
