---
id: tactile-sensors
title: "Tactile sensors"
summary: "Robot skin and fingertips: resistive, capacitive, piezoelectric, magnetic and camera-based (GelSight-style) touch sensors, what spatial resolution and centre of pressure mean, and how touch helps grasping and slip detection."
difficulty: intermediate
status: complete
prerequisites: ["force-torque-sensors"]
also_in: []
tags: [tactile, touch, robot skin, taxel, capacitive, piezoresistive, piezoelectric, gelsight, vision-based tactile, slip detection, grasping]
resources: []
added: 2026-12-20
---

# Tactile sensors

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="intermediate">●●○</span> intermediate &nbsp;·&nbsp; **Before this:** [Force-torque sensors](../force-torque-sensors/index.md)</p>

<!-- /kb:meta -->

## The idea

A [force-torque sensor](../force-torque-sensors/index.md) tells you the total push on a tool. Your fingertip
tells you much more: *where* the contact is, its shape, whether the object is starting to slip, and whether
it is rough or smooth. **Tactile sensors** try to give robots that sense, as fingertips or as a skin over the arm.

A tactile sensor is usually an array of small pressure cells called **taxels** (tactile pixels). The main ways
to build one:

| Type | How it senses | Strengths | Weaknesses |
|---|---|---|---|
| Piezoresistive | conductive rubber or ink whose resistance drops when squeezed | simple, cheap, flexible, large areas | drift, hysteresis, slow recovery |
| Capacitive | pressure squeezes a soft layer between electrodes, changing capacitance | sensitive, low power, also senses proximity before contact | sensitive to electrical noise and to anything conductive nearby |
| Piezoelectric | crystals or films make a voltage when the force *changes* | very fast: vibration, slip, texture | no static force (it only sees changes) |
| Magnetic (Hall) | a magnet in soft rubber moves over a Hall sensor | 3-axis force per cell, robust, cheap | magnetic interference |
| **Vision-based** (GelSight, DIGIT-style) | a camera inside watches a soft, coated gel deform from behind | very high resolution: shape, texture, shear, slip | bulky, slower, gel wears out |
| Barometric | a tiny air-pressure chip cast in rubber | cheap, robust, easy to read | coarse resolution |

## The equation

With taxels at positions $\mathbf x_i$, each covering area $A$ and reading pressure $p_i$:

$$
F = \sum_i p_i A, \qquad
\mathbf x_\text{CoP} = \frac{\sum_i p_i\,\mathbf x_i}{\sum_i p_i}
$$

A grasp holds without slipping while the sideways (shear) force stays inside the **friction cone**:

$$
\lVert \mathbf F_t \rVert \le \mu\,F_n
$$

## The equation in plain words

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| $p_i$ | taxel pressure | how hard each little cell is being pressed |
| $A$ | taxel area | multiply pressure by area to get force |
| $F$ | total normal force | how hard the object presses overall |
| $\mathbf x_\text{CoP}$ | centre of pressure | the weighted middle of the contact: where the push effectively acts |
| $\mathbf F_t,\ F_n$ | shear and normal force | sideways drag and straight-in squeeze |
| $\mu$ | friction coefficient | rubber on metal maybe 0.5–1; if shear exceeds $\mu F_n$, the object slides |

</div>

Two numbers describe a tactile array: **spatial resolution** (taxel spacing: can it see an edge or two
nearby points?) and **localisation accuracy** (how precisely it can place a single contact). Because the
centre of pressure averages many taxels, localisation can be much finer than the spacing.

## See it

Press an object on a 24 mm pad of taxels. Change the spacing and try telling two pins apart.

<div class="kb-widget" data-widget="tactile-array"></div>

## What touch is used for

- **Grasp adjustment**: measure where the object touches the fingertip and re-centre the grasp.
- **Slip detection**: piezoelectric or camera-based sensors catch the high-frequency vibration or shear pattern
  just before an object slides, so the gripper squeezes a little harder. This is how a robot can hold an egg
  without crushing it.
- **Contact-rich manipulation**: inserting connectors, cable routing, in-hand rotation, where vision is
  blocked by the hand itself.
- **Safety skins** on cobots and humanoids: sense a bump anywhere on the arm; capacitive skins can even sense a
  person approaching before contact.
- **Material and texture recognition**, and as an input to learned policies (see
  [Robot Learning](../../../thinking/robot-learning/index.md)), where vision-based tactile images are fed to the
  same networks as camera images.

## Worked example

A fingertip pad of 4 × 4 mm taxels presses on a part with total normal force 4 N, friction $\mu = 0.6$.

1. Maximum sideways force before slip: $0.6 \times 4 = 2.4$ N. A 300 g object hanging sideways needs $0.3 \times 9.81 = 2.9$ N
   of shear, so it will slip unless the grip tightens to at least $2.9/0.6 \approx 4.9$ N, plus a safety margin.
2. With 4 mm spacing, two pins 5 mm apart are only just separable. A 2 mm vision-based sensor resolves them
   easily, and can see the text embossed on a coin.

## Try it yourself

1. Choose "Two pins". What is the largest spacing at which you can still see two separate blobs?
2. Choose "Edge" and drag it around. Could a robot estimate the edge's angle from this map?
3. Raise the noise to 15%. Does the centre of pressure move much? Why is it so robust?
4. Why can't a piezoelectric skin tell you that an object has been resting on it for a minute?

## Key takeaways

- Tactile sensors are arrays of taxels: resistive, capacitive, piezoelectric, magnetic or camera-based.
- Total force is the sum of pressures; the centre of pressure locates the contact far more finely than the spacing.
- Spacing limits which shapes and edges you can resolve; vision-based sensors trade size for very high resolution.
- Touch catches slip and guides contact-rich manipulation where cameras cannot see.

## Learn more

<!-- kb:resources -->
*Nothing yet.*

<!-- /kb:resources -->
