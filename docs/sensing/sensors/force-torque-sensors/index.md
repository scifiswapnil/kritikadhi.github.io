---
id: force-torque-sensors
title: "Force-torque sensors"
summary: "How strain gauges and a Wheatstone bridge turn tiny stretches into force, what a 6-axis wrist sensor measures, how to read its datasheet (range, resolution, overload, crosstalk), and why you must subtract the tool's weight before using it for contact control."
difficulty: intermediate
status: complete
prerequisites: ["circuit-basics", "linear-algebra-essentials"]
also_in: ["acting/control"]
tags: [force torque sensor, ft sensor, load cell, strain gauge, wheatstone bridge, wrench, gravity compensation, admittance, impedance, joint torque]
resources: []
added: 2026-12-20
---

# Force-torque sensors

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="intermediate">●●○</span> intermediate &nbsp;·&nbsp; **Before this:** [Circuit basics](../../../foundations/electronics-and-embedded/circuit-basics/index.md), [Linear algebra essentials](../../../foundations/mathematics/linear-algebra-essentials/index.md) &nbsp;·&nbsp; **Also in:** [Control](../../../acting/control/index.md) &nbsp;·&nbsp; **Leads to:** [Tactile sensors](../tactile-sensors/index.md)</p>

<!-- /kb:meta -->

## The idea

Cameras and lidar tell a robot where things are. Force sensors tell it what is happening **when it touches**
them: pressing a peg into a hole, wiping a table, shaking a human's hand, or noticing a collision.

At the heart of almost every force sensor is a **strain gauge**: a thin zig-zag metal foil glued to a piece of
metal. When the metal bends a tiny bit, the foil stretches, and its resistance rises a tiny bit. A
**load cell** is a carefully shaped metal block with gauges in the places that bend most. A **6-axis
force-torque (F/T) sensor** is a cleverer block, usually a hub and spokes, with enough gauges to separate
three forces $F_x, F_y, F_z$ and three torques $\tau_x, \tau_y, \tau_z$. Together those six numbers are called a
**wrench**.

Robots get force information in three main ways:

1. A **wrist F/T sensor** between the arm and the tool: precise, measures only what the tool feels.
2. **Joint torque sensors** in every joint (common on collaborative arms): feel contact anywhere on the arm.
3. **Motor current** as a cheap estimate of torque: no extra sensor, but friction and gear losses blur it.

## The equation

A strain gauge's resistance changes with strain $\varepsilon$ (stretch per length), and a **Wheatstone bridge**
turns that into a voltage:

$$
\frac{\Delta R}{R} = \text{GF}\cdot\varepsilon, \qquad
V_\text{out} \approx \frac{V_\text{ex}}{4}\,\text{GF}\,\varepsilon\ (\text{one active gauge}),\qquad
V_\text{out} \approx V_\text{ex}\,\text{GF}\,\varepsilon\ (\text{full bridge})
$$

A 6-axis sensor maps its gauge voltages $\mathbf s$ to a wrench through a calibration matrix, and the wrench can
be moved to any point (for example the tool tip) at offset $\mathbf r$:

$$
\begin{bmatrix}\mathbf F\\ \boldsymbol\tau\end{bmatrix} = C\,(\mathbf s - \mathbf s_0), \qquad
\boldsymbol\tau_\text{tip} = \boldsymbol\tau - \mathbf r \times \mathbf F
$$

Before using it for contact, remove the tool's own weight $m\mathbf g$ seen in the sensor frame:

$$
\mathbf F_\text{contact} = \mathbf F - m\,R^\top\mathbf g, \qquad
\boldsymbol\tau_\text{contact} = \boldsymbol\tau - \mathbf r_\text{cm} \times \big(m\,R^\top \mathbf g\big)
$$

## The equation in plain words

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| $\varepsilon$ | strain | how much the metal stretches per unit length: often only millionths (µε) |
| GF | gauge factor | about 2 for metal foil gauges, 100+ for silicon (semiconductor) gauges |
| $V_\text{ex}$ | excitation voltage | the voltage across the bridge, e.g. 5 V |
| $V_\text{out}$ | bridge output | millivolts, so it needs a precise amplifier and ADC |
| $C$ | calibration matrix | a 6×N matrix found by the maker by loading the sensor in known ways |
| $\mathbf s_0$ | zero offset (tare) | the reading with no load; it drifts with temperature, so you re-zero often |
| $\mathbf r \times \mathbf F$ | moment arm | a force at a distance makes a torque; moves the measured wrench to the tool tip |
| $m R^\top \mathbf g$ | tool weight in the sensor frame | changes as the wrist turns, so it must be subtracted at every pose |

</div>

## See it

A 1.5 kg gripper on a wrist sensor while the wrist rotates. Someone pushes on the tool between 180° and 240°.
Without compensation the push is lost under the tool's own weight.

<div class="kb-widget" data-widget="ft-gravity"></div>

The payload's mass and centre of mass are found by moving the wrist through a few poses and fitting the
readings, which is what "payload identification" in robot setup software does. Many arms also add a
temperature-drift correction and a re-zero before each contact task.

## Reading an F/T datasheet

| Term | What it means |
|---|---|
| Sensing range | full-scale force and torque per axis, e.g. ±200 N, ±10 N·m. Pick it close to what you need: a sensor sized for 1000 N is too coarse for 1 N tasks. |
| Resolution | the smallest change it reports, e.g. 1/20 N. In practice limited by noise. |
| Accuracy, non-linearity, hysteresis | error as % of full scale; hysteresis is a different reading when loading vs unloading |
| **Crosstalk** | a pure $F_x$ shows up partly as $F_y$ or $\tau_z$; good calibration keeps it to a few % |
| **Overload / single-axis overload** | the load it survives without damage, often 5–20× the range. Collisions exceed range easily. |
| Stiffness | how much it deflects; a soft sensor adds compliance to the arm, which can help or hurt control |
| Sample rate, bandwidth | 1–8 kHz for force control loops |
| Temperature drift | zero offset change per °C; why you tare before a task |
| Interface | EtherCAT, CAN, Ethernet/UDP, USB, or analog amplifier boxes |

## Using force in control

Force readings feed controllers in the [Control](../../../acting/control/index.md) pillar:

- **Force control**: regulate contact force directly, for example press with 10 N while sanding.
- **Impedance / admittance control**: make the arm behave like a spring and damper, $F = K\,\Delta x + D\,\Delta\dot x$,
  so it yields when pushed. This is how hand-guiding of cobots works.
- **Hybrid force-position control**: control force along one direction (into the surface) and position along others.
- **Collision detection**: a sudden unexplained force or torque means stop.

Filter carefully: a force loop around a stiff contact can go unstable, and sensor noise is amplified by
derivative terms (the same trade-offs as in [PID control](../../../acting/control/pid-control/index.md)).

## Worked example

A foil gauge (GF = 2) on a full bridge with 5 V excitation sees 500 µε at full load.

1. $V_\text{out} = 5 \times 2 \times 500\times10^{-6} = 5$ mV at full scale.
2. With a 24-bit ADC behind a gain-128 amplifier, the ADC range is about ±20 mV, so the 5 mV signal uses a
   quarter of it. Noise, not ADC bits, ends up setting the resolution.
3. If the wrist carries a 1.5 kg tool with its centre of mass 8 cm out, the tool alone makes up to
   $1.5 \times 9.81 = 14.7$ N and $14.7 \times 0.08 = 1.18$ N·m, which is far more than a gentle 2 N assembly force.

## Try it yourself

1. With compensation on, set the assumed mass equal to the real one. What is left? Now make it 0.3 kg off.
   How small a push could you still detect?
2. Increase the centre-of-mass offset. Which reading grows: force or torque?
3. A sensor rated ±50 N has 2% crosstalk. You push with 40 N along z. How much fake $F_x$ might you see?
4. Why does a cobot need joint torque sensors (or a skin) and not just a wrist sensor to detect a collision
   with its elbow?

## Key takeaways

- Strain gauges change resistance with stretch; a Wheatstone bridge turns that into millivolts.
- A 6-axis F/T sensor measures a full wrench through a calibration matrix; move it to the tool tip with $\boldsymbol\tau - \mathbf r\times\mathbf F$.
- Subtract the tool's weight at every pose (payload identification) and re-zero against temperature drift.
- Choose range close to your task, check crosstalk and overload, and feed the result to force, impedance or admittance control.

## Learn more

<!-- kb:resources -->
*Nothing yet.*

<!-- /kb:resources -->
