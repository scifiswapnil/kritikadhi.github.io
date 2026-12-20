---
id: circuit-basics
title: "Circuit basics"
summary: "Voltage, current and Ohm's law; dividers, bridges, capacitors and inductors; diodes, MOSFETs and op-amps; ADCs, grounding and batteries: the electronics between a sensor's physics and the number your code reads."
difficulty: beginner
status: draft
order: 1
prerequisites: []
also_in: []
tags: [voltage, current, resistance, ohms law, kirchhoff, voltage divider, wheatstone bridge, capacitor, inductor, rc filter, diode, mosfet, op amp, instrumentation amplifier, adc, quantization, pull-up, grounding, battery, regulator]
resources: [art-of-electronics, learn-sparkfun-electronics, all-about-circuits]
added: 2026-12-20
---

# Circuit basics

<!-- kb:meta -->
<p class="kb-meta" markdown="1"><span class="kb-level" title="beginner">●○○</span> beginner &nbsp;·&nbsp; **Leads to:** [Microcontrollers](../microcontrollers/index.md), [Pressure and temperature sensors](../../../sensing/sensors/pressure-and-temperature-sensors/index.md), [Force-torque sensors](../../../sensing/sensors/force-torque-sensors/index.md)</p>

<!-- /kb:meta -->

## The idea

Every sensor on this site eventually becomes a voltage on a wire, and every motor is driven by current through
a coil. Between the physics and your code sit a handful of components that most robot failures trace back to:
a missing pull-up, a sagging battery, a ground loop, an ADC set to the wrong range. You do not need to design
circuits to build robots, but you need to **read** them, and to know why the reading from a strain gauge needs
an amplifier or why a motor needs a diode across it.

This page goes from the three quantities (voltage, current, resistance) to the building blocks you meet on every
robot board, and ends with turning an analogue voltage into a number.

| Part | You will be able to… |
|---|---|
| [1. Voltage, current, resistance](#1-voltage-current-and-resistance) | use Ohm's law and compute power |
| [2. Kirchhoff's laws](#2-kirchhoffs-laws-series-and-parallel) | analyse series, parallel and dividers |
| [3. Sensors as resistors](#3-sensors-as-resistors-dividers-and-bridges) | read a thermistor, a potentiometer and a strain gauge |
| [4. Capacitors and inductors](#4-capacitors-and-inductors) | understand RC filters, decoupling and motor coils |
| [5. Diodes and transistors](#5-diodes-and-transistors) | switch loads safely with a MOSFET |
| [6. Op-amps](#6-op-amps-and-amplifying-small-signals) | amplify tiny sensor signals |
| [7. From voltage to number](#7-from-voltage-to-number-the-adc) | choose ADC resolution, range and sample rate |
| [8. Digital lines, grounding, noise](#8-digital-lines-grounding-and-noise) | use pull-ups and avoid noise problems |
| [9. Power](#9-power-batteries-and-regulators) | size a battery and pick a regulator |
| [10. On the robot](#10-where-it-shows-up-on-the-robot) | find each idea inside the other lessons |

## 1. Voltage, current and resistance

Think of water in pipes. **Voltage** $V$ (volts) is the pressure difference that pushes charge. **Current** $I$
(amperes) is how much charge flows per second. **Resistance** $R$ (ohms) is how hard the path is to push through.
They are tied together by **Ohm's law**, and the energy turned into heat or work each second is the **power**:

$$
V = I\,R, \qquad P = V\,I = I^2R = \frac{V^2}{R}
$$

Voltage is always measured **between two points**; "the voltage at a pin" means relative to ground (0 V). A 3.3 V
microcontroller pin driving a 330 Ω LED resistor sources about 10 mA. A 12 V motor winding of 1 Ω would draw 12 A
and dissipate 144 W if stalled, which is why stalled motors burn out and drivers need current limits.

## 2. Kirchhoff's laws, series and parallel

- **Current law (KCL)**: all current flowing into a junction flows out. Nothing piles up.
- **Voltage law (KVL)**: around any closed loop, voltage rises and drops add to zero.

From them: resistors in **series** add, $R = R_1 + R_2$, and carry the same current. In **parallel** they share the
voltage and $1/R = 1/R_1 + 1/R_2$. The most used circuit in robotics is the **voltage divider**:

$$
V_{\text{out}} = V_{\text{in}}\,\frac{R_2}{R_1 + R_2}
$$

It scales a battery's 12 V down to a safe 3 V for an ADC pin so the robot can measure its own battery, and it
turns any resistive sensor into a voltage (next part). Remember that whatever you connect to $V_{\text{out}}$ draws
current and changes the ratio; dividers are for feeding high-impedance inputs, not for powering things.

## 3. Sensors as resistors: dividers and bridges

Many sensors are resistors whose value depends on the world:

| Sensor | What changes $R$ | How it is read |
|---|---|---|
| potentiometer | position of a wiper | it *is* a divider: output proportional to angle (servo feedback) |
| thermistor (NTC) | temperature, strongly and non-linearly | divider + lookup table or the Steinhart–Hart equation |
| RTD (platinum) | temperature, small and linear | precise current source or bridge |
| strain gauge | stretch, about 0.1% change at full load | Wheatstone bridge + instrumentation amplifier |
| force-sensitive resistor | pressure | divider, rough readings only |
| photoresistor | light | divider |

A **Wheatstone bridge** is two dividers side by side, and you measure the difference between their midpoints. With
four gauges where two stretch and two compress (a full bridge), temperature effects cancel and the output is

$$
V_{\text{out}} \approx V_{\text{exc}}\cdot GF\cdot\varepsilon \qquad (\text{full bridge, gauge factor } GF \approx 2)
$$

At 5 V excitation and a strain $\varepsilon$ of $10^{-3}$, that is only about 10 mV, which is why load cells and
[force-torque sensors](../../../sensing/sensors/force-torque-sensors/index.md) are quoted in mV/V and always paired
with an amplifier. [Pressure sensors](../../../sensing/sensors/pressure-and-temperature-sensors/index.md) use a
bridge of piezoresistors on a silicon membrane, and [tactile sensors](../../../sensing/sensors/tactile-sensors/index.md)
scan grids of resistive or capacitive cells.

## 4. Capacitors and inductors

A **capacitor** stores charge: $Q = CV$, so its current is $I = C\,dV/dt$. It resists sudden *voltage* changes.
An **inductor** stores energy in a magnetic field: $V = L\,dI/dt$. It resists sudden *current* changes. Combined with
a resistor, each gives a first-order system ([Differential equations](../../mathematics/differential-equations/index.md#2-first-order-systems-and-the-time-constant)):

$$
\tau_{RC} = RC, \qquad \tau_{RL} = \frac{L}{R}, \qquad f_c = \frac{1}{2\pi RC}
$$

Where you meet them:

- **RC low-pass filter**: a resistor then a capacitor to ground smooths a signal with cutoff $f_c$. It is the
  hardware anti-aliasing filter in front of an ADC ([Fourier and filtering](../../mathematics/fourier-and-filtering/index.md#2-sampling-and-aliasing)).
- **Decoupling capacitors**: 100 nF next to every chip's power pin supply the sudden current bursts of switching
  logic, so the supply rail does not dip. Missing ones cause random resets.
- **Bulk capacitors**: hundreds of µF near motor drivers absorb current spikes.
- **Capacitive sensing**: touch pads, proximity sensors and MEMS accelerometers and gyros measure tiny changes in capacitance
  between moving plates ([IMU](../../../sensing/sensors/imu/index.md)).
- **Inductors** are motor windings and the energy-storage element of switching regulators. Cut the current to an
  inductor suddenly and $L\,dI/dt$ makes a huge voltage spike, which is what the flyback diode (next part) is for.

## 5. Diodes and transistors

A **diode** lets current flow one way only, with about 0.6 V lost (0.3 V for a Schottky). Uses: reverse-polarity
protection, **flyback diodes** across motor and relay coils that give the inductor's current somewhere to go when the
switch opens, and **LEDs** (light-emitting diodes, always with a series resistor).

A **transistor** lets a small signal control a large current. On robots the usual one is the **MOSFET** used as a switch:

- An **N-channel MOSFET** on the low side (between the load and ground) turns on when its gate is a few volts above
  its source. Pick a "logic-level" part whose $R_{DS(on)}$ is specified at your 3.3 V or 5 V gate drive.
- Heat in the switch is $I^2R_{DS(on)}$ when on, plus switching losses each time it changes state, which grow with
  PWM frequency.
- Four switches in an H shape make an **H-bridge**, which can drive a DC motor in both directions. Brushless motors use
  three half-bridges. Driving them with PWM is in [Microcontrollers](../microcontrollers/index.md).

## 6. Op-amps and amplifying small signals

An **operational amplifier** amplifies the difference between its two inputs by an enormous factor, and with feedback
resistors you set exactly the gain you want:

$$
\text{non-inverting: } G = 1 + \frac{R_f}{R_g}, \qquad \text{inverting: } G = -\frac{R_f}{R_{in}}
$$

An **instrumentation amplifier** is a three-op-amp design (usually one chip) with very high input impedance, gain set by
one resistor, and excellent rejection of noise common to both inputs. It is the standard front end for bridges and
thermocouples. Other jobs: **buffers** (gain 1, high input impedance) so a divider is not loaded, **active filters**,
and **transimpedance amplifiers** that turn the tiny current of a photodiode into a voltage (the receivers in
[lidar](../../../sensing/sensors/lidar-and-radar/index.md) and optical [time-of-flight sensors](../../../sensing/sensors/ultrasonic-and-proximity/index.md)).

## 7. From voltage to number: the ADC

An **analogue-to-digital converter** compares the input voltage with a reference $V_{\text{ref}}$ and outputs an
integer code:

$$
\text{code} = \operatorname{round}\!\left(\frac{V_{in}}{V_{\text{ref}}}\,(2^N - 1)\right), \qquad \text{LSB} = \frac{V_{\text{ref}}}{2^N}, \qquad \sigma_q = \frac{\text{LSB}}{\sqrt{12}}
$$

<div class="kb-terms" markdown>

| Term | What it is | In plain words |
|---|---|---|
| $N$ | resolution in bits | 12 bits = 4096 levels; each extra bit halves the step |
| LSB | least significant bit, step size | the smallest change the ADC can see |
| $\sigma_q$ | quantisation noise | rounding error, spread evenly over ± half a step ([Probability](../../mathematics/probability-and-gaussians/index.md#3-random-variables-and-distributions)) |
| $V_{\text{ref}}$ | reference voltage | full scale; a noisy reference makes every reading noisy |

</div>

### See it

<div class="kb-widget" data-widget="adc-quantize"></div>

With 6 bits the staircase is obvious; at 12 bits it vanishes into the analogue noise. Too little gain and the
signal uses only a few codes; too much and it clips at 0 V or $V_{\text{ref}}$. Good practice is to **amplify
the signal to fill most of the ADC range**, filter it below half the sample rate, and only then worry about more
bits. Datasheets quote **ENOB** (effective number of bits) because noise usually eats the bottom two or three.

Types: **SAR** ADCs (in most microcontrollers, 10–16 bits, up to a few MHz), **sigma-delta** ADCs (24 bits, slow, for
load cells and scales), **flash** ADCs (very fast, few bits). Many modern sensors (IMUs, barometers, magnetometers) have
the ADC built in and hand you numbers over a [communication bus](../communication-buses/index.md).

## 8. Digital lines, grounding and noise

**Logic levels.** A digital pin reads high above roughly 70% of its supply and low below 30%. Connecting a 5 V output to
a 3.3 V input can damage it; use a level shifter or a divider.

**Pull-up and pull-down resistors** give a line a defined value when nothing drives it. An unconnected input "floats" and
reads random values. Open-collector and open-drain outputs (many [encoders](../../../sensing/sensors/encoders/index.md),
the I²C bus) can only pull low and rely on a pull-up to go high.

**Grounding and noise.** Motors switch amps; sensors measure microvolts; they share a ground. Keep high-current return
paths away from sensor grounds (star grounding), twist signal pairs, use differential signalling for long runs (RS-485,
CAN, encoder lines with A/A̅), shield cables to noisy motors, and put the ADC far from the motor driver. Many "sensor
noise" problems in robots are actually ground currents.

## 9. Power: batteries and regulators

**Batteries.** Robots mostly use lithium cells: about 3.7 V nominal (4.2 V full, about 3.0–3.3 V empty) per cell, put in
series for voltage (a "4S" pack is about 14.8 V). Capacity is in mAh; energy is capacity × voltage (Wh). The **C rating**
says the maximum current as a multiple of capacity (a 5000 mAh 20C pack can supply 100 A). Under load the voltage sags by
$I\times R_{\text{internal}}$, so measure the battery under load and expect brown-outs when motors accelerate.

**Regulators** make the steady 5 V, 3.3 V or 1.8 V that logic needs:

| | Linear (LDO) | Switching (buck, boost) |
|---|---|---|
| how | burns the extra voltage as heat | switches an inductor on and off at high frequency |
| efficiency | $V_{out}/V_{in}$ (12 V to 3.3 V wastes 72%) | 85–95% |
| noise | very quiet | switching ripple; filter it before analogue circuits |
| use | low current, sensitive analogue, after a buck | main robot rails, compute boards |

A **power budget** adds up each subsystem's current at each rail and checks the battery, regulators and wires can supply
it with margin. Compute boards with GPUs ([Accelerated robotics with GPUs](../../robot-software/accelerated-robotics-with-gpus/index.md))
can draw tens of watts on their own.

## 10. Where it shows up on the robot

| Idea | Lesson |
|---|---|
| Wheatstone bridge, instrumentation amplifier | [Force-torque sensors](../../../sensing/sensors/force-torque-sensors/index.md), [Pressure and temperature sensors](../../../sensing/sensors/pressure-and-temperature-sensors/index.md) |
| thermistors, RTDs, thermocouples | [Pressure and temperature sensors](../../../sensing/sensors/pressure-and-temperature-sensors/index.md) |
| capacitive and resistive arrays | [Tactile sensors](../../../sensing/sensors/tactile-sensors/index.md) |
| MEMS capacitance sensing | [IMU](../../../sensing/sensors/imu/index.md) |
| pull-ups, open-collector, differential lines | [Encoders](../../../sensing/sensors/encoders/index.md) |
| photodiodes and transimpedance amplifiers | [Lidar and radar](../../../sensing/sensors/lidar-and-radar/index.md), [Image sensors](../../../sensing/sensors/image-sensors/index.md) |
| piezo transducers and drive circuits | [Ultrasonic and proximity sensors](../../../sensing/sensors/ultrasonic-and-proximity/index.md) |
| Hall-effect sensors | [Magnetometers](../../../sensing/sensors/magnetometers/index.md), [Encoders](../../../sensing/sensors/encoders/index.md) |
| MOSFETs, H-bridges, PWM | [Microcontrollers](../microcontrollers/index.md) |
| RC filters as first-order systems | [Differential equations](../../mathematics/differential-equations/index.md), [Fourier and filtering](../../mathematics/fourier-and-filtering/index.md) |

## Worked example

Measure a robot's 4S battery (12.0 to 16.8 V) with a 3.3 V, 12-bit ADC.

1. Choose a divider so 16.8 V maps a little under 3.3 V: ratio $3.0/16.8 \approx 0.18$. With $R_1 = 47$ kΩ and
   $R_2 = 10$ kΩ, the ratio is $10/57 = 0.175$, giving 2.95 V at full charge.
2. Divider current: $16.8/57\text{ k}\Omega \approx 0.3$ mA. Small enough not to drain the battery noticeably, large enough
   to swamp the ADC's input leakage.
3. One LSB is $3.3/4096 = 0.81$ mV at the pin, which is $0.81/0.175 = 4.6$ mV of battery voltage. Plenty.
4. Add a 100 nF capacitor across $R_2$: $f_c = 1/(2\pi \cdot (47\text{k}\parallel10\text{k}) \cdot 100\text{n}) \approx 190$ Hz,
   which smooths motor noise. Average several samples in software for a steady reading.
5. Battery voltage $= \text{code}\times\frac{3.3}{4095}\div0.175$. Warn the operator at 3.5 V per cell (14.0 V).

## Try it yourself

1. In the widget, set 8 bits and gain 100. How many distinct codes does the signal use? Raise the gain until it just
   avoids clipping. How many now?
2. Set 16 bits and add 5 mV of analogue noise. Are the extra bits still useful? What does that say about ENOB?
3. A 10 kΩ NTC thermistor sits at the bottom of a divider with a 10 kΩ top resistor on 3.3 V. What voltage do you read
   at 25 °C, where the thermistor is 10 kΩ? (Answer: 1.65 V.)
4. A full-bridge load cell is rated 2 mV/V at 10 kg and excited at 5 V. What is the output at 3 kg? What amplifier gain
   fills 90% of a 3.3 V ADC at 10 kg? (Answer: 3 mV; about 300.)
5. Why does a DC motor need a flyback diode but a resistor heater does not?

## Key takeaways

- $V = IR$ and $P = VI$ explain most of what you measure on a robot board; Kirchhoff's laws do the rest.
- Resistive sensors are read with dividers; tiny ones (strain gauges) need a bridge and an instrumentation amplifier.
- Capacitors and inductors make first-order filters, keep supply rails steady, and store energy in motors and regulators.
- MOSFETs switch big loads; diodes protect against the voltage spikes coils produce.
- Fill the ADC range with gain, filter below half the sample rate, and expect noise to eat the last few bits.
- Use pull-ups, keep motor currents out of sensor grounds, and budget the battery under load.

## Learn more

<!-- kb:resources -->
- :material-bookshelf: [The Art of Electronics](https://artofelectronics.net/) <span class="kb-summary">· Paul Horowitz and Winfield Hill · book</span><br><span class="kb-summary">The practical bible of analog and digital circuit design.</span>
- :material-school-outline: [SparkFun tutorials](https://learn.sparkfun.com/tutorials) <span class="kb-summary">· SparkFun · course · free</span><br><span class="kb-summary">Beginner-friendly hands-on tutorials on voltage, resistors, sensors, motors and soldering.</span>
- :material-bookshelf: [All About Circuits textbook](https://www.allaboutcircuits.com/textbook/) <span class="kb-summary">· All About Circuits · book · free</span><br><span class="kb-summary">A free online textbook from DC circuits to semiconductors and digital logic.</span>

<!-- /kb:resources -->
